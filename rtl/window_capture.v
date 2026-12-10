//==============================================================================
// window_capture.v
//
// Synthesizable Verilog-2001 RTL for a circular-history sample capture with
// multiple in-flight trigger windows and a window read port.
//
// Sequence model
// --------------
// Every accepted input sample gets a monotonic sequence number wr_seq
// (0,1,2,...) and is stored in the single physical ring at
// mem[wr_seq % MEM_SAMPLES].
//
// A trigger is sampled on one clock edge while the sample beat presented on
// s_data in that same cycle has sequence number T = wr_seq (the driver may
// hold a beat while s_ready is low; wr_seq then stays at that index).
// The requested window is the half-open sequence interval
//
//     [T - pre_len, T + post_len)
//
// i.e. pre_len samples immediately before the trigger beat (the trigger beat
// itself is the first post-trigger sample when post_len > 0) followed by
// post_len samples.  Window length L = pre_len + post_len <= MAX_WIN (256).
//
// Storage / sharing / rejection
// -----------------------------
// There is exactly one 512 x 16-bit sample store.  A committed window only
// *pins* its interval; it never copies samples.  Two overlapping windows that
// cover the same sequence number read the same physical word (shared sample
// stored once).  A slot may not be overwritten by a new sequence number that
// aliases a pinned interval (two sequence numbers differing by a multiple of
// 512 cannot share one slot).
//
// At trigger time the request is accepted only when:
//   1. 1 <= pre_len + post_len <= MAX_WIN (an empty window is rejected),
//   2. a window context is free (WIN_CTX concurrent windows),
//   3. the whole candidate interval is free of modulo-512 alias conflicts
//      with every already committed window (genuine sequence overlap is
//      allowed and is shared).
// A rejected trigger pulses trig_rej with a reason code and changes no
// context, no pointer and no memory.
//
// While a context is pinned, writes that would hit one of its slots with a
// different sequence number are stalled through s_ready = 0 (input back
// pressure).  A context is released only after its last read word is
// handshaked; shared slots stay pinned until every window covering them has
// been read.
//
// Interfaces sustain one transfer per clock on both the sample input and the
// read channel whenever no back-pressure/stall is active.
//==============================================================================

`timescale 1ns / 1ps

module window_capture #(
    parameter integer DATA_W      = 16,   // sample width
    parameter integer MEM_SAMPLES = 512,  // total physical sample storage (<=512)
    parameter integer ADDR_W      = 9,    // log2(MEM_SAMPLES)
    parameter integer MAX_WIN     = 256,  // max pre+post samples per window
    parameter integer WIN_CTX     = 4,    // max concurrent committed windows
    parameter integer ID_W        = 2,    // log2(WIN_CTX)
    parameter integer SEQ_W       = 32    // monotonic sequence counter width
)(
    input  wire                   clk,
    input  wire                   rst,         // synchronous active-high reset

    //------ continuous sample input (valid/ready, one item per cycle) --------
    input  wire                   s_valid,
    output wire                   s_ready,
    input  wire [DATA_W-1:0]      s_data,

    //------ trigger request --------------------------------------------------
    input  wire                   trig,        // one-cycle pulse
    input  wire [8:0]            pre_len,     // 0..256 (count before boundary)
    input  wire [8:0]            post_len,    // 0..256 (count from trigger beat)

    //------ trigger acknowledgement / explicit rejection ---------------------
    output reg                    trig_ack,    // one-cycle pulse after trig edge
    output reg                    trig_rej,    // one-cycle pulse after trig edge
    output reg  [ID_W-1:0]        ack_win_id,  // allocated context on ack
    output reg  [3:0]             rej_code,     // 0 none,
                                               // 1 length is 0 or > MAX_WIN,
                                               // 2 no free context,
                                               // 3 capacity/mod-512 alias

    //------ window status bitmap --------------------------------------------
    output wire [WIN_CTX-1:0]     win_busy,    // context committed (pinned)
    output wire [WIN_CTX-1:0]     win_ready,   // all post samples captured

    //------ window read command ----------------------------------------------
    input  wire                   rd_start,    // one-cycle pulse
    input  wire [ID_W-1:0]        rd_win_id,

    //------ read data channel (valid/ready; host may stall) ------------------
    output reg                    rd_valid,
    input  wire                   rd_ready,
    output reg  [DATA_W-1:0]      rd_data,
    output reg                    rd_last,
    output wire                   rd_busy
);

    //--------------------------------------------------------------------------
    // Physical sample store: 512 x 16 bits, the only sample storage.
    //--------------------------------------------------------------------------
    reg [DATA_W-1:0] mem [0:MEM_SAMPLES-1];

    //--------------------------------------------------------------------------
    // Monotonic sequence / write pointer.
    //--------------------------------------------------------------------------
    reg [SEQ_W-1:0] wr_seq;

    //--------------------------------------------------------------------------
    // Window context table.  Each committed window pins the half-open
    // sequence interval [ctx_s, ctx_e) of length ctx_len.
    //--------------------------------------------------------------------------
    reg                     ctx_v    [0:WIN_CTX-1];
    reg                     ctx_done [0:WIN_CTX-1];
    reg [SEQ_W-1:0]         ctx_s     [0:WIN_CTX-1];
    reg [SEQ_W-1:0]         ctx_e     [0:WIN_CTX-1];
    reg [8:0]               ctx_len   [0:WIN_CTX-1];

    //--------------------------------------------------------------------------
    // Read engine state (single outstanding read at a time).
    //--------------------------------------------------------------------------
    localparam RD_IDLE = 1'b0;
    localparam RD_RUN  = 1'b1;
    reg                     rd_state;
    reg [ID_W-1:0]          rd_win;
    reg [SEQ_W-1:0]         rd_seq;   // next sequence address to fetch
    reg [8:0]               rd_cnt;    // words still to load after current

    assign rd_busy = (rd_state == RD_RUN);

    //--------------------------------------------------------------------------
    // Helper: does writing sequence number n to its ring slot collide with a
    // *different* sequence number pinned by an active window?
    //
    // A window of length L < 512 occupies a cyclic arc of L residues starting
    // at ctx_s[ADDR_W-1:0].  ko is the modular offset of slot p inside that
    // arc; the unique pinned sequence with that residue is ctx_s + ko.
    //--------------------------------------------------------------------------
    function write_conflict;
        input [SEQ_W-1:0] n;
        integer i;
        reg [ADDR_W-1:0] p;
        reg [ADDR_W-1:0] ko;
        reg [SEQ_W-1:0]  q;
        begin
            write_conflict = 1'b0;
            p = n[ADDR_W-1:0];
            for (i = 0; i < WIN_CTX; i = i + 1) begin
                if (ctx_v[i]) begin
                    ko = p - ctx_s[i][ADDR_W-1:0];
                    if (ko < ctx_len[i][ADDR_W-1:0]) begin
                        q = ctx_s[i] + {{(SEQ_W-ADDR_W){1'b0}}, ko};
                        if (q != n)
                            write_conflict = 1'b1;
                    end
                end
            end
        end
    endfunction

    // Input is ready exactly when the next write cannot evict pinned data.
    assign s_ready = ~write_conflict(wr_seq);

    //--------------------------------------------------------------------------
    // Helper: capacity/alias admission for candidate interval [cs, cs+clen).
    // Returns 1 if any candidate sample's slot is occupied by a *different*
    // sequence of an already committed window.  Identical sequence overlap is
    // the intended shared-sample case and is allowed.
    //
    // Compact cyclic-arc test, exact for 1 <= clen, ctx_len <= MAX_WIN and
    // MAX_WIN <= MEM_SAMPLES/2 (the admission length gate guarantees this):
    //   dj0 = (cs mod M) - (ctx_s[j] mod M) modulo M   (9-bit wrap)
    //   d   = cs - ctx_s[j] - dj0          (a multiple of M, 32-bit wrap)
    // dj0 is the cyclic offset of the candidate start residue inside the
    // context arc.
    //  * dj0 < ctx_len: the candidate's first beat already matches a context
    //    slot; over the whole overlap every matched pair has sequence offset
    //    d, so a conflict exists iff d != 0.  d == 0 means the two intervals
    //    share the very same sequence numbers (shared sample, allowed).
    //  * dj0 >= ctx_len: the candidate arc can enter the context arc only once
    //    the offset coordinate wraps at M.  The first candidate offset that
    //    matches is k0 = M - dj0; if k0 < clen, matched pairs have offset
    //    d + M and a conflict exists iff d + M != 0.  (d + M == 0 is the
    //    genuine same-sequence overlap lying one ring block earlier; unsigned
    //    32-bit wraparound makes the comparison exact.)
    // The two cases are mutually exclusive because both arc lengths are at
    // most M/2.  This replaces a 256 x WIN_CTX unrolled sample walk with a
    // constant-size per-context compare and keeps synthesis small/fast.
    //--------------------------------------------------------------------------
    localparam [ADDR_W:0]  MOD10 = MEM_SAMPLES;
    localparam [SEQ_W-1:0] MOD32 = MEM_SAMPLES;

    function candidate_conflict;
        input [SEQ_W-1:0] cs;
        input [8:0]       clen;
        integer j;
        reg [ADDR_W-1:0]  dj0;
        reg [SEQ_W-1:0]   d;
        reg [SEQ_W-1:0]   d2;
        reg [ADDR_W:0]    k0;
        begin
            candidate_conflict = 1'b0;
            for (j = 0; j < WIN_CTX; j = j + 1) begin
                if (ctx_v[j]) begin
                    dj0 = cs[ADDR_W-1:0] - ctx_s[j][ADDR_W-1:0];
                    d   = cs - ctx_s[j] - {{(SEQ_W-ADDR_W){1'b0}}, dj0};
                    if (dj0 < ctx_len[j][ADDR_W-1:0]) begin
                        if ((clen != 9'd0) && (d != {SEQ_W{1'b0}}))
                            candidate_conflict = 1'b1;
                    end else begin
                        k0 = MOD10 - {{1'b0}, dj0};
                        if (k0 < {1'b0, clen}) begin
                            d2 = d + MOD32;
                            if (d2 != {SEQ_W{1'b0}})
                                candidate_conflict = 1'b1;
                        end
                    end
                end
            end
        end
    endfunction

    //--------------------------------------------------------------------------
    // Free-context allocation (lowest index), combinational with defaults so
    // no latches are inferred.
    //--------------------------------------------------------------------------
    reg               free_found;
    reg [ID_W-1:0]    free_id;
    integer           ai;
    always @* begin
        free_found = 1'b0;
        free_id    = {ID_W{1'b0}};
        for (ai = 0; ai < WIN_CTX; ai = ai + 1) begin
            if (!ctx_v[ai] && !free_found) begin
                free_found = 1'b1;
                free_id    = ai[ID_W-1:0];
            end
        end
    end

    //--------------------------------------------------------------------------
    // Status bitmap.
    //--------------------------------------------------------------------------
    genvar g;
    generate
        for (g = 0; g < WIN_CTX; g = g + 1) begin : g_status
            assign win_busy[g]  = ctx_v[g];
            assign win_ready[g] = ctx_v[g] && ctx_done[g];
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Single clocked process: sample write, trigger admission/commit, window
    // completion tracking and the read engine.  All context state has exactly
    // one driver.
    //--------------------------------------------------------------------------
    integer i;
    reg [9:0]   win_sum;
    reg [SEQ_W-1:0] cand_s;
    reg [SEQ_W-1:0] cand_e;
    reg [8:0]   cand_len;

    always @(posedge clk) begin
        if (rst) begin
            wr_seq       <= {SEQ_W{1'b0}};
            trig_ack     <= 1'b0;
            trig_rej     <= 1'b0;
            ack_win_id   <= {ID_W{1'b0}};
            rej_code     <= 4'd0;
            rd_valid     <= 1'b0;
            rd_last      <= 1'b0;
            rd_data      <= {DATA_W{1'b0}};
            rd_state     <= RD_IDLE;
            rd_win       <= {ID_W{1'b0}};
            rd_seq       <= {SEQ_W{1'b0}};
            rd_cnt       <= 9'd0;
            for (i = 0; i < WIN_CTX; i = i + 1) begin
                ctx_v[i]    <= 1'b0;
                ctx_done[i] <= 1'b0;
                ctx_s[i]    <= {SEQ_W{1'b0}};
                ctx_e[i]    <= {SEQ_W{1'b0}};
                ctx_len[i]  <= 9'd0;
            end
        end else begin
            // Trigger response pulses are one cycle wide by default.
            trig_ack <= 1'b0;
            trig_rej <= 1'b0;
            rej_code <= 4'd0;

            //------------------------------------------------------------------
            // Sample input write (one item per accepted cycle).
            //------------------------------------------------------------------
            if (s_valid && s_ready) begin
                mem[wr_seq[ADDR_W-1:0]] <= s_data;
                wr_seq <= wr_seq + 1'b1;
            end

            //------------------------------------------------------------------
            // Trigger admission and context commit.
            //------------------------------------------------------------------
            if (trig) begin
                win_sum   = {1'b0, pre_len} + {1'b0, post_len};
                cand_len  = win_sum[8:0];
                cand_s    = wr_seq - {{(SEQ_W-9){1'b0}}, pre_len};
                cand_e    = wr_seq + {{(SEQ_W-9){1'b0}}, post_len};

                if ((win_sum == 10'd0) || (win_sum > MAX_WIN)) begin
                    // Length constraint violation (empty window or longer than
                    // MAX_WIN): explicit reject, no state change.
                    trig_rej <= 1'b1;
                    rej_code <= 4'd1;
                end else if (!free_found) begin
                    // All window contexts are in flight.
                    trig_rej <= 1'b1;
                    rej_code <= 4'd2;
                end else if (candidate_conflict(cand_s, cand_len)) begin
                    // Not enough non-aliasing storage for the whole interval.
                    trig_rej <= 1'b1;
                    rej_code <= 4'd3;
                end else begin
                    // Accepted: commit the pinned interval immediately.
                    trig_ack   <= 1'b1;
                    ack_win_id <= free_id;
                    ctx_v[free_id]    <= 1'b1;
                    ctx_done[free_id] <= (post_len == 9'd0);
                    ctx_s[free_id]    <= cand_s;
                    ctx_e[free_id]    <= cand_e;
                    ctx_len[free_id]  <= cand_len;
                end
            end

            //------------------------------------------------------------------
            // Mark windows complete once every post-trigger sample is written.
            // (post_len == 0 windows are marked complete at commit time.)
            //------------------------------------------------------------------
            for (i = 0; i < WIN_CTX; i = i + 1) begin
                if (ctx_v[i] && !ctx_done[i] && (wr_seq >= ctx_e[i]))
                    ctx_done[i] <= 1'b1;
            end

            //------------------------------------------------------------------
            // Read engine.  Registered output with valid/ready back-pressure;
            // rd_data/rd_last stay stable while rd_valid && !rd_ready.
            //------------------------------------------------------------------
            if (rd_state == RD_IDLE) begin
                if (rd_start && (rd_win_id < WIN_CTX) &&
                    ctx_v[rd_win_id] && ctx_done[rd_win_id]) begin
                    rd_state <= RD_RUN;
                    rd_win   <= rd_win_id;
                    // Fetch the first word now (synchronous mem read).
                    rd_data  <= mem[ctx_s[rd_win_id][ADDR_W-1:0]];
                    rd_seq   <= ctx_s[rd_win_id] + 1'b1;
                    rd_cnt   <= ctx_len[rd_win_id] - 9'd1;
                    rd_valid <= 1'b1;
                    rd_last  <= (ctx_len[rd_win_id] == 9'd1);
                end
            end else begin // RD_RUN
                if (rd_valid && rd_ready) begin
                    if (rd_last) begin
                        // Final word consumed: release this window's pin.
                        rd_valid    <= 1'b0;
                        rd_last     <= 1'b0;
                        rd_state    <= RD_IDLE;
                        ctx_v[rd_win]    <= 1'b0;
                        ctx_done[rd_win] <= 1'b0;
                    end else begin
                        // Handshake of current word: load the next one.
                        rd_data  <= mem[rd_seq[ADDR_W-1:0]];
                        rd_seq   <= rd_seq + 1'b1;
                        rd_cnt   <= rd_cnt - 9'd1;
                        rd_last  <= (rd_cnt == 9'd1);
                    end
                end else if (!rd_valid) begin
                    // First load after start (defensive; start already loads).
                    rd_data  <= mem[rd_seq[ADDR_W-1:0]];
                    rd_seq   <= rd_seq + 1'b1;
                    rd_cnt   <= rd_cnt - 9'd1;
                    rd_valid <= 1'b1;
                    rd_last  <= (rd_cnt == 9'd1);
                end
                // While rd_valid && !rd_ready: hold data and cursor.
            end
        end
    end

endmodule
