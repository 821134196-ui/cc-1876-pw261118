//==============================================================================
// tb_window_capture.v
//
// Self-checking testbench for window_capture.
//
// Sample pattern: sample at monotonic sequence index n is the 16-bit value
// n[15:0] (an incrementing 16-bit counter; all runs stay far below 65536).
//
// Every expected window is computed directly from the trigger's pre/post counts
// and the input sequence: a trigger aligned with input beat T (the sequence
// index of the sample presented in the trigger cycle) defines
//   expected window = input[T-pre .. T+post-1].
//
// Phases (each starts from a fresh synchronous reset):
//   A  Two overlapping windows (256 and 200 samples) crossing the 512-sample
//      address wrap; reader stalls (ready=0) while the boundary word is held,
//      spanning the wrap; shared samples checked at the single physical slot.
//   B  Two non-overlapping 256-sample windows occupy all 512 slots; the input
//      is back-pressured; a third 256-sample trigger that aliases the first
//      window is explicitly rejected (code 3); first two windows unchanged and
//      then read back exactly.
//   C  Second trigger arrives while window 1 is still being read (with a long
//      read stall); the overlapping second window is accepted and both windows
//      read back correctly.
//   D  Sustained throughput: input handshakes every clock for 300 beats; a
//      256-sample window is then read with ready tied high at one word/cycle.
//   E  Bad length (pre+post > 256) rejected with code 1; four 64-sample
//      windows fill the context table and a fifth trigger is rejected code 2;
//      all four are then read back.
//
// Run:  iverilog -g2012 -o build/sim.vvp rtl/window_capture.v tb/tb_window_capture.v
//       vvp build/sim.vvp
// Add +vcd to dump wave.vcd in the vvp working directory.
//==============================================================================

`timescale 1ns / 1ps

module tb_window_capture;

    localparam integer DATA_W    = 16;
    localparam integer MEM_SAMPLES = 512;
    localparam integer WIN_CTX   = 4;
    localparam integer ID_W      = 2;

    //--------------------------------------------------------------------------
    // DUT signals
    //--------------------------------------------------------------------------
    reg                  clk;
    reg                  rst;

    reg                  s_valid;
    wire                 s_ready;
    reg  [DATA_W-1:0]    s_data;

    reg                  trig;
    reg  [8:0]           pre_len;
    reg  [8:0]           post_len;

    wire                 trig_ack;
    wire                 trig_rej;
    wire [ID_W-1:0]      ack_win_id;
    wire [3:0]           rej_code;

    wire [WIN_CTX-1:0]   win_busy;
    wire [WIN_CTX-1:0]   win_ready;

    reg                  rd_start;
    reg  [ID_W-1:0]      rd_win_id;
    wire                 rd_valid;
    reg                  rd_ready;
    wire [DATA_W-1:0]    rd_data;
    wire                 rd_last;
    wire                 rd_busy;

    window_capture dut (
        .clk(clk), .rst(rst),
        .s_valid(s_valid), .s_ready(s_ready), .s_data(s_data),
        .trig(trig), .pre_len(pre_len), .post_len(post_len),
        .trig_ack(trig_ack), .trig_rej(trig_rej),
        .ack_win_id(ack_win_id), .rej_code(rej_code),
        .win_busy(win_busy), .win_ready(win_ready),
        .rd_start(rd_start), .rd_win_id(rd_win_id),
        .rd_valid(rd_valid), .rd_ready(rd_ready),
        .rd_data(rd_data), .rd_last(rd_last), .rd_busy(rd_busy)
    );

    //--------------------------------------------------------------------------
    // Clock (10 ns period)
    //--------------------------------------------------------------------------
    initial clk = 1'b0;
    always #5 clk = ~clk;

    //--------------------------------------------------------------------------
    // Global bookkeeping / monitors
    //--------------------------------------------------------------------------
    integer errors;
    integer cyc;
    integer hs_count;          // accepted input samples
    integer hs_cyc [0:1023];   // cycle stamp of each input handshake
    integer rd_hs;             // completed read handshakes
    integer rd_hs_cyc [0:1023];
    integer rd_prog;           // word index currently presented by do_read
    integer rd_bg_done;        // do_read completion flag
    reg     rd_chk_en;
    integer rd_chk_base;
    integer rd_chk_len;

    // Persistent read-agent process: runs one do_read on command.  Used by
    // Phase C so a read can be in progress while the main sequence issues
    // the second trigger (independent initial process -> real concurrency,
    // and avoids fork/join_none portability quirks).
    reg              rd_agent_go;
    reg              rd_agent_done;
    reg [ID_W-1:0]  rd_agent_wid;
    integer          rd_agent_len;
    integer          rd_agent_base;
    integer          rd_agent_stall_k;
    integer          rd_agent_stall_cyc;

    initial begin
        errors = 0;
        cyc    = 0;
        hs_count = 0;
        rd_hs  = 0;
        rd_prog = -1;
        rd_bg_done = 0;
        rd_chk_en = 1'b0;
        rd_agent_go = 1'b0;
        rd_agent_done = 1'b1;
        rd_agent_wid = {ID_W{1'b0}};
        rd_agent_len = 0;
        rd_agent_base = 0;
        rd_agent_stall_k = -1;
        rd_agent_stall_cyc = 0;
    end

    // Read-agent loop (concurrent with the main sequence).
    initial begin : rd_agent_proc
        forever begin
            @(posedge clk);
            if (rd_agent_go === 1'b1) begin
                rd_agent_go   = 1'b0;
                rd_agent_done = 1'b0;
                do_read(rd_agent_wid, rd_agent_len, rd_agent_base,
                        rd_agent_stall_k, rd_agent_stall_cyc);
                rd_agent_done = 1'b1;
            end
        end
    end

    // Cycle counter + handshake monitors (blocking updates for TB ordering).
    always @(posedge clk) begin
        cyc = cyc + 1;
        if (rst) begin
            hs_count = 0;
            rd_hs    = 0;
        end else begin
            if (s_valid && s_ready) begin
                hs_cyc[hs_count] = cyc;
                hs_count = hs_count + 1;
            end
            if (rd_valid && rd_ready) begin
                rd_hs_cyc[rd_hs] = cyc;
                if (rd_chk_en) begin
                    if (rd_data !== seq16(rd_chk_base + rd_hs)) begin
                        errors = errors + 1;
                        $display("  [FAIL] throughput read word %0d: got %04x exp %04x @%0t",
                                 rd_hs, rd_data, seq16(rd_chk_base + rd_hs), $time);
                    end
                    if (rd_hs == rd_chk_len - 1) begin
                        if (rd_last !== 1'b1) begin
                            errors = errors + 1;
                            $display("  [FAIL] throughput read last flag missing @%0t", $time);
                        end
                    end else if (rd_last !== 1'b0) begin
                        errors = errors + 1;
                        $display("  [FAIL] throughput read early last at word %0d @%0t",
                                 rd_hs, $time);
                    end
                end
                rd_hs = rd_hs + 1;
            end
        end
    end

    // Incrementing 16-bit sample value for sequence index n.
    function [DATA_W-1:0] seq16;
        input integer n;
        begin
            seq16 = n[DATA_W-1:0];
        end
    endfunction

    // Global watchdog.
    initial begin
        #3000000;
        $display("  [FAIL] global watchdog timeout @%0t", $time);
        $finish(2);
    end

    // Optional VCD.
    initial begin
        if ($test$plusargs("vcd")) begin
            $dumpfile("wave.vcd");
            $dumpvars(0, tb_window_capture);
        end
    end

    //--------------------------------------------------------------------------
    // Reset / small helpers
    //--------------------------------------------------------------------------
    task automatic do_reset;
        begin
            rst        = 1'b1;
            s_valid    = 1'b0;
            s_data     = 16'd0;
            trig       = 1'b0;
            pre_len    = 9'd0;
            post_len   = 9'd0;
            rd_start   = 1'b0;
            rd_win_id  = {ID_W{1'b0}};
            rd_ready   = 1'b0;
            rd_chk_en  = 1'b0;
            rd_bg_done = 0;
            rd_prog    = -1;
            rd_agent_go = 1'b0;
            repeat (4) @(posedge clk);
            @(negedge clk);
            rst = 1'b0;
            repeat (2) @(posedge clk);
        end
    endtask

    task automatic wait_ready;
        input [ID_W-1:0] wid;
        input integer max_cyc;
        integer c;
        begin
            c = 0;
            while ((win_ready[wid] !== 1'b1) && (c < max_cyc)) begin
                @(posedge clk);
                c = c + 1;
            end
            if (win_ready[wid] !== 1'b1) begin
                errors = errors + 1;
                $display("  [FAIL] window %0d never became ready @%0t", wid, $time);
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // Drive one input beat whose planned sequence index is n.
    // If do_trig is nonzero, assert a one-cycle trigger on the SAME cycle the
    // beat is presented (sampled at the next posedge), with given lengths.
    // Returns the captured trigger response.  Waits until the beat handshakes.
    //--------------------------------------------------------------------------
    task automatic drive_beat;
        input  integer       n;
        input  integer       do_trig;
        input  [8:0]         pre;
        input  [8:0]         post;
        output integer       ack;
        output integer       rej;
        output [ID_W-1:0]    wid;
        output [3:0]         code;
        integer hs0;
        begin
            @(negedge clk);
            hs0 = hs_count;
            if (hs0 !== n) begin
                errors = errors + 1;
                $display("  [FAIL] drive_beat alignment: planned n=%0d but hs_count=%0d @%0t",
                         n, hs0, $time);
            end
            s_valid = 1'b1;
            s_data  = seq16(n);
            if (do_trig) begin
                trig     = 1'b1;
                pre_len  = pre;
                post_len = post;
            end
            @(posedge clk);          // trigger sampling edge (+ possible write)
            #2;
            if (do_trig) begin
                ack  = trig_ack ? 1 : 0;
                rej  = trig_rej ? 1 : 0;
                wid  = ack_win_id;
                code = rej_code;
                // DUT already sampled the pulse; remove it before next edge.
                trig = 1'b0;
                if ((ack === rej) || ((ack | rej) !== 1)) begin
                    errors = errors + 1;
                    $display("  [FAIL] trigger response neither/both: ack=%0d rej=%0d code=%0d @%0t",
                             ack, rej, code, $time);
                end
            end
            // Wait until this beat has been accepted (edge-polled for Icarus).
            while (hs_count <= hs0) @(posedge clk);
        end
    endtask

    // Trigger-only pulse at the current write frontier (input bus untouched).
    task automatic pulse_trig;
        input  [8:0]      pre;
        input  [8:0]      post;
        output integer    ack;
        output integer    rej;
        output [ID_W-1:0] wid;
        output [3:0]      code;
        begin
            @(negedge clk);
            trig     = 1'b1;
            pre_len  = pre;
            post_len = post;
            @(posedge clk);
            #2;
            ack  = trig_ack ? 1 : 0;
            rej  = trig_rej ? 1 : 0;
            wid  = ack_win_id;
            code = rej_code;
            trig = 1'b0;
        end
    endtask

    //--------------------------------------------------------------------------
    // Read a complete window and check every returned word against the expected
    // sequence base..base+len-1.  When stall_k >= 0, hold rd_ready low for
    // stall_cyc cycles while presenting word stall_k (used to straddle the
    // 512-address wrap at the seq511 -> seq512 boundary).
    //--------------------------------------------------------------------------
    task automatic do_read;
        input [ID_W-1:0] wid;
        input integer    len;
        input integer    base;
        input integer    stall_k;
        input integer    stall_cyc;
        integer k;
        integer c;
        begin
            while (win_ready[wid] !== 1'b1) @(posedge clk);
            @(negedge clk);
            rd_start  = 1'b1;
            rd_win_id = wid;
            rd_ready  = 1'b0;
            @(negedge clk);
            rd_start  = 1'b0;

            for (k = 0; k < len; k = k + 1) begin
                while (rd_valid !== 1'b1) @(posedge clk);
                rd_prog = k;
                #1;
                if (rd_data !== seq16(base + k)) begin
                    errors = errors + 1;
                    $display("  [FAIL] read wid=%0d k=%0d: got %04x expected %04x @%0t",
                             wid, k, rd_data, seq16(base + k), $time);
                end
                if (rd_last !== ((k == len - 1) ? 1'b1 : 1'b0)) begin
                    errors = errors + 1;
                    $display("  [FAIL] read wid=%0d k=%0d last flag=%b expected %b @%0t",
                             wid, k, rd_last, ((k == len-1) ? 1'b1 : 1'b0), $time);
                end
                if (k == stall_k) begin
                    rd_ready = 1'b0;
                    for (c = 0; c < stall_cyc; c = c + 1) begin
                        @(posedge clk);
                        #1;
                        if (rd_valid !== 1'b1) begin
                            errors = errors + 1;
                            $display("  [FAIL] rd_valid dropped during stall k=%0d @%0t", k, $time);
                        end
                        if (rd_data !== seq16(base + k)) begin
                            errors = errors + 1;
                            $display("  [FAIL] read data changed during stall k=%0d @%0t", k, $time);
                        end
                    end
                    @(negedge clk);
                end
                rd_ready = 1'b1;
                @(posedge clk);          // handshake of word k
                #1;
                @(negedge clk);
                rd_ready = 1'b0;
            end

            repeat (2) @(posedge clk);
            if (rd_busy !== 1'b0) begin
                errors = errors + 1;
                $display("  [FAIL] rd_busy still asserted after read wid=%0d @%0t", wid, $time);
            end
            if (win_ready[wid] !== 1'b0) begin
                errors = errors + 1;
                $display("  [FAIL] window wid=%0d was not released after read @%0t", wid, $time);
            end
            rd_bg_done = 1;
        end
    endtask

    //--------------------------------------------------------------------------
    // Phase A: overlapping windows + address wrap + read-side stall.
    //--------------------------------------------------------------------------
    task automatic phase_overlap;
        integer n;
        integer a1, r1, a2, r2;
        reg [ID_W-1:0] id1, id2;
        reg [3:0]      code1, code2;
        begin
            $display("---- Phase A: overlapping windows / wrap / read stall ----");
            do_reset;

            for (n = 0; n < 400; n = n + 1)
                drive_beat(n, 0, 9'd0, 9'd0, a1, r1, id1, code1);

            // T=400, pre=128, post=128 -> W1 = [272,528), length 256.
            drive_beat(400, 1, 9'd128, 9'd128, a1, r1, id1, code1);
            if (!(a1 === 1 && r1 === 0 && id1 === 2'd0 && code1 === 4'd0)) begin
                errors = errors + 1;
                $display("  [FAIL] W1 trigger response ack=%0d rej=%0d id=%0d code=%0d",
                         a1, r1, id1, code1);
            end

            for (n = 401; n < 450; n = n + 1)
                drive_beat(n, 0, 9'd0, 9'd0, a1, r1, id1, code1);

            // T=450, pre=100, post=100 -> W2 = [350,550), length 200.
            // Overlap with W1 on [350,528): 178 shared samples.
            drive_beat(450, 1, 9'd100, 9'd100, a2, r2, id2, code2);
            if (!(a2 === 1 && r2 === 0 && id2 === 2'd1 && code2 === 4'd0)) begin
                errors = errors + 1;
                $display("  [FAIL] W2 trigger response ack=%0d rej=%0d id=%0d code=%0d",
                         a2, r2, id2, code2);
            end

            for (n = 451; n <= 560; n = n + 1)
                drive_beat(n, 0, 9'd0, 9'd0, a1, r1, id1, code1);
            @(negedge clk);
            s_valid = 1'b0;

            wait_ready(2'd0, 200);
            wait_ready(2'd1, 200);
            if (win_ready !== 4'b0011) begin
                errors = errors + 1;
                $display("  [FAIL] win_ready=%b expected 0011", win_ready);
            end

            // Shared samples live in a single physical slot.
            if (dut.mem[8] !== 16'd520) begin
                errors = errors + 1;
                $display("  [FAIL] shared slot mem[8]=%04x expected 0520 (seq520)", dut.mem[8]);
            end
            if (dut.mem[0] !== 16'd512) begin
                errors = errors + 1;
                $display("  [FAIL] wrap slot mem[0]=%04x expected 0200 (seq512)", dut.mem[0]);
            end

            // Read W1; stall on word 239 = seq511 at address 511, so the
            // held boundary is followed by the address wrap to slot 0/seq512.
            do_read(2'd0, 256, 272, 239, 24);

            if (win_ready[1] !== 1'b1) begin
                errors = errors + 1;
                $display("  [FAIL] W2 lost readiness after W1 read");
            end
            if (dut.mem[8] !== 16'd520) begin
                errors = errors + 1;
                $display("  [FAIL] shared slot mem[8] changed after W1 release: %04x", dut.mem[8]);
            end

            // Read W2; stall at its own seq511 boundary (word 161).
            do_read(2'd1, 200, 350, 161, 12);

            if (win_busy !== 4'b0000) begin
                errors = errors + 1;
                $display("  [FAIL] contexts still busy after overlap reads: %b", win_busy);
            end
            $display("---- Phase A finished (errors so far=%0d) ----", errors);
        end
    endtask

    //--------------------------------------------------------------------------
    // Phase B: two disjoint 256-sample windows fill storage; third rejected.
    //--------------------------------------------------------------------------
    task automatic phase_fill_reject;
        integer n;
        integer a, r;
        reg [ID_W-1:0] id;
        reg [3:0]      code;
        integer ca, cr;
        reg [ID_W-1:0] cid;
        reg [3:0]      ccode;
        begin
            $display("---- Phase B: two 256 windows fill 512; third trigger ----");
            do_reset;

            for (n = 0; n < 256; n = n + 1)
                drive_beat(n, 0, 9'd0, 9'd0, a, r, id, code);

            // A: T=256 pre=256 post=0 -> [0,256).
            drive_beat(256, 1, 9'd256, 9'd0, a, r, id, code);
            if (!(a === 1 && r === 0 && id === 2'd0)) begin
                errors = errors + 1;
                $display("  [FAIL] window A ack=%0d rej=%0d id=%0d code=%0d", a, r, id, code);
            end

            for (n = 257; n < 512; n = n + 1)
                drive_beat(n, 0, 9'd0, 9'd0, a, r, id, code);

            // Present beat 512 together with trigger B: T=512 pre=256 post=0
            // -> B = [256,512).  Its trigger-cycle beat aliases A's slot 0 and
            // the DUT back-pressures it; the trigger itself is still accepted.
            @(negedge clk);
            if (hs_count !== 512) begin
                errors = errors + 1;
                $display("  [FAIL] hs_count=%0d before B, expected 512", hs_count);
            end
            s_valid  = 1'b1;
            s_data   = 16'd512;
            trig     = 1'b1;
            pre_len  = 9'd256;
            post_len = 9'd0;
            @(posedge clk);
            #2;
            if (!(trig_ack === 1'b1 && trig_rej === 1'b0 && ack_win_id === 2'd1)) begin
                errors = errors + 1;
                $display("  [FAIL] window B response ack=%b rej=%b id=%0d code=%0d",
                         trig_ack, trig_rej, ack_win_id, rej_code);
            end
            trig = 1'b0;

            repeat (3) @(posedge clk);
            if (s_ready !== 1'b0) begin
                errors = errors + 1;
                $display("  [FAIL] s_ready=%b expected 0 under full pinned storage", s_ready);
            end
            if (hs_count !== 512) begin
                errors = errors + 1;
                $display("  [FAIL] stalled beat accepted, hs_count=%0d", hs_count);
            end
            if (win_busy !== 4'b0011 || win_ready !== 4'b0011) begin
                errors = errors + 1;
                $display("  [FAIL] status busy=%b ready=%b expected 0011/0011",
                         win_busy, win_ready);
            end
            if (dut.mem[0]   !== 16'd0   || dut.mem[255] !== 16'd255 ||
                dut.mem[256] !== 16'd256 || dut.mem[511] !== 16'd511) begin
                errors = errors + 1;
                $display("  [FAIL] pre-reject region contents corrupted: m0=%04x m255=%04x m256=%04x m511=%04x",
                         dut.mem[0], dut.mem[255], dut.mem[256], dut.mem[511]);
            end

            // Third trigger C at T=512: pre=0 post=256 -> [512,768), whose
            // residues 0..255 alias window A's distinct sequences 0..255.
            pulse_trig(9'd0, 9'd256, ca, cr, cid, ccode);
            if (!(cr === 1 && ca === 0 && ccode === 4'd3)) begin
                errors = errors + 1;
                $display("  [FAIL] third trigger response ack=%0d rej=%0d code=%0d (expected rej/code3)",
                         ca, cr, ccode);
            end

            repeat (2) @(posedge clk);
            if (win_busy !== 4'b0011) begin
                errors = errors + 1;
                $display("  [FAIL] contexts changed after rejected third trigger: %b", win_busy);
            end
            if (hs_count !== 512 || s_ready !== 1'b0) begin
                errors = errors + 1;
                $display("  [FAIL] write state changed after reject: hs=%0d ready=%b",
                         hs_count, s_ready);
            end
            if (dut.mem[0] !== 16'd0 || dut.mem[256] !== 16'd256) begin
                errors = errors + 1;
                $display("  [FAIL] first windows' data changed after rejection");
            end

            // Withdraw the stalled input beat, then read both promised windows.
            @(negedge clk);
            s_valid = 1'b0;
            s_data  = 16'd0;
            repeat (2) @(posedge clk);

            do_read(2'd0, 256, 0,   -1, 0);
            do_read(2'd1, 256, 256, -1, 0);

            if (win_busy !== 4'b0000) begin
                errors = errors + 1;
                $display("  [FAIL] contexts remain after Phase B reads: %b", win_busy);
            end
            $display("---- Phase B finished (errors so far=%0d) ----", errors);
        end
    endtask

    //--------------------------------------------------------------------------
    // Phase C: second trigger arrives during an in-progress read of W1.
    //--------------------------------------------------------------------------
    task automatic phase_trig_during_read;
        integer n;
        integer a, r;
        reg [ID_W-1:0] id;
        reg [3:0]      code;
        integer a2, r2;
        reg [ID_W-1:0] id2;
        reg [3:0]      code2;
        begin
            $display("---- Phase C: trigger while previous window is read ----");
            do_reset;

            // W1 = [0,100): trigger at T=100 pre=100 post=0.
            for (n = 0; n < 100; n = n + 1)
                drive_beat(n, 0, 9'd0, 9'd0, a, r, id, code);
            drive_beat(100, 1, 9'd100, 9'd0, a, r, id, code);
            if (!(a === 1 && id === 2'd0)) begin
                errors = errors + 1;
                $display("  [FAIL] W1 setup response ack=%0d id=%0d", a, id);
            end

            // History up to sequence 159.
            for (n = 101; n < 160; n = n + 1)
                drive_beat(n, 0, 9'd0, 9'd0, a, r, id, code);
            @(negedge clk);
            s_valid = 1'b0;

            // Start reading W1 through the concurrent read agent; stall long at
            // word 50.  Coordinate through rd_hs maintained by the clocked
            // monitor, so the second trigger is issued while W1 is still pinned.
            rd_agent_wid       = 2'd0;
            rd_agent_len       = 100;
            rd_agent_base      = 0;
            rd_agent_stall_k   = 50;
            rd_agent_stall_cyc = 120;
            rd_agent_done      = 1'b0;
            rd_agent_go        = 1'b1;

            while (rd_hs < 20) begin @(posedge clk); #1; end
            repeat (2) @(posedge clk);

            // Second trigger on the same beat as sequence 160:
            // T=160 pre=70 post=30 -> W2 = [90,190), sharing [90,100) with W1.
            drive_beat(160, 1, 9'd70, 9'd30, a2, r2, id2, code2);
            if (!(a2 === 1 && r2 === 0 && id2 === 2'd1 && code2 === 4'd0)) begin
                errors = errors + 1;
                $display("  [FAIL] W2 during read response ack=%0d rej=%0d id=%0d code=%0d",
                         a2, r2, id2, code2);
            end

            // W2 post samples are sequences 160..189 (beat 160 already sent).
            for (n = 161; n <= 189; n = n + 1)
                drive_beat(n, 0, 9'd0, 9'd0, a, r, id, code);
            @(negedge clk);
            s_valid = 1'b0;

            // Wait for the agent's W1 read to finish and release context 0.
            while (rd_agent_done !== 1'b1) begin @(posedge clk); #1; end
            repeat (2) @(posedge clk);
            wait_ready(2'd1, 300);

            // Shared samples must still be readable through W2 after W1 release.
            if (dut.mem[95] !== 16'd95) begin
                errors = errors + 1;
                $display("  [FAIL] shared seq95 slot mem[95]=%04x", dut.mem[95]);
            end
            do_read(2'd1, 100, 90, 60, 10);

            if (win_busy !== 4'b0000) begin
                errors = errors + 1;
                $display("  [FAIL] contexts remain after Phase C: %b", win_busy);
            end
            $display("---- Phase C finished (errors so far=%0d) ----", errors);
        end
    endtask

    //--------------------------------------------------------------------------
    // Phase D: sustained throughput, one handshake per clock on both ports.
    //--------------------------------------------------------------------------
    task automatic phase_throughput;
        integer n;
        integer gap;
        integer max_in_gap;
        integer max_rd_gap;
        integer a, r;
        reg [ID_W-1:0] id;
        reg [3:0]      code;
        begin
            $display("---- Phase D: sustained 1 item/cycle throughput ----");
            do_reset;

            // Tight input stream of 300 beats with no committed window:
            // s_ready must stay high and handshakes must be consecutive cycles.
            @(negedge clk);
            s_valid = 1'b1;
            for (n = 0; n < 300; n = n + 1) begin
                s_data = seq16(n);
                while (hs_count !== n + 1) begin @(posedge clk); #1; end
            end
            @(negedge clk);
            s_valid = 1'b0;

            max_in_gap = 0;
            for (n = 1; n < 300; n = n + 1) begin
                gap = hs_cyc[n] - hs_cyc[n-1];
                if (gap > max_in_gap) max_in_gap = gap;
                if (gap !== 1) begin
                    errors = errors + 1;
                    $display("  [FAIL] input handshake gap at n=%0d: %0d cycles", n, gap);
                end
            end
            if (max_in_gap !== 1)
                $display("  [INFO] max input gap=%0d", max_in_gap);

            // Trigger a 256-sample window at the current frontier T=300 with
            // pre=256 -> [44,300), all samples already in the ring.
            pulse_trig(9'd256, 9'd0, a, r, id, code);
            if (!(a === 1 && id === 2'd0)) begin
                errors = errors + 1;
                $display("  [FAIL] throughput window trigger ack=%0d id=%0d code=%0d", a, id, code);
            end
            wait_ready(2'd0, 50);

            // Continuous read with ready tied high; monitor checks every word.
            rd_chk_en  = 1'b1;
            rd_chk_base = 44;
            rd_chk_len  = 256;
            rd_ready    = 1'b1;
            @(negedge clk);
            rd_start  = 1'b1;
            rd_win_id = 2'd0;
            @(negedge clk);
            rd_start = 1'b0;

            while (rd_hs < 256) begin @(posedge clk); #1; end
            @(negedge clk);
            rd_ready = 1'b0;
            rd_chk_en = 1'b0;
            repeat (2) @(posedge clk);

            max_rd_gap = 0;
            for (n = 1; n < 256; n = n + 1) begin
                gap = rd_hs_cyc[n] - rd_hs_cyc[n-1];
                if (gap > max_rd_gap) max_rd_gap = gap;
                if (gap !== 1) begin
                    errors = errors + 1;
                    $display("  [FAIL] read handshake gap at word %0d: %0d cycles", n, gap);
                end
            end
            if (max_rd_gap !== 1)
                $display("  [INFO] max read gap=%0d", max_rd_gap);
            if (rd_busy !== 1'b0) begin
                errors = errors + 1;
                $display("  [FAIL] read engine busy after throughput read");
            end

            // Release the window by reading? The throughput read already
            // handshaked the last word, so the context is released by the DUT.
            if (win_busy !== 4'b0000) begin
                errors = errors + 1;
                $display("  [FAIL] throughput window context not released: %b", win_busy);
            end
            $display("---- Phase D finished (errors so far=%0d) ----", errors);
        end
    endtask

    //--------------------------------------------------------------------------
    // Phase E: length rejection (code 1) and context-table exhaustion (code 2).
    //--------------------------------------------------------------------------
    task automatic phase_context_limit;
        integer n;
        integer a, r;
        reg [ID_W-1:0] id;
        reg [3:0]      code;
        integer ca, cr;
        reg [ID_W-1:0] cid;
        reg [3:0]      ccode;
        begin
            $display("---- Phase E: bad length + context limit ----");
            do_reset;

            // pre=200 + post=100 = 300 > 256 at T=0.
            pulse_trig(9'd200, 9'd100, ca, cr, cid, ccode);
            if (!(cr === 1 && ca === 0 && ccode === 4'd1)) begin
                errors = errors + 1;
                $display("  [FAIL] over-length trigger response ack=%0d rej=%0d code=%0d",
                         ca, cr, ccode);
            end
            if (win_busy !== 4'b0000) begin
                errors = errors + 1;
                $display("  [FAIL] context allocated after bad-length trigger: %b", win_busy);
            end

            // Four disjoint 64-sample windows:
            // W0 [0,64)   trig T=64   pre=64
            // W1 [64,128) trig T=128  pre=64
            // W2 [128,192) trig T=192 pre=64
            // W3 [192,256) trig T=256 pre=64
            for (n = 0; n < 64; n = n + 1)
                drive_beat(n, 0, 9'd0, 9'd0, a, r, id, code);
            drive_beat(64, 1, 9'd64, 9'd0, a, r, id, code);
            if (!(a === 1 && id === 2'd0)) begin errors = errors + 1; $display("  [FAIL] W0 id=%0d ack=%0d", id, a); end

            for (n = 65; n < 128; n = n + 1)
                drive_beat(n, 0, 9'd0, 9'd0, a, r, id, code);
            drive_beat(128, 1, 9'd64, 9'd0, a, r, id, code);
            if (!(a === 1 && id === 2'd1)) begin errors = errors + 1; $display("  [FAIL] W1 id=%0d ack=%0d", id, a); end

            for (n = 129; n < 192; n = n + 1)
                drive_beat(n, 0, 9'd0, 9'd0, a, r, id, code);
            drive_beat(192, 1, 9'd64, 9'd0, a, r, id, code);
            if (!(a === 1 && id === 2'd2)) begin errors = errors + 1; $display("  [FAIL] W2 id=%0d ack=%0d", id, a); end

            for (n = 193; n < 256; n = n + 1)
                drive_beat(n, 0, 9'd0, 9'd0, a, r, id, code);
            drive_beat(256, 1, 9'd64, 9'd0, a, r, id, code);
            if (!(a === 1 && id === 2'd3)) begin errors = errors + 1; $display("  [FAIL] W3 id=%0d ack=%0d", id, a); end
            s_valid = 1'b0;

            if (win_busy !== 4'b1111) begin
                errors = errors + 1;
                $display("  [FAIL] win_busy=%b expected 1111", win_busy);
            end

            // Fifth trigger: valid length/capacity but no free context.
            pulse_trig(9'd1, 9'd1, ca, cr, cid, ccode);
            if (!(cr === 1 && ca === 0 && ccode === 4'd2)) begin
                errors = errors + 1;
                $display("  [FAIL] fifth trigger response ack=%0d rej=%0d code=%0d (expected code2)",
                         ca, cr, ccode);
            end
            if (win_busy !== 4'b1111) begin
                errors = errors + 1;
                $display("  [FAIL] table changed after context exhaustion reject: %b", win_busy);
            end

            do_read(2'd0, 64, 0,   -1, 0);
            do_read(2'd1, 64, 64,  -1, 0);
            do_read(2'd2, 64, 128, -1, 0);
            do_read(2'd3, 64, 192, -1, 0);

            if (win_busy !== 4'b0000) begin
                errors = errors + 1;
                $display("  [FAIL] contexts remain after Phase E reads: %b", win_busy);
            end
            $display("---- Phase E finished (errors so far=%0d) ----", errors);
        end
    endtask

    //--------------------------------------------------------------------------
    // Main sequence
    //--------------------------------------------------------------------------
    initial begin
        // Give the clock/reset a clean start.
        rst       = 1'b1;
        s_valid   = 1'b0;
        s_data    = 16'd0;
        trig      = 1'b0;
        pre_len   = 9'd0;
        post_len  = 9'd0;
        rd_start  = 1'b0;
        rd_win_id = 2'd0;
        rd_ready  = 1'b0;
        repeat (2) @(posedge clk);

        phase_overlap;
        phase_fill_reject;
        phase_trig_during_read;
        phase_throughput;
        phase_context_limit;

        $display("==============================================================");
        if (errors === 0) begin
            $display(" ALL SELF-CHECK TESTS PASSED");
            $display("==============================================================");
            $finish(0);
        end else begin
            $display(" %0d CHECK(S) FAILED", errors);
            $display("==============================================================");
            $finish(1);
        end
    end

endmodule
