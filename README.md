# window_capture —— 环形历史采样与多窗口读取（可综合 Verilog）

本交付实现一个 512×16 样本的环形历史存储器，支持**最多 4 个在途触发窗口**、
每窗前后长度由输入决定（`pre_len + post_len ≤ 256`），以及带反压的连续窗口读取。
它解决的核心竞态是：

> 采集侧还在读上一个窗口时收到第二次触发，环形历史可能回绕并覆盖“已经承诺给
> 第一份数据”的样本。

设计用**单调序号 + 单份物理存储 + 窗口区间钉住（pin）+ 准入时模 512 别名分析**
保证：

- 第二次触发被接受时，两个（乃至多个）重叠窗口的完整数据都可读；重叠的共享样本
  在 512 存储器中**只保存一份**，两个窗口读同一物理字；
- 容量不足（或序号别名冲突）时**明确拒绝**（`trig_rej` + 原因码），且不修改任何
  已有窗口、指针或存储器；
- 输入侧与读取侧均为 valid/ready 握手，无停收时各每拍传输一个样本/一个字；
- 全部状态在同一个时钟进程中赋值，组合逻辑带默认值，**综合不产生锁存器**
  （Yosys `check` 0 problems，网表中无 `$latch`/`$_DLATCH` 单元）。

---

## 1. 目录结构

```
/workspace
├── rtl/
│   └── window_capture.v        # 可综合 RTL（Verilog-2001 风格，Icarus/Yosys 均可编译）
├── tb/
│   └── tb_window_capture.v     # 自检 testbench（5 个阶段，参考期望按序号直接计算）
├── synth/
│   └── synth.ys                # Yosys 综合脚本（synth + check + stat + 写网表）
├── run_sim.bat                 # Windows：一键编译并运行自检仿真
├── run_synth.bat               # Windows：一键 Yosys 综合并检查 ERROR/锁存器
├── scripts/
│   ├── run_sim.sh              # Linux：等价仿真脚本
│   └── run_synth.sh            # Linux：等价综合脚本
└── README.md
```

运行后生成 `build/`：`sim.vvp`、`sim.log`、`synth.log`、
`window_capture_synth.v`（综合网表）等。

---

## 2. 窗口与序号的时序约定

每个被接受的输入样本获得单调递增序号 `wr_seq`（复位后从 0 开始），写入：

```
mem[wr_seq[8:0]] <= s_data;     // 物理槽位 = 序号 mod 512
wr_seq           <= wr_seq + 1;
```

触发在时钟上升沿被采样。设该沿当前的写指针为 `T = wr_seq`（即同一周期
` s_data` 上的样本序号就是 `T`），则请求窗口是**半开序号区间**：

```
窗口 = [ T - pre_len , T + post_len )
长度 L = pre_len + post_len        (1 ≤ L ≤ 256)
```

- `pre_len`：触发沿之前的样本数（不含触发样本本身）；
- `post_len`：从触发沿样本开始向后的样本数。`post_len > 0` 时，触发周期上的
  `s_data`（序号 `T`）是窗口的第一个后置样本；`post_len = 0` 时窗口结束于 `T`，
  触发样本不属于该窗口。
- 若触发周期 `s_valid=1` 且 `s_ready=1`，触发样本与触发在同一沿被写入，
  准入判断使用的是提交前的上下文表，时序无歧义（TB 的 `drive_beat` 逐拍对齐
  `hs_count` 与序号，专门覆盖“同拍触发”）。

---

## 3. 接口

| 端口 | 方向 | 位宽 | 说明 |
|---|---|---:|---|
| `clk` | in | 1 | 时钟 |
| `rst` | in | 1 | 同步高有效复位 |
| `s_valid` | in | 1 | 输入样本有效 |
| `s_ready` | out | 1 | 输入可接收；组合输出。下一个序号写入会与已钉住窗口发生**异序号别名**时拉低（输入反压） |
| `s_data` | in | 16 | 输入样本 |
| `trig` | in | 1 | 触发脉冲（建议单周期） |
| `pre_len` | in | 9 | 触发前长度（有效和 ≤256） |
| `post_len` | in | 9 | 触发后长度（含触发拍，当 >0） |
| `trig_ack` | out | 1 | 接受应答，触发采样后一拍拉高一个周期 |
| `trig_rej` | out | 1 | 拒绝脉冲，触发采样后一拍拉高一个周期 |
| `ack_win_id` | out | 2 | 接受时分配的上下文号 `0..3` |
| `rej_code` | out | 4 | 拒绝原因码（见下） |
| `win_busy[3:0]` | out | 4 | 各上下文已提交（区间已钉住） |
| `win_ready[3:0]` | out | 4 | 各窗口后置样本已全部采集、可以开始读 |
| `rd_start` | in | 1 | 读命令脉冲（单周期） |
| `rd_win_id` | in | 2 | 要读的上下文号 |
| `rd_valid` | out | 1 | 读数据有效 |
| `rd_ready` | in | 1 | 读端可接收（可随时拉低停收） |
| `rd_data` | out | 16 | 当前读样本（`rd_valid && !rd_ready` 期间保持稳定） |
| `rd_last` | out | 1 | 当前字是窗口最后一个字 |
| `rd_busy` | out | 1 | 读引擎忙（一次只服务一个读） |

### 拒绝码 `rej_code`

| 码 | 含义 | 动作 |
|---:|---|---|
| 0 | 无拒绝 | — |
| 1 | 长度非法：`pre_len + post_len == 0` 或 `> 256` | 不改变任何状态 |
| 2 | 4 个窗口上下文全部在途（无空闲 context） | 不改变任何状态 |
| 3 | 容量/别名冲突：候选区间中存在样本，其 512 槽位已被某个**不同序号**的已提交窗口占用 | 不改变任何状态 |

> 设计决策：空窗口（`pre=post=0`）没有样本可交付，按码 1 显式拒绝；所有规定的
> 测试用例长度均 ≥1。

### 读通道协议

1. 轮询 `win_ready[id]`（或等待其拉高）；
2. 在某个下降沿/合适时刻给一个周期 `rd_start=1`、`rd_win_id=id`；
3. 读引擎从 `mem[ctx_s[id] mod 512]` 取第一个字，随后 `rd_valid=1`，
   按序号递增输出 `L` 个字，最后一个字 `rd_last=1`；
4. 握手条件为 `rd_valid && rd_ready`。主机可在任意字（包括最后一个字）停收：
   `rd_ready=0` 时数据、`rd_last`、序号游标和计数全部保持；
5. 最后一个字握手后，该上下文释放（`win_busy[id]` 拉低），`rd_busy` 拉低。

共享槽位的钉住是所有覆盖区间的**并集**：一个窗口读完释放只解除它自己的钉住；
只要还有另一个重叠窗口未读完，共享槽位仍受保护，另一窗口可继续读。

---

## 4. 正确性机制（为什么两个重叠窗口都完整）

### 4.1 单份存储 + 区间钉住，而不是窗口拷贝

512×16 的 `mem` 是唯一的样本存储。每个已接受窗口只在上下文表里保存
`[ctx_s, ctx_e, ctx_len]`（外加有效/完成位），**不复制样本**。因此重叠区间中
相同序号对应同一个物理字，天然“共享样本只保存一份”。

### 4.2 两类“碰撞”严格区分

两个序号 `x`、`y` 映射到同一槽位当且仅当 `x ≡ y (mod 512)`：

- **`x == y`（真实重叠）**：两个窗口本来就包含同一序列样本，允许共享；
- **`x != y`（模 512 别名）**：例如序号 `0` 与 `512` 争用 `mem[0]`，
  这才是容量冲突，必须在准入时拒绝（码 3），并由写反压持续保护。

### 4.3 准入的紧凑循环弧判定（无 256×4 展开）

候选区间 `I=[cs, cs+clen)` 与已提交窗口 `J=[js, js+jlen)`，长度均 ≤256 = M/2
（M=512，由长度闸门保证）。令：

```
dj0 = (cs[8:0] - js[8:0])            // 9 位回绕，即候选起点残差在 J 弧内的循环偏移
d   = cs - js - zero_ext(dj0)         // 32 位无符号运算，d 是 M 的倍数
```

- 若 `dj0 < jlen`：候选第一个样本的残差已落在 J 的弧内，整个重叠段配对序号差
  恒为 `d`。`d == 0` 表示同一批真实序号（共享，放行）；`d != 0` 为别名冲突。
- 否则候选弧要越过偏移坐标在 M 处的回绕才进入 J 弧，第一个匹配候选偏移为
  `k0 = M - dj0`；若 `k0 < clen`，重叠段配对序号差恒为 `d + M`，
  `d + M != 0` 即冲突（`d + M == 0` 是相差一个环块的真实同序号重叠）。

两种情形互斥（两弧长都 ≤ M/2）。该判定把原“逐样本 × 4 上下文”的展开检查
压缩为每上下文几条加减/比较，综合快速、网表小。其与暴力逐点判定的等价性已用
33 个定向向量 + 300 000 个随机向量交叉验证（见第 7 节）。

### 4.4 运行期写保护

`assign s_ready = ~write_conflict(wr_seq)`：每个待写序号都对所有有效上下文做
同样的别名检查。因此即使准入后指针继续前进，任何会覆盖钉住槽位的异序号写入
都会被 `s_ready=0` 拦下（输入侧停收），窗口数据在其全部读完成前不会被回绕覆盖。

### 4.5 无锁存器编码

- 所有时序状态只在**一个** `always @(posedge clk)` 中赋值，复位完整；
- 组合逻辑（`s_ready` 的函数、`free_found/free_id` 的 `always @*`）开头先给
  默认值，再在循环中更新；
- 函数内局部变量均显式声明并在入口赋值；
- 读 FSM 在停收分支不更新任何寄存器。

---

## 5. 自检 testbench 的五个阶段

`tb/tb_window_capture.v` 内置：

- 参考样本函数 `seq16(n) = n[15:0]`（递增 16 位样本，期望窗口直接由
  触发前后计数从输入序列计算）；
- 周期计数器与握手记录器：检查每个输入握手/读握手的周期间隔，D 阶段断言
  连续 300 个输入拍与 256 个读拍的间隔全部为 1（每拍一项）；
- 读数据/`rd_last` 逐拍参考检查；
- 3 000 000 ns 全局看门狗；失败计数非零则 `$finish(1)`。

| 阶段 | 覆盖点 |
|---|---|
| **A 重叠 + 回绕 + 读停收** | 先送 0..399；在序号 400 同拍触发 W1=`[272,528)`（pre128/post128，id0）；在序号 450 同拍触发 W2=`[350,550)`（pre100/post100，id1）。断言共享序号 520 落在 `mem[8]=520`、回绕序号 512 落在 `mem[0]=512`。读 W1（256 字，基址 272）时在第 239 字（序号 511/槽 511）停收 24 拍，**跨过 511→0 地址回绕**；W1 释放后 `mem[8]` 不变且 W2 仍可读；再以第 161 字停收 12 拍读 W2（200 字，基址 350）；最后 `win_busy=0` |
| **B 满载 2×256 + 第三次触发拒绝（规定动作）** | 送 0..255；在序号 256 同拍触发 A=`[0,256)`（pre256/post0，id0）；继续送 257..511；在握手计数=512 的对齐周期呈现样本 512 并触发 B=`[256,512)`（pre256/post0，id1）——此时 A 别名槽 0 使 `s_ready=0`，序号 512 的 beat 被正确扣留；检查 `mem[0..511]` 内容为 0..511。随后发起第三次 C=`[512,768)`（pre0/post256），**期望 `trig_rej=1, rej_code=3, trig_ack=0`**，且 `win_busy/win_ready=0011`、`hs_count=512`、`s_ready=0`、存储器不变；撤下输入后分别完整读回 A、B，最后 `win_busy=0` |
| **C 读进行中收到第二次触发** | W1=`[0,100)`（T=100，pre100/post0，id0）；后台读 W1 并在第 50 字停收 120 拍；读了 20 拍后在序号 160 同拍触发 W2=`[90,190)`（pre70/post30），期望**应答 id1**（证明读未结束时第二触发被接受，重叠段 `[90,100)` 共享）；补齐 161..189 后置样本；等 W1 读完成释放 context0；检查 `mem[95]=95` 后带停收读 W2（100 字，基址 90，第 60 字停 10 拍）；`win_busy=0`。TB 用独立 `initial` 读代理进程 + 时钟沿轮询协调并发激励 |
| **D 每拍吞吐** | 连续 300 拍 `s_valid=1` 送递增样本，断言每两个相邻握手的周期差为 1；在前沿 300 处触发 `[44,300)`（pre256/post0，id0）；`rd_ready` 恒 1 读 256 字，监视器逐拍比对 `seq16(44+k)`、`rd_last` 位置和读握手周期差全为 1 |
| **E 长度越界 + 上下文上限** | `(pre,post)=(200,100)` 和=300 → 码 1，`win_busy=0`；在 T=64/128/192/256 分别建 4 个 64 样本窗口 `[0,64)/[64,128)/[128,192)/[192,256)`（id0..3），`win_busy=1111`；再发 `(1,1)` → 码 2 且表不变；依次读回 4 个窗口后 `win_busy=0` |

成功时最后打印：

```
==============================================================
 ALL SELF-CHECK TESTS PASSED
==============================================================
```

并以退出码 0 结束；任何检查失败会打印 `N CHECK(S) FAILED` 并以退出码 1 结束。

---

## 6. Windows 下的仿真与综合命令

前置条件（需自行安装并加入 PATH；本仓库不附带工具）：

- **Icarus Verilog for Windows**（提供 `iverilog.exe`、`vvp.exe`），
  例如 <https://bleyer.org/icarus/> 或 Icarus 官方构建；
- **Yosys**（提供 `yosys.exe`），例如 <https://yosyshq.net/yosys/>。

### 6.1 一键自检仿真

在仓库根目录双击或在 `cmd` 中执行：

```bat
run_sim.bat
```

脚本会创建 `build\`，编译 `rtl\window_capture.v` 与
`tb\tb_window_capture.v`（`-g2012 -Wall`），运行 `vvp`，把完整输出写入
`build\sim.log` 并回显；只有日志中出现 `ALL SELF-CHECK TESTS PASSED` 时
退出码为 0。

导出波形（用 GTKWave 打开当前目录下的 `wave.vcd`）：

```bat
run_sim.bat +vcd
```

等价的原始命令：

```bat
mkdir build
iverilog -g2012 -Wall -o build\sim.vvp rtl\window_capture.v tb\tb_window_capture.v
vvp build\sim.vvp
vvp build\sim.vvp +vcd
```

### 6.2 一键综合（无锁存器检查）

```bat
run_synth.bat
```

等价原始命令：

```bat
mkdir build
yosys -s synth\synth.ys
```

`synth/synth.ys` 内容：

```tcl
read_verilog rtl/window_capture.v
synth -top window_capture
check
stat
write_verilog -noexpr build/window_capture_synth.v
```

`run_synth.bat` 会：检查 Yosys 退出码；在 `build\synth.log` 中扫描 `ERROR`；
扫描锁存单元记号 `$latch`/`$_DLATCH`；确认 `build\window_capture_synth.v`
已生成。任一不满足即退出码 1。

---

## 7. Linux 下的等价命令与本机验证结果

仓库附带可执行脚本（bash）：

```bash
./scripts/run_sim.sh          # 编译 + 全部自检，日志 tee 到 build/sim.log
./scripts/run_sim.sh +vcd     # 额外生成 ./wave.vcd
./scripts/run_synth.sh        # Yosys 综合 + ERROR/锁存扫描
```

本机（Linux）实际验证结果（2026-12-11，仅使用机器上已有工具，未安装任何
软件，未使用 Docker/WSL 调用）：

| 项目 | 工具/版本 | 结果 |
|---|---|---|
| RTL + TB 编译仿真 | Icarus Verilog `11.0`（`iverilog`/`vvp`） | 编译仅 1 条良性警告（`@*` 对数组 `ctx_v` 全部 4 个字敏感）；五个阶段全部 `errors so far=0`，打印 `ALL SELF-CHECK TESTS PASSED`，脚本退出 0（日志 `build/sim.log`） |
| 综合与无锁存检查 | Yosys `0.23`（`7ce5011c24b`） | 约 17 s 墙钟 / 9 s CPU、峰值内存约 90 MB；`check` 两次均 `Found and reported 0 problems`；日志 0 条 `ERROR`；网表 `build/window_capture_synth.v`（约 2.6 MB）中 `$latch`/`$_DLATCH` 计数为 0；`run_synth.sh` 输出 `[PASS] synthesis clean` |
| 综合后网表门级仿真（附加） | `iverilog` + `/usr/share/yosys/simcells.v` + 综合网表 + 去掉 6 处 `dut.mem` 层次探针的 TB 副本 `build/tb_gate.v` | 五个阶段全部通过、`ALL SELF-CHECK TESTS PASSED`（日志 `build/gate_sim.log`）。被去掉的物理存储探针在原 TB 中均由对应读数据逐拍检查覆盖 |
| 准入判定等价性（附加） | `build/conflict_check.v`（iverilog） | 33 个定向向量 + 300 000 个随机向量（含全 32 位随机序号与 0/512 边界偏置）下，紧凑弧判定与原 256×4 暴力逐点判定结果完全一致 |

综合 `stat` 的资源概要（通用门级映射，未指定 FPGA 厂商库）：约 22 965 个
`$_` 单元，其中约 8 265 个 `$_DFFE_PP_`——主要是 512×16 `mem` 在没有
块 RAM 映射库时被综合成的 8192 个带使能触发器，加上上下文/指针/读 FSM 寄存器；
其余为比较器、加减法器和 MUX。该 RTL 的同步写、同步读写法在 Vivado/Quartus
等厂商工具中可按块 RAM 模式推断（**本机没有这些工具，未做厂商综合验证**）。

---

## 8. 明确未验证/受限项

- 本会话执行环境是 Linux；两个 `.bat` 是按 Windows 版 Icarus/Yosys 的标准
  用法编写的交付脚本，**未在真实 Windows 上执行**（本机无 Windows 环境）。
- 本机 PATH 中没有 `verilator`、`gtkwave`、`make`、`cmake`，因此未做
  Verilator lint、GTKWave 波形目检和 make 流程；也未临时安装或下载任何工具。
- 未调用 Docker 或 WSL 命令（虽然运行内核是 WSL2，验证全部直接使用本机
  Linux 工具链）。
- 未在 Xilinx/Intel 厂商综合工具中验证 BRAM 推断与时序；Yosys 结果只证明
  RTL 可被开源综合器接受、`check` 无问题且无锁存器。
- `wr_seq` 为 32 位单调计数器，回绕需 2³² 次成功写入，在任何实际测试/应用
  时长内不可达；模 512 寻址与别名判定本身只依赖低 9 位。
- 设计支持 4 个并发窗口（`WIN_CTX=4`，`ack_win_id` 为 2 位）；参数
  `MEM_SAMPLES/ADDR_W/MAX_WIN/WIN_CTX/SEQ_W` 可改，但需同时满足
  `MAX_WIN ≤ MEM_SAMPLES/2` 与 `ADDR_W = log2(MEM_SAMPLES)`。

---

## 9. 关键验证证据文件（`build/`，生成物）

- `build/sim.log`：RTL 自检仿真完整输出；
- `build/synth.log`：Yosys 完整日志（含 `check` 与 `stat`）；
- `build/window_capture_synth.v`：综合网表；
- `build/gate_sim.log`：综合网表门级仿真结果；
- `build/conflict_check.v` / `conflict_check.vvp`：别名判定等价性检查；
- `build/tb_gate.v` / `gate.vvp`：门级仿真用 TB 副本与编译产物。

重新运行第 6/7 节命令即可再生全部正式产物。
