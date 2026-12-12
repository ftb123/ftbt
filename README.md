# 基于高云 FPGA 的旋转倒立摆实时姿态控制系统 (Gowin Furuta Pendulum Control System)

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![FPGA](https://img.shields.io/badge/FPGA-Gowin%20GW2A--55C-orange.svg)](http://www.gowinsemi.com.cn/)
[![Language](https://img.shields.io/badge/HDL%20%26%20Tools-Verilog%20%7C%20SystemVerilog%20%7C%20Python-green.svg)]()

> **2026 年全国大学生嵌入式芯片与系统设计竞赛 · FPGA 创新设计赛道 · 选题一：基于 FPGA 的实时姿态控制系统**  
> 适配硬件：**J280 旋转倒立摆套件**（水平旋转臂 + 垂直摆杆） + **高云 GW2A-LV55PG484C8/I7（GW2A-55C）** 核心板。

---

## 📖 项目简介

本项目是面向旋转倒立摆（Furuta Pendulum）的全闭环 FPGA 实时数字姿态控制系统，全部核心控制算法以可综合 Verilog RTL 在 50 MHz 主频、1 kHz（1 ms）控制节拍下硬件执行。仓库仅保留核心源码与工具链，包含三个组成部分：

1. **FPGA RTL 工程 (`furuta_lqr_ctrl/`)**：10 个可综合 Verilog 模块、物理/时序约束（`.cst` / `.sdc`）、Gowin 命令行构建/烧录脚本（`eda.ps1` / `build.tcl`）、ModelSim 闭环硬件在环（HIL）仿真与 SystemVerilog 数字测试平台。
2. **Python 动力学仿真 (`simulation/`)**：非线性欧拉-拉格朗日动力学 RK4 积分模型、LQR/LQI 求解器、定点化量化参考工具及 6 项自动化仿真测试。
3. **上位机工作台与串口工具 (`tools/` & `run_gui.bat`)**：基于 Python 标准库 + `pyserial` 的零 Web 框架依赖本地 HTTP/SSE 串口服务与 HTML5 实时波形调参工作台，以及 Mode 0/1/2/3 串口测试与遥测分析脚本。

---

## 🏛️ 系统架构

### 1. 硬件控制链路

```text
                     ┌────────────────── 50 MHz 系统主频 (1 ms 控制节拍) ─────────────────┐
                     │                                                                    │
摆杆角度 (θ) ──────►│ angle_sensor_reader                                                │
  · 3PA1030 10位 ADC │   · 25 MHz 采样时钟 + 360° 越界解卷绕                               │
  · WDD35D4 电位器   │   · ±35 rad/s 盲区跳变限幅 + 4 拍流水线 + 一阶 IIR 滤波 ──┐         │
                     │                                                          │         │
转臂角度 (α) ──────►│ encoder_quad_reader                                      ├─► j280_hw_top ──► motor_pwm_driver ──► TB6612FNG
  · 正交增量编码器   │   · 4 倍频鉴相 + 8 拍数字消抖 + 1 ms 定时测速             │   (顶层仲裁)        (20 kHz 双路 PWM / 能耗制动)
                     │                                                          │   · ctrl_fsm
SW1~SW5 按键 ──────►│ 20 ms 硬件消抖 + 急停优先锁存 ────────────────────────────┤   · swing_up_ctrl
                     │                                                          │   · furuta_lqr_ctrl
UART RX (115200) ──►│ uart_cmd_rx (单字符指令 + 二进制在线调参/轨迹控制帧) ──────┤   · traj_gen   ──► uart_telemetry ───► UART TX (115200)
                     │                                                                               (20 Hz ASCII 遥测 / 状态回显)
                     └────────────────────────────────────────────────────────────────────┘
```

### 2. 可综合 RTL 模块说明 (`furuta_lqr_ctrl/src/`)

| 模块名 | 源文件 | 核心职责 |
| :--- | :--- | :--- |
| **`j280_hw_top`** | `j280_hw_top.v` | 系统顶层。20 路物理 I/O 仲裁、1 ms 控制节拍、按键消抖与急停优先锁存、Mode 0~3 分支隔离控制、变增益 $K_4$、摩擦死区补偿、四阶捕获软接入与 LED 指示。 |
| **`angle_sensor_reader`** | `angle_sensor_reader.v` | 3PA1030 并行 ADC 接口（仿真兼容 12 位输入）；全周最短位移解卷绕、盲区限幅、4 拍流水线与一阶 IIR 滤波。 |
| **`encoder_quad_reader`** | `encoder_quad_reader.v` | 4 倍频正交解码、8 拍消抖、1 ms M 法测速与多圈防绞线软限位。 |
| **`ctrl_fsm`** | `ctrl_fsm.v` | 4 态主状态机：`HANGING(0)` $\to$ `SWINGUP(1)` $\to$ `BALANCE(2)` $\to$ `PROTECT(3)`。 |
| **`swing_up_ctrl`** | `swing_up_ctrl.v` | Lyapunov 能量泵自适应起摆控制器，内置 64 点余弦 LUT 与分段 $\tanh$ 折线。 |
| **`furuta_lqr_ctrl`** | `furuta_lqr_ctrl.v` | 5 阶 LQI 全状态反馈定点数流水线计算核（无除法器）。 |
| **`traj_gen`** | `traj_gen.v` | 升余弦 S 曲线定点轨迹与 0.2 Hz 正弦轨迹发生器（128 点 Q14 LUT + 动力学前馈）。 |
| **`motor_pwm_driver`** | `motor_pwm_driver.v` | 20 kHz 超音频双路（Motor A/B）PWM 驱动与 TB6612FNG 动态能耗制动控制。 |
| **`uart_cmd_rx`** | `uart_cmd_rx.v` | 115200 bps 8-N-1 串口指令与二进制帧解码器，负责在线调参、零位设定与轨迹控制。 |
| **`uart_telemetry`** | `uart_telemetry.v` | 115200 bps 8-N-1 硬件遥测发送器，20 Hz 输出运行状态、传感角度、脉冲、PWM 及分项控制量。 |

---

## ⚙️ 控制模式与默认参数

### 1. 四种运行模式（`SW4` / 串口 `M` 循环切换）

| 模式 | `traj_mode` | 功能说明 | `SW2` / 串口 `Z` 行为 |
| :---: | :---: | :--- | :--- |
| **Mode 0** | `0` | **0° 倒立自平衡保持**：LQR 自平衡、平滑软死区、停稳重锚定与变增益 $K_4$ 阻尼。 | 转臂编码器坐标清零 |
| **Mode 1** | `1` | **定点伺服**：默认物理 $+120^\circ$（347 counts @ 1040 CPR），支持串口 `CMD=0x06` 微调 $\pm 50$ counts。 | 转臂编码器坐标清零 |
| **Mode 2** | `2` | **自定义角度定点保持**：默认 $0^\circ$，支持运行中通过串口或按键平滑更新物理目标角。 | **目标角度 $+5^\circ$**（不清零） |
| **Mode 3** | `3` | **0.2 Hz 正弦动态跟踪**：默认物理振幅 $25^\circ$，支持串口调整振幅、实时拖动目标角（`0x07`）与角度补偿（`0x08`）。 | **正弦振幅 $+5^\circ$**（不清零） |

> **编码器物理刻度说明**：J280 实物编码器为 13 线霍尔 × 20 减速比 × 4 倍频 = **1040 CPR**（约 $0.3462^\circ/\text{pulse}$）；RTL 内部沿用历史 4000 CPR 标称控制单位，在顶层与上位机工具链中进行物理角度换算（比例 $50/13$）。

### 2. 固化默认控制参数 (`uart_cmd_rx.v`)

| 参数 | 默认定点值 | 说明 |
| :--- | :---: | :--- |
| `DEF_K1` | `-16500` | 摆杆角度刚度（$-16.113\text{ V/rad}$） |
| `DEF_K2` | `-1020` | 摆杆角速度阻尼（$-0.996\text{ V/(rad/s)}$） |
| `DEF_K3` | `-600` | 转臂位置刚度（$-0.586\text{ V/rad}$） |
| `DEF_K4_MIN` | `-4800` | 转臂低速微动阻尼（$-4.688\text{ V/(rad/s)}$） |
| `DEF_K4_MAX` | `-3200` | 转臂高速制动阻尼（$-3.125\text{ V/(rad/s)}$） |
| `DEF_KICK_ACC_Q16` | `857222` | 起摆踢摆加速度（$13.08\text{ rad/s}^2$，Q12.16） |
| `DEF_ZERO_OFFSET` | `3196` | 默认垂直倒立零位 ADC 基准码（12 位对齐） |

---

## 🚀 快速上手

### 1. 环境依赖

- **FPGA 综合与烧录**：Gowin EDA（默认脚本路径适配 V1.9.12.03，可通过环境变量 `GOWIN_BIN`、`GOWIN_PROG_BIN` 覆盖）
- **RTL 仿真**：ModelSim SE-64（可通过环境变量 `MODELSIM_BIN` 覆盖）
- **Python 3.8+**：
  - 上位机与串口工具：`pip install -r requirements.txt`（仅需 `pyserial==3.5`）
  - 算法动力学仿真：`pip install numpy matplotlib`

### 2. 启动实时波形与在线调参工作台

Windows 下直接双击根目录 `run_gui.bat`，或在终端执行：

```powershell
python tools/gui_tuner.py
```

工作台会在本地启动轻量级 HTTP + SSE 服务，并自动拉起 `tools/gui_tuner.html`（支持串口连接、实时波形监测、模式切换、在线 LQR 调参及 Mode 2/3 目标控制）。

### 3. FPGA 构建、烧录与固化 (`furuta_lqr_ctrl/eda.ps1`)

```powershell
cd furuta_lqr_ctrl

.\eda.ps1 doctor    # 检查路径 ASCII 兼容性、Gowin EDA 与 ModelSim 工具链
.\eda.ps1 build     # 执行综合、布局布线、时序分析并生成 impl/pnr/furuta_lqr_ctrl.fs
.\eda.ps1 program   # 快速下载位流至 FPGA 易失性 SRAM（适合在线调试）
.\eda.ps1 flash     # 固化烧录至板载外部 SPI Flash（掉电不丢失）
```

> 若仓库位于含中文字符路径下，`eda.ps1` 会自动通过 NTFS Junction（默认 `C:\fpga_build`，可用 `FPGA_ASCII_LINK` 覆盖）规避 Gowin EDA 与 ModelSim 的非 ASCII 路径兼容问题。

### 4. 仿真与回归测试

**Python 动力学仿真：**

```powershell
cd simulation
python test_suite.py       # 6 项自动化动力学与定点等效性验证（仅需 numpy）
python run_simulation.py   # 交互式双连杆动画仿真（需 numpy + matplotlib，按 d 施加扰动）
```

**ModelSim RTL 与 HIL 回归：**

```powershell
cd furuta_lqr_ctrl
.\eda.ps1 regress
```

回归脚本依次执行 5 个步骤并采用严格退出码校验（`0` 全通、`1` 判据失败、`2` 进程异常）：编译 RTL/TB $\to$ `swing_up_ctrl_tb` $\to$ `j280_hw_top_tb` $\to$ `furuta_lqr_ctrl_tb` $\to$ `furuta_hil_tb`（闭环 RK4 动力学 HIL 平台）。此外 `furuta_lqr_ctrl/src/` 下还包含针对 Mode 2、Mode 3 与 UART 状态快照的独立 SystemVerilog 数字测试平台（`mode2_*_tb.sv`、`mode3_*_tb.sv`、`uart_state_crc_tb.sv`）。

---

## 📡 串口通信协议速查 (`115200 8-N-1`)

### 1. 单字符控制指令

| 字符 | 功能 |
| :---: | :--- |
| `S` / `s` | 电机启停切换（`1` 为显式启动） |
| `E` / `X` / `Q` / `0` | 显式急停（立即断开电机使能并进入能耗制动） |
| `Z` / `z` | 等效 `SW2`（Mode 0/1 归零；Mode 2 目标 $+5^\circ$；Mode 3 振幅 $+5^\circ$） |
| `C` / `c` | 等效 `SW3`（摆杆垂直绝对零位标定） |
| `M` / `m` | 等效 `SW4`（循环切换 Mode 0 $\to$ 1 $\to$ 2 $\to$ 3） |
| `R` / `r` | 恢复固化默认控制参数 |
| `P` / `p` / `?` | 查询并回显当前参数（`[PARAMS]`） |

### 2. 二进制控制帧（同步头 `0xAA 0x55` + 累加校验和）

| 命令字 | 帧长 | 载荷说明 |
| :---: | :---: | :--- |
| `0x01` | 28 B | 原子调参帧：`K1, K2, K3, K4_min, K4_max, KICK`（6 × `int32` 大端） |
| `0x02` | 6 B | 垂直零位设定：`zero_offset_12`（`uint16` 大端） |
| `0x04` | 12 B | 轨迹控制帧：`target_alpha_q16 (int32)`、`duration_ms (uint16)`、`mode_sel (uint8)`、`flags (uint8)` |
| `0x05` | 6 B | Mode 1/2 开环标定偏置：`enable (uint8)`、`bias (int8)` |
| `0x06` | 6 B | Mode 1 靶心微调：`trim_pulses (int16)`，范围 `[-50, +50]` |
| `0x07` / `0x08` | 8 B | Mode 3 物理实时目标角 / 角度补偿（`int32` Q16 rad） |

---

## 🔌 硬件引脚分配与板载交互

### 1. 引脚映射表 (`furuta_lqr_ctrl/src/furuta_lqr_ctrl.cst`)

| 信号名 | FPGA 引脚 | 电平标准 | 功能说明 |
| :--- | :---: | :---: | :--- |
| `clk_50m` | **M19** | LVCMOS33 | 50 MHz 板载有源晶振 (GCLK_2) |
| `rst_n` | **AB3** | LVCMOS33 | `SW5` 全局硬件复位（低有效） |
| `key_sw[0..3]` | **T18, R18, U20, T20** | LVCMOS15 | `SW1` 启停/急停、`SW2` 归零/步进、`SW3` 零位标定、`SW4` 切模式 |
| `led[0..3]` | **U18, U19, U17, T17** | LVCMOS15 | `LED0` 平衡、`LED1` 标定、`LED2` 运行/保护、`LED3` 模式指示 |
| `motor_pwm / in1 / in2` | **Y18, Y17, Y19** | LVCMOS33 | TB6612FNG Motor A (PWMA / AN1 / AN2) |
| `motor_pwm_b / in1_b / in2_b` | **V14, V15, AA17** | LVCMOS33 | TB6612FNG Motor B 并发双路 (PWMB / BN1 / BN2) |
| `enc_a / enc_b` | **Y20, AA20** | LVCMOS33 | 正交编码器 A/B 相输入 |
| `adc_clk / adc_oe_n` | **G18, H20** | LVCMOS33 | 3PA1030 25 MHz 采样时钟与输出使能（低有效） |
| `adc_data_in[9:0]` | **E19, G17, G19, H19, H18, D19, J19, J20, M21, L21** | LVCMOS33 | 3PA1030 10 位并行数据总线 (D9~D0) |
| `uart_tx / uart_rx` | **K20, L20** | LVCMOS33 | 115200 bps 调试遥测与指令串口 |

### 2. 板载按键与 LED 指示

- **基本操作流程**：上电后默认载入固化零位（`3196`）；如需重新标定，可在摆杆自然下垂或垂直扶直状态点按 **`SW3`**；在 Mode 0/1 下将转臂置于基准位点按 **`SW2`** 清零；通过 **`SW4`** 预选目标模式，点按 **`SW1`** 启动起摆；运行中任意时刻点按 **`SW1`** 立即急停，保护自锁态再次点按 **`SW1`** 解除。
- **LED 状态含义**：
  - `LED0`：平衡态常亮，起摆态快闪，待机熄灭。
  - `LED1`：零位已标定常亮，未标定慢闪。
  - `LED2`：保护自锁态疾闪，正常出力常亮，停机熄灭。
  - `LED3`：Mode 0 常灭，Mode 1 慢闪（1.5 Hz），Mode 2 快闪（6 Hz），Mode 3 疾闪（12 Hz）。

---

## 📂 仓库目录结构

```text
.
├── README.md                     ← 项目总览与使用说明
├── LICENSE                       ← MIT 开源许可证
├── .gitignore
├── requirements.txt              ← Python 串口上位机依赖 (pyserial)
├── run_gui.bat                   ← Windows 一键启动 HTML5 实时调参工作台
├── furuta_lqr_ctrl/              ← 高云 FPGA RTL 主工程
│   ├── src/                      10 个可综合 Verilog 模块 + .cst/.sdc 约束 + Verilog/SV Testbench + HIL 模型
│   ├── sim_modelsim/             ModelSim 编译与 5 步回归脚本 (compile.do / run_all.bat)
│   ├── eda.ps1                   EDA 统一命令行入口 (doctor / build / regress / program / flash)
│   ├── build.tcl                 Gowin gw_sh 自动化综合布局布线脚本
│   └── furuta_lqr_ctrl.gprj      Gowin IDE 工程文件
├── simulation/                   ← Python 浮点动力学与算法验证
│   ├── config.py                 J280 物理参数配置
│   ├── dynamics.py               非线性欧拉-拉格朗日动力学与 RK4 积分器
│   ├── controller.py             LQR/LQI 求解器、Lyapunov 起摆与轨迹参考实现
│   ├── fpga_fixed_point_guide.py Q12.16 定点化量化分析与参考生成工具
│   ├── run_simulation.py         交互式闭环物理仿真与动画可视化
│   └── test_suite.py             6 项核心控制算法自动化测试套件
└── tools/                        ← 上位机工作台与串口测试/分析工具
    ├── gui_tuner.py              本地 HTTP + SSE 串口服务与桌面窗口启动器
    ├── gui_tuner.html            HTML5 实时波形与在线调参前端
    ├── board_state_protocol.py   [STATE] v1/v2 原子板卡快照协议解码器
    ├── hil_serial_tuner.py       串口闭环评测与在线调参脚本
    ├── test_extension.py         拓展要求 CLI 自动化测试工具
    ├── mode1_trim.py             Mode 1 靶心脉冲微调工具
    ├── mode2_serial_bench.py     Mode 2 串口基准测试脚本
    ├── mode3_bench.py            Mode 3 正弦跟踪基准测试脚本
    ├── telemetry_analyzer.py     串口遥测诊断分析工具
    ├── tune_workflow.py          自动化实物调参流水线 (配 tune_metrics.py / tuning_plan.example.json)
    └── ...                       协议单测、诊断分析与波形报告生成脚本
```

---

## 📄 开源许可证

本项目基于 [MIT License](LICENSE) 开源发布。
