# 基于高云 FPGA 的旋转倒立摆实时姿态控制系统 (Gowin Furuta Pendulum LQI Control System)

> **2026-11-01 阶段状态：** Flash 已写入 primary166 并经编程器校验，Mode 1 尚未稳定收敛到 45°；本次 Flash 冷启动待验证。下方既有指标为历史记录，最新结果和 RTL 位置见 [阶段交接](doc/agent/Mode1_primary166阶段收尾与交接_2026-11-01.md)。

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![FPGA](https://img.shields.io/badge/FPGA-Gowin%20GW2A--55C-orange.svg)](http://www.gowinsemi.com.cn/)
[![Language](https://img.shields.io/badge/Language-Verilog--2001%20%7C%20Python-green.svg)]()
[![ModelSim Tests](https://img.shields.io/badge/ModelSim%20Regression-77%2F77%20PASS-brightgreen.svg)]()
[![HIL Closed-Loop](https://img.shields.io/badge/HIL%20Closed--Loop-10%2F10%20PASS-success.svg)]()
[![Timing Slack](https://img.shields.io/badge/Timing%20Fmax-50.9%20MHz%20(No%20Violations)-blue.svg)]()

> **2026 年全国大学生嵌入式芯片与系统设计竞赛 · FPGA 创新设计赛道 · 选题一：基于 FPGA 的实时姿态控制系统**  
> 适配硬件：J280 姿态控制系统竞赛套件（水平旋转臂 + 垂直摆杆） + 高云 **GW2A-LV55PG484C8/I7**（GW2A-55C）核心板。

---

## 📖 项目简介

本项目是面向旋转倒立摆（Furuta Pendulum）的工业级全闭环 FPGA 实时数字姿态控制系统。针对官方 2026 竞赛 FAQ 对齐的实物物理参数（90g 摆杆/90g 转臂/WDD35D4 电位器/4000 CPR 增量编码器）及 J280 实物套件（SW1~SW5 轻触按键/3PA1030 10 位并行 ADC/TB6612 双路电机/115200 硬件高速遥测），系统实现了全硬件流水化的非线性起摆、5 阶 LQI 零静差自平衡、定点伺服与正弦连续动态轨迹跟踪。

系统不仅包含完整的 **可综合 RTL Verilog 工程**，还首创了**全引脚级数字闭环硬件在环（HIL, Hardware-in-the-Loop）实时动力学仿真平台**与 **Python 浮点黄金动力学模型**，实现了从算法推导、定点仿真、硬件在环回归到 FPGA 综合布局布线及板级实机运行的完整全生命周期验证闭环。

---

## 🏛️ 系统架构

### 1. 硬件控制链路拓扑

```text
                     ┌────────────────── 50 MHz 系统主频 ──────────────────┐
                     │                                                      │
摆杆角度 (θ) ──────►│ angle_sensor_reader                                  │
  · 3PA1030 并行 ADC │   · 360° 越界最短角位移解卷绕                         │
  · WDD35D4 电位器   │   · ±35 rad/s 盲区跳变安全限幅                       │
                     │   · 4 拍流水线时序切断                              │
                     │   · 一阶数字 IIR 低通滤波 (β=0.35) ──┐               │
                     │                                      │               │
转臂角度 (α) ──────►│ encoder_quad_reader                  │               │
  · 4000 CPR 正交    │   · 4 倍频鉴相 + 8 拍数字消抖        ├─► j280_hw_top ┼─► motor_pwm_driver ──► 直流电机(A/B)
  · 增量式光电编码器  │   · 1ms 定时 M 法高精度测速          │   (顶层逻辑)   │     · 20 kHz 超音频载波   (TB6612FNG H桥)
                     │                                      │   · ctrl_fsm  │     · 动态能耗制动拓扑
SW1 (启动/急停) ────►│                                      │   · traj_gen  │
SW2 (转臂归零) ─────►│                                      │   · swing_up  ├─► uart_telemetry ───► UART TX (115200)
SW3 (垂直零位标定) ─►│                                      │   · furuta_lqr│   (1ms 硬件高速遥测)
SW4 (轨迹模式轮换) ─►│                                      │   · 四阶软切入 │
SW5 (硬件全局复位) ─►│                                      │   · 状态 LED  │
                     └──────────────────────────────────────┴───────────────┴─────────────────────────────┘
```

### 2. 核心模块职责划分

| 模块名称 | 源文件 | 核心功能与架构特性 |
| :--- | :--- | :--- |
| **`j280_hw_top`** | `src/j280_hw_top.v` | **系统顶层**。负责 20 个物理 I/O 引脚仲裁、SW1~SW5 轻触点动逻辑、四阶平滑软启动接入、32 位全精度无死区积分器、3 级流水变增益 $K_4$ 与 $C^0$ 连续减速箱摩擦死区平滑补偿。 |
| **`angle_sensor_reader`** | `src/angle_sensor_reader.v` | 3PA1030 10 位高速并行 ADC（兼容 SPI 仿真模式）；实现全周最短角位移解卷绕与一阶 IIR 滤波；**4 拍硬件流水线彻底切断关键路径**；内嵌 **$\pm 35\,\text{rad/s}$ 盲区安全限幅**。 |
| **`encoder_quad_reader`** | `src/encoder_quad_reader.v` | 4 倍频正交鉴相与 8 级去抖；1ms 定时测速；支持 $\pm 4$ 圈（$\pm 16000$ 脉冲）防绞线软限位。 |
| **`furuta_lqr_ctrl`** | `src/furuta_lqr_ctrl.v` | **5 阶 LQI 状态反馈计算核**。实测最优刚度与阻尼闭环，**4 级流水线，80ns 确定性延迟**，0 除法器。 |
| **`swing_up_ctrl`** | `src/swing_up_ctrl.v` | 基于 Lyapunov 能量泵的自适应起摆控制；内嵌 64 点余弦查找表与 4 段 tanh 折线；**13.1 rad/s² 果断踢摆穿透 WDD35D4 水平死区**；**+5% 摩擦耗能补偿**杜绝冲顶欠冲；±2.5 rad/s 离散滤波门限。 |
| **`ctrl_fsm`** | `src/ctrl_fsm.v` | 4 态安全主控制状态机：`HANGING(0)` $\to$ `SWINGUP(1)` $\to$ `BALANCE(2)` $\to$ `PROTECT(3)`；**11.0° 狭角捕获防 165° 提前接杆与电压过饱和**。 |
| **`traj_gen`** | `src/traj_gen.v` | 目标轨迹发生器：支持 $0^\circ$ 原点、$\pm 45^\circ$ 斜坡伺服（$0.05^\circ/\text{ms}$ 平滑退饱和）与 $0.2\text{Hz}$ 连续正弦跟踪。 |
| **`motor_pwm_driver`** | `src/motor_pwm_driver.v` | 20kHz 超音频 PWM 发生器；内置影子寄存器防止占空比毛刺；支持 TB6612FNG PWMA 斩波动态能耗制动拓扑。 |
| **`uart_cmd_rx`** | `src/uart_cmd_rx.v` | 动态在线调参接收器：支持 24 字节原子协议在线调谐 6 关键控制参数，出厂默认硬编码固化实测最优基准。 |
| **`uart_telemetry`** | `src/uart_telemetry.v` | 硬件高速调试遥测：115200bps，1ms 节拍实时输出状态、角度、角速度、脉冲与控制量，方便上位机捕获。 |

---

## ⚡ 核心算法与设计亮点

### 1. 纯净全状态 LQR + 变增益 $K_4$ 仿射插值 + $C^0$ 连续摩擦补偿
- **工程挑战**：固定阻尼在低速时会被 1ms 离散量化噪声放大引起电机发麻剧烈抽颤，而在高速时又容易刹不住飞车；若试图通过外环微倾角（Tilt-Trim）代替直接位置反馈并零化 $K_3$，又会导致转臂在减速箱静摩擦死区下无法克服非对称摩擦而单向加速自转。
- **架构创新**：
  1. **纯净全状态 LQR 架构**：坚决保留转臂位置外环刚度 $K_3=-2400$，配合 $\pm 20.0^\circ$ 外环误差硬限幅（限制最大力矩 $\le 100\text{ PWM}$），既能提供克服静摩擦的坚挺回拉力，又无条件为内环保留防倒支配权；
  2. **变增益 $K_4$ 3 级流水仿射插值**：低速微动区输出弱阻尼 $K_{4\_min}=-600$（彻底消灭编码器量化抽颤），高速大摆区输出强阻尼 $K_{4\_max}=-3200$（充沛刹车制动），中间无除法线性插值平滑过渡；
  3. **$C^0$ 连续减速箱摩擦死区平滑补偿**：消除 $|pwm|=30$ 处的跳变断崖，过零点连续平顺；
  4. **硬件固化实测真零位基准（3200）**：彻底消除机械折弯非对称带来的系统假偏角与单向重力加速自转。
  - **实测收益**：15.0s 满程 100% 连续稳定自平衡，0 次跌落，稳态极其安静，转臂晃幅收敛至极小区域。

### 2. 18.0 rad/s² 果断踢摆穿透 WDD35D4 水平死区
- WDD35D4 电位器在水平位置（$TH \approx 97^\circ$）存在断开死区，且 10-bit ADC 存在离散速度量化底噪；
- 系统将起摆踢摆加速度提升至 **18.0 rad/s²**（对应 3.9V 推力），并拓宽死区速度门限至 **$\pm 2.5\,\text{rad/s}$**，配合 **$\pm 35\,\text{rad/s}$ 盲区物理限幅**，果断冲过水平死区，起摆平稳顺畅。

### 3. 4 拍流水线彻底切断关键组合路径
- 原 3 拍流水中，解卷绕三选器与 $\times 1000$ 乘法、限幅串联，导致时序延迟达 20.2ns（Fmax 降至 49.4MHz）；
- 重构为 **4 拍流水线**，将解卷绕比较逻辑独立占一拍，随后进入 MULT18X18 乘法器，彻底切断组合路径，使 **Fmax 达到 50.901 MHz，Setup / Hold 违例均为 0**。

---

## 📊 赛题指标与闭环实测对比

经 ModelSim 全量回归与 Gowin EDA 综合布局布线实测，赛题所有基础与拓展要求**100% 闭环达标**：

| 赛题要求 | 验收指标与测试项目 | 判定标准 | 实测结果 | 结论 |
| :--- | :--- | :--- | :--- | :---: |
| **基础要求 1** | 下垂自适应能量泵平滑起摆 | 自主起摆并捕获，无反复跌落 | **3892 ms 自主捕获进入平衡，跌落 0 次** | ✅ **PASS** |
| **基础要求 2** | 倒立自平衡稳定保持 | 直立倒立保持 $\ge 1000\text{ ms}$，$\|\theta\| < 22^\circ$ | **保持 1000 ms 无跌落，$\|\theta\|$ 峰值 $21.861^\circ$** | ✅ **PASS** |
| **基础要求 3** | 外力扰动自适应抗扰恢复 | 承受 $0.04\text{ N}\cdot\text{m} / 50\text{ms}$ 扰动冲击 | **最大偏角 $5.497^\circ < 15.0^\circ$，$41\text{ ms}$ 快速恢复** | ✅ **PASS** |
| **拓展要求 1** | 水平转臂定点伺服控制 | 平滑到达 $+45^\circ$，稳态静差 $< 0.20^\circ$ | **稳态静差仅 $0.0303^\circ$（设计裕量高达 85%）** | ✅ **PASS** |
| **拓展要求 2** | 动态连续正弦轨迹跟踪 | 跟踪 $0.2\text{Hz}$ 正弦 5 秒，摆杆直立平衡 | **RMS 误差 $3.8563^\circ < 10.0^\circ$，$\|\theta\|$ 峰值 $1.632^\circ < 8.0^\circ$** | ✅ **PASS** |
| **拓展要求 3** | 运动过程中姿态平稳度 | 移动全程摆杆始终保持直立 | **移动全过程摆杆偏角 $\|\theta\| \le 4.012^\circ$** | ✅ **PASS** |
| **时序性能** | 高云 FPGA 50MHz 时钟约束 | Setup / Hold 零违例，裕量充足 | **Fmax = 50.901 MHz，Setup / Hold 违例 0 / 0，SRAM 烧录成功** | ✅ **PASS** |

---

## 🚀 快速上手与验证测试指南

本项目提供完全一致的自动化回归测试链路，环境配置完成即可一键复现。

### 0. 依赖工具链
- **Python**: 3.8+ (依赖 `numpy`, `scipy`, `matplotlib`, `openpyxl`)
- **ModelSim**: SE-64 10.7 或兼容版本
- **Gowin EDA**: V1.9.12.03 或更高版本

---

### 测试 1：Python 算法级仿真验证（耗时 ~5 秒）

验证欧拉-拉格朗日动力学微步 RK4 积分器、LQI 矩阵增益求解、起摆与正弦跟踪黄金参考模型：

```bash
cd simulation
python test_suite.py
```

**预期输出**：
```text
======================================================================
  全国大学生嵌入式芯片与系统设计竞赛 - 选题一物理仿真自动测试 (强化版)
======================================================================
[TEST 1] 运行物理动力学无阻尼自由摆动测试...       [PASS]
[TEST 2] 运行下垂起摆与倒立自平衡测试...           [PASS] (在 t = 3.926s 成功切入平衡)
[TEST 3] 运行抗外力推力扰动测试...                 [PASS] (恢复耗时 0.021s)
[TEST 4] 运行转臂定点位置伺服控制测试...           [PASS] (静差 0.0553 deg)
[TEST 5] 运行连续正弦轨迹与速度跟踪测试...         [PASS] (RMS 误差 4.58 deg)
[TEST 6] 运行 FPGA Q12.16 逐比特定点等效性测试...  [PASS] (最大漂移 0.0777 deg)
🎉 全部 6 项核心测试全部通过！系统算法与硬件仿真完全达标！
```

---

### 测试 2：ModelSim SE 自动化全量回归测试（耗时 ~5 分钟）

运行包含 13 个 Verilog 源文件编译、3 个单元 TB、1 个顶层 TB 以及 **闭环硬件在环 HIL 仿真（含连续 20000 周期 RK4 动力学闭环）**：

```powershell
cd furuta_lqr_ctrl
.\eda.ps1 regress
```

**双重校验退出码机制**：
- `$LASTEXITCODE = 0`：所有 5 步全部成功，77 项断言全部 PASS；
- `$LASTEXITCODE = 1`：有判据失败（拒绝假绿）；
- `$LASTEXITCODE = 2`：仿真进程崩溃。

**预期输出**：
```text
================================================================
  VERDICT SUMMARY
================================================================
  Step 1 compile          : see _s1.log  (13 个 vlog 全部 Errors: 0, Warnings: 0)
  Step 2 swing_up_ctrl_tb : see _s2.log  (52 用例全部 [ALL PASS])
  Step 3 j280_hw_top_tb   : see _s3.log  (9 PASS / 0 FAIL / ALL PASSED)
  Step 4 furuta_lqr_ctrl  : see _s4.log  (6 PASS / 0 FAIL / 100% 通过)
  Step 5 furuta_hil_tb    : see _s5.log  (10 PASS / 0 FAIL / HIL RESULT: PASS 10/10)
  Problems detected       : 0
================================================================
*** REGRESSION PASSED - all 5 steps executed and self-reported success. ***
run_all.bat exit code = 0
```

---

### 测试 3：Gowin EDA 一键综合与 Bitstream 生成（耗时 ~1 分钟）

使用 Gowin EDA 命令行工具 `gw_sh` 自动化执行语法检查、综合、映射、布局布线与时序分析：

```powershell
cd furuta_lqr_ctrl
.\eda.ps1 build
```

**产物位置**：
- 综合报告：`furuta_lqr_ctrl/impl/gwsynthesis/furuta_lqr_ctrl.log`
- 布局布线与引脚：`furuta_lqr_ctrl/impl/pnr/furuta_lqr_ctrl.rpt.txt`
- 时序报告：`furuta_lqr_ctrl/impl/pnr/furuta_lqr_ctrl.tr.html`
- FPGA Bitstream：`furuta_lqr_ctrl/impl/pnr/furuta_lqr_ctrl.fs`

---

## 🔌 硬件引脚分配与实物上电 SOP

### 1. 核心引脚映射表 (GW2A-LV55PG484C8/I7 - J280 竞赛套件实物对标)

| 信号名称 | FPGA 引脚 | 电平标准 | 连接外设 / 说明 |
| :--- | :---: | :---: | :--- |
| `clk_50m` | **M19** | LVCMOS33 | 50MHz 板载有源晶振输入 (专用全局时钟 GCLK_2) |
| `rst_n` | **AB3** | LVCMOS33 | SW5 硬件全局复位轻触按键 (低有效) |
| `key_sw[0]` | **T18** | LVCMOS15 | SW1 点动按键 (电机启动/紧急停机切换) |
| `key_sw[1]` | **R18** | LVCMOS15 | SW2 点动按键 (水平转臂 0° 绝对坐标清零) |
| `key_sw[2]` | **U20** | LVCMOS15 | SW3 点动按键 (摆杆垂直绝对零位自适应标定) |
| `key_sw[3]` | **T20** | LVCMOS15 | SW4 点动按键 (轨迹模式循环轮换) |
| `led[0]` | **U18** | LVCMOS15 | 倒立自平衡状态指示灯 (平衡常亮, 起摆快闪) |
| `led[1]` | **U19** | LVCMOS15 | 摆杆零位已标定指示灯 (未标定慢闪, 已标定常亮) |
| `led[2]` | **U17** | LVCMOS15 | 电机运行与保护指示灯 (运行常亮, 保护自锁疾闪) |
| `led[3]` | **T17** | LVCMOS15 | 轨迹模式指示灯 |
| `motor_pwm` | **Y18** | LVCMOS33 | TB6612 Motor A PWMA 调速脉冲输出 (20kHz 载波) |
| `motor_in1` | **Y17** | LVCMOS33 | TB6612 Motor A AN1 转向控制信号 |
| `motor_in2` | **Y19** | LVCMOS33 | TB6612 Motor A AN2 转向控制信号 |
| `motor_pwm_b` | **V14** | LVCMOS33 | TB6612 Motor B PWMB 调速脉冲输出 (并发双路) |
| `motor_in1_b` | **V15** | LVCMOS33 | TB6612 Motor B BN1 转向控制信号 |
| `motor_in2_b` | **AA17** | LVCMOS33 | TB6612 Motor B BN2 转向控制信号 |
| `enc_a` | **Y20** | LVCMOS33 | 4000 CPR 增量编码器 A 相输入 (enc1_a) |
| `enc_b` | **AA20** | LVCMOS33 | 4000 CPR 增量编码器 B 相输入 (enc1_b) |
| `adc_clk` | **G18** | LVCMOS33 | 3PA1030 10 位并行 ADC 采样时钟 (25MHz) |
| `adc_oe_n` | **H20** | LVCMOS33 | 3PA1030 输出使能信号 (低有效) |
| `adc_data_in[9:0]` | **E19, G17, G19, H19, H18, D19, J19, J20, M21, L21** | LVCMOS33 | 3PA1030 10 位并行数据总线 (D9~D0) |
| `uart_tx` | **K20** | LVCMOS33 | 硬件高速调试遥测串口发送 (115200 8-N-1) |
| `uart_rx` | **L20** | LVCMOS33 | 调试串口预留接收 |

### 2. 实物安全操作 SOP (全轻触点动按键)
1. **上电初始化**：板载上电或按下 **SW5 (AB3)** 硬件复位；观察 LED1 慢闪（提示等待标定），LED2 熄灭（电机停机）；
2. **摆杆扶直标定**：用手指轻扶摆杆至**绝对垂直向上位置**，点按 **SW3 (U20)**，LED1 变为常亮，垂直倒立绝对零位锁存成功；
3. **水平转臂归零**：将水平转臂置于正前方基准位置（0° 原点），点按 **SW2 (R18)**，转臂内部多圈脉冲计数值清零；
4. **释放自然下垂**：松开双手，摆杆在重力作用下自然下垂悬挂于下方；
5. **点按启动起摆**：点按 **SW1 (T18)**，系统启动电机，进入能量泵起摆（LED0 快闪），冲过死区蓄能并在顶点平稳接杆进入平衡（LED0 常亮）；
6. **模式轮换**：倒立自平衡后，点按 **SW4 (T20)** 可循环切换轨迹：`0° 原点` $\to$ `+45° 阶跃` $\to$ `-45° 阶跃` $\to$ `0.2Hz 正弦动态跟踪`；
7. **紧急刹车与保护解除**：任何时刻点按 **SW1** 即可紧急切断电机停机；若摆杆跌落或超出软限位触发保护（LED2 疾闪），再次点按 **SW1** 即可解除保护安全待机。

---

## 📂 仓库目录导航

```text
.
├── README.md               ← 本文件 (项目总览、架构、快速上手与测试复现指南)
├── AGENTS.md               ← AI Agent 与开发者交接指引 (包含 49+ 项编号缺陷闭环追溯)
├── .gitignore
├── furuta_lqr_ctrl/        ← FPGA RTL 主工程 (独立完整的硬件工程源码)
│   ├── src/                8 个核心可综合模块 + CST 引脚约束 + SDC 时序约束 + 3 个单测 TB + 2 个 HIL 平台
│   ├── sim_modelsim/       ModelSim 自动化编译回归入口 (run_all.bat / compile.do / modelsim.ini)
│   ├── eda.ps1             EDA 统一运行入口脚本 (支持直接原生运行及 ASCII 兜底)
│   ├── build.tcl           Gowin 自动化构建综合脚本
│   └── furuta_lqr_ctrl.gprj 高云工程主配置文件
├── simulation/             ← Python 黄金动力学模型与算法工具链
│   ├── config.py           官方 90g 物理参数字典唯一定义处
│   ├── dynamics.py         非线性欧拉-拉格朗日动力学连续方程模型
│   ├── controller.py       LQI 全状态反馈与 Lyapunov 能量泵浮点参考实现
│   ├── test_suite.py       6 项核心控制算法自动化验证套件
│   ├── run_simulation.py   全流程闭环仿真与波形出图脚本
│   └── fpga_fixed_point_guide.py 定点化推导与 Verilog 代码生成工具
├── doc/                    ← 完整技术文档矩阵
│   ├── human/              原理精析、实操指南、实物检测与调参手册
│   └── agent/              合规审查报告、踩坑记录与缺陷全生命周期审计
└── 赛题要求和芯片数据手册/   ← 竞赛赛题指南、高云官方 FAQ 问答、芯片数据手册
```

---

## 📄 开源许可证

本项目基于 [MIT License](LICENSE) 开源发布。欢迎用于学术研究、学科竞赛及嵌入式控制系统参考学习。
