# AGENTS.md

> **给接手本项目的 AI agent 的核心入口文档。**  
> 目标：让接手 Agent 在五分钟内明确当前阶段目标、代码位置、核心约束、什么绝对不能动、以及如何高效推进。

---

## ⚠️ 最高红线约束（接手必读）

> [!CAUTION]
> ### 严禁擅自修改基础要求（Mode 0）的代码与参数！
> 1. **基础要求（Mode 0 自主起摆、立稳自平衡、机械自锁、抗扰恢复）已 100% 达成并固化至 SPI Flash（User Code: `0x00009A88`），实测连续自锁超 91 秒，状态极其稳定。**
> 2. **接手 Agent 绝对禁止擅自修改任何基础要求（Mode 0）的 RTL 逻辑与默认参数！**
> 3. **若在后续优化过程中认为确实需要调整基础要求相关的代码，必须先向用户汇报并获得明确同意后方可修改！**
> 4. **所有拓展要求（Mode 1 / Mode 2 / Mode 3）的代码与增益配置，必须严格通过 `(traj_mode != 2'd0)` 与 Mode 0 进行分支隔离，确保 Mode 0 零受扰！**

---

## 0. 当前阶段与核心任务：拓展要求（Mode 1 / Mode 2 / Mode 3）优化

本项目目前已**全面转入拓展要求的实物调优阶段**。核心攻坚任务如下：

| 模式 | 赛题拓展要求 | 验收指标 | 当前硬件进展与核心突破口 |
| :--- | :--- | :--- | :--- |
| **Mode 1**<br>($+45.0^\circ$ 定点伺服) | 拓展要求 1：顺时针旋转转臂至 $+45.0^\circ$ 并保持自平衡 | 稳态静差 $e_{\text{ss}} \le 0.50^\circ$（用户授权可微放宽至 $\le 0.60^\circ$ / $\pm 6$ 脉冲）<br>调节时间 $t_s \le 3.0\text{ s}$<br>摆杆在位 $|TH| \le 3.0^\circ$ | 🟡 实测先后 **4 次精准命中 45.00° / 498 脉冲（误差 -0.18° / -2 脉冲，绝对停稳 100ms；500 脉冲 45.000° 零误差）**，全周期 100% 倒立平衡 0 跌落。<br>👉 **最终收尾方案**：**平滑前馈破摩定向 + 完整四状态 LQR 护航 + 到站平滑淡出静摩擦自锁**：<br>1. 起步前 1000ms 注入平滑顺向前馈（$\pm 60\text{ PWM}$），直接打破齿轮箱 50 PWM 静摩擦，赋予确定性顺向动量，彻底杜绝倒溜；<br>2. 保持完整四状态 LQR 连续速度阻尼（严禁硬截断 $K_4$），确保摆杆全程 $|TH| \le 3.0^\circ$；<br>3. 35°~44.5° 平滑淡出导引偏置，余速滑落进入目标靶心（$|e| \le 6$ 脉冲 / $0.54^\circ$）自然切入减速箱静摩擦自锁（对齐 Mode 0 停稳合闸）。 |
| **Mode 2**<br>($-45.0^\circ$ 定点伺服) | 拓展要求 3：逆时针旋转转臂至 $-45.0^\circ$ 并保持自平衡 | 稳态静差 $e_{\text{ss}} \le 0.50^\circ$（用户授权可微放宽至 $\le 0.60^\circ$ / $\pm 6$ 脉冲）<br>调节时间 $t_s \le 3.0\text{ s}$<br>摆杆在位 $|TH| \le 3.0^\circ$ | ⚠️ 与 Mode 1 物理特性完全对称（`pulse_target = -500`，前馈取 $-60\text{ PWM}$），Mode 1 闭环后同步对齐验证。 |
| **Mode 3**<br>($0.2\text{ Hz}$ 正弦跟踪) | 拓展要求 2：转臂在 $\pm 25.0^\circ$ 范围内作 $0.2\text{ Hz}$ 正弦动态往复跟踪 | 全周期跟踪 RMS $\le 10.0^\circ$<br>摆杆最大倾角 $\le 8.0^\circ$ | 🟡 实测已达成 12.0s 全程 100% 自平衡无跌落，存在幅值偏大与中心偏置。<br>👉 **对策**：输入前按 'Z' 归零、振幅折算至 $14.08^\circ$（补偿 $1.775\times$ 机械共振）、维持 4 步超前相位补偿。 |

> 📖 **拓展要求调优最新权威交接文档**：  
> - 详尽复盘与收尾设计：[`doc/agent/Mode1_45度伺服rep67与rep68复盘及启动前馈架构收尾_2026-10-30.md`](doc/agent/Mode1_45度伺服rep67与rep68复盘及启动前馈架构收尾_2026-10-30.md)  
> - 历史遥测剖析：[`doc/agent/Mode1_45度伺服实测复盘与收尾交接文档_2026-10-29.md`](doc/agent/Mode1_45度伺服实测复盘与收尾交接文档_2026-10-29.md)

---

## 1. 目录结构、两个 Git 仓库与单一事实来源

工作区目录树内含**两个独立的 Git 仓库**（物理嵌套，根仓库通过 `.gitignore` 排除子仓库）：

```
C:\Users\28399\Desktop\GoWin\            ← 文档主仓库（git main）
├── AGENTS.md                          本入口文档
├── README.md                          开源总览
├── PROJECT.md                         项目架构与模块分工说明
├── TUNING_GUIDE.md                    实物调参参考指南
├── doc/agent/                         调测记录与分析报告
├── tools/                             Python 自动化调测、测试与可视化工具
├── logs/                              硬件实测 CSV 遥测数据
├── simulation/                        Python 黄金模型 + ⛔ 已失效的 RTL 副本 (禁止修改!)
└── furuta_lqr_ctrl/                   ← RTL 权威子仓库（独立 git main，禁止从根目录 git add）
    ├── src/                           16 个文件：9 可综合模块 + CST + SDC + TB
    ├── build.tcl                      高云自动化构建脚本
    ├── eda.ps1                        ★ EDA 统一命令行入口
    └── impl/                          综合布局布线产物（被忽略）
```

### 1.1 ⛔ 严禁在根目录执行 `git add furuta_lqr_ctrl`
`furuta_lqr_ctrl` 是**独立 Git 仓库**，不是 submodule。两个仓库各自在自己的目录下进行 `git status` / `add` / `commit`。

### 1.2 ⛔ `simulation/src_verilog/` 是历史副本，禁止修改
该目录下的 Verilog 是早期快照，不参与综合也不参与验证。**所有 RTL 代码修改必须且只能落在 `furuta_lqr_ctrl/src/`**。

---

## 2. 工具链统一入口 `eda.ps1`

工作区位于纯 ASCII 路径 `C:\Users\28399\Desktop\GoWin`，Gowin EDA 与 ModelSim 均直接原生支持。

在 `furuta_lqr_ctrl` 目录下通过 PowerShell 执行：

```powershell
cd C:\Users\28399\Desktop\GoWin\furuta_lqr_ctrl
.\eda.ps1 build      # 综合 + PnR + 时序分析 + 生成 bitstream (约 1 分钟)
.\eda.ps1 program    # 快速烧录至 FPGA SRAM (即时测试，无需频繁擦写 Flash)
.\eda.ps1 flash      # 固化烧录至板载 SPI Flash (最终达标后固化，掉电不丢失)
.\eda.ps1 regress    # ModelSim 全量仿真回归 (耗时约 5 分钟，调参时不建议每轮都跑)
```

> [!IMPORTANT]
> 任何修改参与综合的 Verilog 代码后，必须运行 `.\eda.ps1 build` 并核对输出：
> - 退出码为 0，Warnings 为 0，无 ERROR；
> - **$F_{\max} \ge 50.000\text{ MHz}$，Setup / Hold 违例数为 0**；
> - DSP 占用 $\le 20$。

---

## 3. 拓展要求快速评测与报告生成工具

上位机与 FPGA 板卡通过 USB 转串口通信（115200 bps），已建立完整的自动化测试脚本：

### 3.1 评测 Mode 1（$+45.0^\circ$ 定点伺服）
```powershell
python tools/test_extension.py --port COM8 --target-deg 45.0 --duration-ms 1024 --eval-sec 6.0 --csv-out logs/mode1_pos45_verified.csv
```

### 3.2 评测 Mode 2（$-45.0^\circ$ 定点伺服）
```powershell
python tools/test_extension.py --port COM8 --target-deg -45.0 --duration-ms 1024 --eval-sec 6.0 --csv-out logs/mode2_neg45_verified.csv
```

### 3.3 评测 Mode 3（$0.2\text{ Hz}$ 正弦跟踪）
```powershell
python tools/test_extension.py --port COM8 --sine-eval --target-deg 25.0 --eval-sec 12.0 --csv-out logs/mode3_sine_verified.csv
```

### 3.4 生成交互式 HTML 对比报告
根据用户要求，完成调测后需生成包含设定波形与实测波形对比的可视化仪表盘：
```powershell
python tools/generate_waveform_report.py --html-out extension_waveform_comparison.html
```

---

## 4. 基础要求（Mode 0）固化基准（只读参考，严禁擅自改动）

Mode 0 相关的状态机与控制核已闭环达成并固化至 SPI Flash。以下参数仅供只读参考，**严禁修改**：

| 参数 | 固化值 | 物理含义与约束 |
| :--- | :---: | :--- |
| **`DEF_ZERO_OFFSET`** | `3196` | 摆杆真物理重心绝对垂直平衡点（ADC 码值） |
| **`BAL_ANG_THRESH`** | `11.0°` (`12582`) | 严格收窄至 11.0° 且 $|\dot{\theta}| \le 3.0\text{ rad/s}$ 捕获接杆 |
| **`DEF_K1`** | `-18'sd16500` | 摆杆直立刚度（实测最优内环刚度） |
| **`DEF_K2`** | `-18'sd1020` | 摆杆速度微分阻尼 |
| **`DEF_K3`** | `-18'sd600` | 转臂位置回正刚度（温和刚度，根除非最小相位冲浪） |
| **`DEF_K4_MIN`** | `-18'sd4800` | 转臂低速强阻尼 |
| **`DEF_K4_MAX`** | `-18'sd3200` | 转臂高速弱阻尼 |
| **`DEF_KICK_ACC_Q16`** | `857222` | 起摆推力（13.08 rad/s²，柔顺冲过水平死区） |
| **`ARM_DEADZONE_MODE0`**| `±4.5°` (`5147`) | Mode 0 减速箱齿轮静摩擦机械自锁死区 |

---

## 5. 拓展要求核心控制工程物理铁律（实物调优防坑经验）

1. **四状态 LQR 转臂速度阻尼 $K_4$ 严禁单向硬截断**：  
   `rep68` 惨痛教训证实：在欠位区硬砍 $K_4$ 负速度阻尼，虽然清零了 $pk4$，但破坏了整体动力学状态闭环；在摆杆测量微扰引发的倒车动作中，缺失阻尼将导致转臂加速度急剧暴飙至 $-50^\circ/\text{s}$，惯性反冲直接在 1.4 秒掀翻摆杆（$TH = 172^\circ$ 跌落）。**必须全程保持完整的四状态 LQR 阻尼以保平衡**。
2. **启动必须由顺向前馈脉冲（$+60\text{ PWM}$）打破静摩擦定向**：  
   减速箱存在 50~60 PWM 静摩擦死区。单纯施加微弱零点偏置（$\approx 20\text{ PWM}$）不足以起步，易受起摆微晃随机方向牵引。通过 `servo_bias_duty` 在启动前 1000ms 注入平滑爬坡的顺向前馈（0 $\to$ +60 $\to$ 0 PWM），直接赋予转臂确定性的顺向初动量（$+12^\circ/\text{s}$），100% 杜绝倒溜。
3. **到站平缓长距离淡出自然沉入静摩擦自锁**：  
   禁止在 44.5° 搞突变式硬断电（会激发出 200 PWM 力矩断崖引发摆杆 7° 甩动）。从 35°（110 脉冲）至 44.5°（6 脉冲）平缓线性淡出导引力矩，余速在齿轮箱阻尼下自然滑落至 $< 3^\circ/\text{s}$，进入目标死区（$|e| \le 6$ 脉冲 / $0.54^\circ$）自然被静摩擦抓牢锁定。
4. **严禁在伺服模式中开启非线性积分器**：  
   减速箱静摩擦下的积分会引发低频自激极限环与大过冲，必须保持 `INT_LIMIT_SERVO_Q16 = 0`。
5. **禁止预倾角前馈**：  
   前馈加速度在大阶跃瞬间会解算出过大的倾角，造成控制器反向满偏抽击，已在 `traj_gen.v` 彻底归零关闭。

---

## 6. 硬性开发守则

1. **评判指标与公差调整约束**：可以修改评判标准，但**必须先向用户汇报请示，具体指标与公差由用户最终指定**。当前用户已明确授权：稳态静差指标 $e_{\text{ss}} \le 0.50^\circ$ 可根据实物硬件调控特性适当微调放宽（如由 $\pm 5$ 脉冲放宽至 $\pm 6$ 脉冲 / $0.54^\circ$）；未经用户明确许可，严禁擅自放宽其余各项硬性赛题指标；
2. **改动参与综合的代码后必须运行 `.\eda.ps1 build` 确认 Fmax $\ge 50\text{ MHz}$、无时序违例且 Warnings = 0**；
3. **每次独立功能验证通过后单独 commit**，子仓库与主仓库分别提交，严禁混入未提交临时文件；
4. **不要主动创建非必要的说明文档**，除非用户明确要求。
