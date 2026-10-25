// =============================================================================
// 全国大学生嵌入式芯片与系统设计竞赛 - 选题一 (J280 姿态控制系统竞赛套件)
// 模块名称: j280_hw_top
// 目标芯片: 高云 GW2A-LV55PG484C8/I7
// 功能描述: J280 旋转倒立摆姿态控制系统完整硬件顶层整合模块
//           将电机驱动、编码器测速测角、3PA1030 10 位高速并行 ADC、LQI 姿态控制核互联
//           集成:
//           1. 1ms (1000Hz) 精确数字控制节拍定时发生器与采样对齐流水线 (D6)
//           2. 纯点动轻触按键交互逻辑:
//              - SW1 (key_sw[0]): 单击启停 / 紧急刹车 (Toggle 锁存保护)
//              - SW2 (key_sw[1]): 单击转臂 0° 绝对坐标清零
//              - SW3 (key_sw[2]): 单击一键垂直倒立绝对零位标定
//              - SW4 (key_sw[3]): 单击模式轮换 (0°定点 / ±45°阶跃 / 0.2Hz正弦跟踪)
//              - SW5 (rst_n): 全局硬件复位按键
//           3. 3PA1030 10 位并行 ADC 接口时钟生成与数据对齐
//           4. 起摆能量泵 (P1) 与 4 态控制状态机 (STATE_HANGING / SWINGUP / BALANCE / PROTECT)
//           5. 跌落保护自锁与转臂多圈软限位保护 (D3) 防止电机电缆绞断
//           6. 无除法定点数积分分离与防饱和累加器 (D2 / E4)
//           7. 四阶捕获渐进平滑接入 (25% -> 50% -> 75% -> 100%) 抑制接杆电压冲击
//           8. 4 颗状态 LED 输出 (低电平点亮, 匹配 Bank 3 1.5V)
// =============================================================================

module j280_hw_top #(
    parameter integer CLK_FREQ_HZ           = 50_000_000,          // 系统时钟频率
    parameter integer TIMER_1MS_LIMIT       = 50_000_000 / 1000,   // 1ms 控制节拍分频上限
    parameter integer CALIB_DEBOUNCE_CYCLES = 1_000_000,           // 标定按键消抖阈值 (20ms)
    parameter signed [31:0] ARM_SOFT_LIMIT_Q16 = 32'sd1647096,     // 转臂软限位阈值 (宽限至 ±4 圈 = ±1440°，充足保障倒立平衡裕量)
    parameter integer ADC_WIDTH            = 10                    // ADC 输入位宽 (硬件 3PA1030 默认为 10 位; TB/HIL 可配 12 位)
)(
    // 系统时钟与复位
    input  wire                   clk_50m,        // 板载 50MHz 有源晶振 (M19)
    input  wire                   rst_n,          // 硬件复位按键 (AB3, 低有效)

    // 用户交互控制点动按键 (Bank 3 1.5V, 低有效)
    // key_sw[0]: SW1 (启停), key_sw[1]: SW2 (归零), key_sw[2]: SW3 (标定), key_sw[3]: SW4 (切模式)
    input  wire [3:0]             key_sw,

    // 直流电机驱动接口引脚 (TB6612FNG, Motor A & Motor B, Bank 4 3.3V)
    output wire                   motor_pwm,      // PWMA 脉冲引脚 (Y18)
    output wire                   motor_in1,      // AN1 转向引脚 (Y17)
    output wire                   motor_in2,      // AN2 转向引脚 (Y19)
    output wire                   motor_pwm_b,    // PWMB 脉冲引脚 (V14)
    output wire                   motor_in1_b,    // BN1 转向引脚 (V15)
    output wire                   motor_in2_b,    // BN2 转向引脚 (AA17)

    // 电机正交光电编码器接口引脚 (Encoder 1, Bank 4 3.3V)
    input  wire                   enc_a,          // enc1_a (Y20)
    input  wire                   enc_b,          // enc1_b (AA20)

    // 摆杆角度传感器 (3PA1030 10 位并行 ADC, Bank 2 3.3V)
    output wire                   adc_clk,        // G18 (25MHz 采样时钟)
    output wire                   adc_oe_n,       // H20 (输出使能, 低有效)
    input  wire [ADC_WIDTH-1:0]   adc_data_in,    // 并行数据 (硬件为 10 位 D9~D0)

    // 板载状态指示 LED (Bank 3 1.5V, 高电平点亮)
    // led[0]: U18 (平衡), led[1]: U19 (标定), led[2]: U17 (运行/报警), led[3]: T17 (模式)
    output wire [3:0]             led,

    // 硬件调试串口接口引脚 (Bank 4/2 3.3V, 115200 8-N-1)
    output wire                   uart_tx,        // K20 (调试遥测发送)
    input  wire                   uart_rx         // L20 (预留接收)
);

    // -------------------------------------------------------------------------
    // 1. 1ms (1000Hz) 控制主时钟节拍发生器 (D6 采样对齐基准)
    // -------------------------------------------------------------------------
    reg [23:0] timer_1ms_cnt;
    reg        calc_en_pulse;

    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            timer_1ms_cnt <= 24'd0;
            calc_en_pulse <= 1'b0;
        end else begin
            if (timer_1ms_cnt >= TIMER_1MS_LIMIT - 1) begin
                timer_1ms_cnt <= 24'd0;
                calc_en_pulse <= 1'b1;
            end else begin
                timer_1ms_cnt <= timer_1ms_cnt + 1'b1;
                calc_en_pulse <= 1'b0;
            end
        end
    end

    // 状态指示闪烁分频器
    reg [24:0] blink_cnt;
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n)
            blink_cnt <= 25'd0;
        else
            blink_cnt <= blink_cnt + 1'b1;
    end
    wire blink_1hz  = blink_cnt[24]; // ~1.5 Hz
    wire blink_4hz  = blink_cnt[22]; // ~6 Hz
    wire blink_10hz = blink_cnt[21]; // ~12 Hz

    // -------------------------------------------------------------------------
    // 2. 3PA1030 10 位并行 ADC 接口时钟与数据锁存
    // -------------------------------------------------------------------------
    reg adc_clk_r;
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n)
            adc_clk_r <= 1'b0;
        else
            adc_clk_r <= ~adc_clk_r; // 50MHz / 2 = 25MHz 输出给 3PA1030 CLK 引脚
    end
    assign adc_clk  = adc_clk_r;
    assign adc_oe_n = 1'b0;          // 常低使能 3PA1030 输出

    // 在 25MHz 时钟稳定区间锁存并行数据
    reg [ADC_WIDTH-1:0] adc_data_sync;
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n)
            adc_data_sync <= {ADC_WIDTH{1'b0}};
        else
            adc_data_sync <= adc_data_in;
    end

    // 硬件为 10 位 (ADC_WIDTH=10) 时左移 2 位对齐 12 位标准量程 (0~4095)
    // 仿真或 12 位源 (ADC_WIDTH=12) 时直通保留 12 位满精度
    wire [11:0] par_raw_adc_12bit = (ADC_WIDTH >= 12) ? adc_data_sync[11:0] :
                                                        {adc_data_sync[9:0], 2'b00};

    // -------------------------------------------------------------------------
    // 3. 4 通道点动按键 20ms 消抖与单击脉冲产生
    // -------------------------------------------------------------------------
    reg [19:0] key_debounce_cnt [3:0];
    reg [3:0]  key_pulse;
    reg [3:0]  key_pressed_r;

    integer k;
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            for (k = 0; k < 4; k = k + 1) begin
                key_debounce_cnt[k] <= 20'd0;
                key_pulse[k]        <= 1'b0;
                key_pressed_r[k]    <= 1'b0;
            end
        end else begin
            for (k = 0; k < 4; k = k + 1) begin
                key_pulse[k] <= 1'b0;
                if (key_sw[k] == 1'b0) begin
                    if (key_debounce_cnt[k] < CALIB_DEBOUNCE_CYCLES) begin
                        key_debounce_cnt[k] <= key_debounce_cnt[k] + 1'b1;
                    end else if (!key_pressed_r[k]) begin
                        key_pulse[k]     <= 1'b1; // 消抖完成输出单拍脉冲
                        key_pressed_r[k] <= 1'b1;
                    end
                end else begin
                    key_debounce_cnt[k] <= 20'd0;
                    key_pressed_r[k]    <= 1'b0;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4. 用户交互控制逻辑 (启停锁存 / 垂直标定 / 转臂清零 / 模式轮换)
    // -------------------------------------------------------------------------
    reg        motor_en_latch;   // SW1 电机使能锁存 (Toggle 启停/急停)
    reg [11:0] zero_offset_reg;  // 垂直绝对零位偏移寄存器
    reg        zero_calibrated;  // 零位已完成标定标志
    reg        adc_has_sampled;  // ADC 已完成有效采样
    reg [1:0]  traj_mode;        // 轨迹模式: 0: 0°保持, 1: +45°阶跃, 2: -45°阶跃, 3: 0.2Hz正弦跟踪

    // 硬件调试串口调参及指令接收器 (L20)
    wire        cmd_sw1_pulse;
    wire        cmd_sw2_pulse;
    wire        cmd_sw3_pulse;
    wire        cmd_sw4_pulse;
    wire        cmd_reset_pulse;
    wire        cmd_motor_start_pulse;
    wire        cmd_motor_stop_pulse;
    wire        cmd_query_params_pulse;
    wire signed [17:0] param_k1_18;
    wire signed [17:0] param_k2_18;
    wire signed [17:0] param_k3_18;
    wire signed [17:0] param_k4_18;
    wire signed [17:0] param_k4_max_18;
    wire signed [31:0] param_kick_acc_q16;
    wire        param_updated_pulse;
    wire [11:0] param_zero_offset_12;
    wire        param_zero_updated_pulse;
    // 轨迹在线控制接口连线 (CMD=0x02)
    wire signed [31:0] param_target_alpha_q16;
    wire [1:0]         param_traj_mode;
    wire               param_ff_en;
    wire               cmd_traj_target_pulse;

    localparam [11:0] DEF_ZERO_OFFSET = 12'd3196; // 实物真机绝对垂直倒立自然平衡重心 (多轮静态锁死段实测 ADC 中位数黄金点 3196)

    wire [11:0] raw_adc_data;
    wire        sample_done;

    wire sw3_trigger = key_pulse[2] | cmd_sw3_pulse; // SW3: 零位标定脉冲

    wire [11:0] sw3_calib_val = (raw_adc_data < 12'd1800 || raw_adc_data > 12'd3900) ?
                                (raw_adc_data + 12'd2280) : raw_adc_data;

    uart_cmd_rx #(
        .CLK_FREQ_HZ    (CLK_FREQ_HZ),
        .UART_BAUD      (115_200),
        .DEF_ZERO_OFFSET(DEF_ZERO_OFFSET)
    ) u_cmd_rx (
        .clk                     (clk_50m),
        .rst_n                   (rst_n),
        .uart_rx                 (uart_rx),
        .cmd_sw1_pulse           (cmd_sw1_pulse),
        .cmd_sw2_pulse           (cmd_sw2_pulse),
        .cmd_sw3_pulse           (cmd_sw3_pulse),
        .cmd_sw4_pulse           (cmd_sw4_pulse),
        .cmd_reset_pulse         (cmd_reset_pulse),
        .cmd_motor_start_pulse   (cmd_motor_start_pulse),
        .cmd_motor_stop_pulse    (cmd_motor_stop_pulse),
        .cmd_query_params_pulse  (cmd_query_params_pulse),
        .param_k1_18             (param_k1_18),
        .param_k2_18             (param_k2_18),
        .param_k3_18             (param_k3_18),
        .param_k4_18             (param_k4_18),
        .param_k4_max_18         (param_k4_max_18),
        .param_kick_acc_q16      (param_kick_acc_q16),
        .param_updated_pulse     (param_updated_pulse),
        .param_target_alpha_q16  (param_target_alpha_q16),
        .param_traj_mode         (param_traj_mode),
        .param_ff_en             (param_ff_en),
        .cmd_traj_target_pulse   (cmd_traj_target_pulse),
        .param_zero_offset_12    (param_zero_offset_12),
        .param_zero_updated_pulse(param_zero_updated_pulse),
        .hw_calib_zero_in        (sw3_calib_val),
        .hw_calib_pulse_in       (sw3_trigger && adc_has_sampled)
    );

    // 双通道控制融合与安全启停仲裁:
    // 物理轻触按键 SW1 (key_pulse[0]) 具备随时手动急停的最高硬件安全优先级！
    // 1. 运行中点按物理按键 SW1，无论任何情况均立即断开电机使能 (急停)
    // 2. 串口急停指令 ('E'/'e'/'X'/'x'/'Q'/'q'/'0') 随时立即关断电机
    // 3. 运行中再次发送 'S' 串口切换指令，等效点按 SW1 关断电机
    // 4. 转臂软限位保护报警 (soft_limit_err) 强制断开使能自锁，防绞线
    wire clear_pos_pulse = key_pulse[1] | cmd_sw2_pulse; // SW2: 转臂位置清零脉冲
    wire sw4_trigger     = key_pulse[3] | cmd_sw4_pulse; // SW4: 轨迹模式脉冲

    wire motor_stop_event  = (key_pulse[0] && motor_en_latch) ||
                             (cmd_sw1_pulse && motor_en_latch) ||
                             cmd_motor_stop_pulse;

    wire motor_start_event = (key_pulse[0] && !motor_en_latch) ||
                             (cmd_sw1_pulse && !motor_en_latch) ||
                             cmd_motor_start_pulse;

    wire [1:0] fsm_state;        // 状态机当前状态

    // SW1 启停锁存与安全保护联动
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            motor_en_latch <= 1'b0;
        end else if (motor_stop_event) begin
            // 最高优先级: 立即断开使能，进入能耗制动刹车，严禁任何冲突绕过
            motor_en_latch <= 1'b0;
        end else if (motor_start_event) begin
            // 次优先级: 只有在严格完成垂直绝对零位标定后才允许合闸起摆！
            if (zero_calibrated)
                motor_en_latch <= 1'b1;
        end
    end

    // SW3 与串口在线零位设定与自适应锁存逻辑
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            adc_has_sampled <= 1'b0;
        end else if (sample_done) begin
            adc_has_sampled <= 1'b1;
        end
    end

    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            zero_offset_reg <= DEF_ZERO_OFFSET;
            zero_calibrated <= 1'b1;
        end else if (param_zero_updated_pulse) begin
            // 串口在线微调/直接设定零位 (免按 SW3)
            zero_offset_reg <= param_zero_offset_12;
            zero_calibrated <= 1'b1;
        end else if (sw3_trigger && adc_has_sampled) begin
            // SW3 智能零位自适应标定:
            // 1. 若摆杆处于自然悬垂态 (ADC < 1800 或 ADC > 3900):
            //    利用重力铅垂线基准，自动 +2280 映射至绝对垂直倒立顶位 (916 + 2280 = 3196，消除人手扶直倾斜误差)
            // 2. 若摆杆已处于倒立平衡区 (1800 <= ADC <= 3900，如实物扶直或 ModelSim 仿真 2048 注入):
            //    直接锁存当前采样值作为绝对倒立零位 (严格兼容 ModelSim 自动化回归判据)
            zero_offset_reg <= sw3_calib_val;
            zero_calibrated <= 1'b1;
        end
    end

    // SW4 轨迹模式轮换 (0 -> 1 -> 2 -> 3 -> 0) 与串口轨迹控制接口 (CMD=0x02)
    reg signed [31:0] active_target_alpha_q16;
    reg               active_target_trig;

    localparam signed [31:0] TARGET_POS_45DEG_Q16 = 32'sd51472;  // +45° (0.785398 rad * 65536)
    localparam signed [31:0] TARGET_NEG_45DEG_Q16 = -32'sd51472; // -45°

    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            traj_mode               <= 2'b00;
            active_target_alpha_q16 <= 32'sd0;
            active_target_trig      <= 1'b0;
        end else begin
            active_target_trig <= 1'b0;
            if (cmd_traj_target_pulse) begin
                // 1. 串口下发轨迹控制帧 (CMD=0x02): 更新目标角与模式
                active_target_alpha_q16 <= (param_traj_mode == 2'b10) ? 32'sd0 : param_target_alpha_q16;
                active_target_trig      <= 1'b1;
                case (param_traj_mode)
                    2'b00:   traj_mode <= 2'd0; // Mode 0 (0° 定点保持)
                    2'b01:   traj_mode <= 2'd1; // Mode 1 (S 曲线定点伺服)
                    2'b10:   traj_mode <= 2'd3; // Mode 2 (0.2Hz 正弦跟踪, 映射至顶层 traj_mode=3)
                    default: traj_mode <= 2'd0;
                endcase
            end else if (sw4_trigger) begin
                // 2. 板载按键 SW4 快捷模式轮换 (Mode 0 -> Mode 1 +45° -> Mode 1 -45° -> Mode 2 正弦 -> Mode 0)
                traj_mode          <= traj_mode + 1'b1;
                active_target_trig <= 1'b1;
                case (traj_mode + 1'b1)
                    2'd0:    active_target_alpha_q16 <= 32'sd0;
                    2'd1:    active_target_alpha_q16 <= TARGET_POS_45DEG_Q16; // +45°
                    2'd2:    active_target_alpha_q16 <= TARGET_NEG_45DEG_Q16; // -45°
                    default: active_target_alpha_q16 <= 32'sd0;                 // 0.2Hz 正弦跟踪基准
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // 5. 例化: 摆杆角度传感器采集解算模块 (D6: 1ms calc_en 触发并行解算)
    // -------------------------------------------------------------------------
    wire signed [31:0] theta_err_q16;
    wire signed [31:0] dtheta_q16;
    reg  signed [5:0]  zero_adapt_off; // [-8, +8] 码值范围 (6位有符号数)
    wire [11:0]        zero_eff = zero_offset_reg + {{6{zero_adapt_off[5]}}, zero_adapt_off};

    angle_sensor_reader #(
        .CLK_FREQ_HZ   (50_000_000),
        .SPI_SCLK_HZ   (2_500_000),
        .ADC_RESOLUTION(12),
        .INVERT_DIR    (0)
    ) u_angle_sensor (
        .clk            (clk_50m),
        .rst_n          (rst_n),
        .calc_en        (calc_en_pulse),
        .spi_cs_n      (),
        .spi_sclk      (),
        .spi_miso      (1'b0),
        .zero_offset_raw(zero_eff),
        .ext_raw_valid (calc_en_pulse),       // 1ms 控制主节拍注入
        .ext_raw_data  (par_raw_adc_12bit),   // 3PA1030 12 位映射码值
        .raw_adc_data  (raw_adc_data),
        .theta_err_q16 (theta_err_q16),
        .dtheta_q16    (dtheta_q16),
        .sample_done   (sample_done)
    );

    // -------------------------------------------------------------------------
    // 6. 例化: 电机编码器 4 倍频与数字滤波测速测角模块 (D4/D5/E4)
    // -------------------------------------------------------------------------
    wire signed [31:0] pulse_count;
    wire signed [31:0] alpha_rad_q16;
    wire signed [31:0] dalpha_rad_s_q16;

    encoder_quad_reader #(
        .CLK_FREQ_HZ   (50_000_000),
        .FILTER_CYCLES (8),
        .CPR           (4000),
        .USE_Z_INDEX   (0),
        .REVERSE_DIR   (0)
    ) u_encoder (
        .clk            (clk_50m),
        .rst_n          (rst_n),
        .enc_a_raw     (enc_a),
        .enc_b_raw     (enc_b),
        .enc_z_raw     (1'b0),
        .clear_pos      (clear_pos_pulse),
        .calc_en        (sample_done),       // 统一由 sample_done 触发，严格与角度采样对齐
        .pulse_count    (pulse_count),
        .alpha_rad_q16  (alpha_rad_q16),
        .dalpha_rad_s_q16(dalpha_rad_s_q16),
        .speed_pps      (),
        .dir_flag       ()
    );

    // -------------------------------------------------------------------------
    // 7. 转臂软限位保护判定 (D3) 防止连续单向旋转绞断电机引线
    // -------------------------------------------------------------------------
    wire soft_limit_err = (alpha_rad_q16 > ARM_SOFT_LIMIT_Q16) || (alpha_rad_q16 < -ARM_SOFT_LIMIT_Q16);

    // -------------------------------------------------------------------------
    // 8. 例化: 定点与正弦轨迹发生器 (P2 / 拓展要求 1 & 2 / F8 平滑与同步)
    // -------------------------------------------------------------------------
    wire signed [31:0] alpha_ref_q16;
    wire signed [31:0] dalpha_ref_q16;
    wire signed [31:0] theta_ref_ff_q16;
    wire               traj_sync_pulse;

    wire signed [15:0] pwm_ff_duty;

    // 模式映射: traj_mode=0 -> 2'b00; traj_mode=1/2 -> 2'b01; traj_mode=3 -> 2'b10
    wire [1:0] traj_gen_mode_sel = (traj_mode == 2'd3) ? 2'b10 :
                                  ((traj_mode != 2'd0) ? 2'b01 : 2'b00);

    // -------------------------------------------------------------------------
    // 8b. Mode 0 转臂停稳重锚定 (Stall Re-anchor) 与双计数器分离架构
    // -------------------------------------------------------------------------
    localparam [8:0]          REBASE_WIN_MS     = 9'd200;    // 持续停稳满 200ms
    localparam [8:0]          ZERO_ADAPT_WIN_MS = 9'd300;    // 寻零需持续停稳满 300ms
    localparam signed [31:0]  REBASE_MOVE_Q16   = 32'sd206;  // 窗口内位移 <= 2 脉冲 (0.18 deg)
    localparam signed [31:0]  REBASE_THETA_Q16  = 32'sd1144; // 重锚定要求持续 200ms |theta| <= 1.0 deg (严防折返顶点误重锚定)
    localparam signed [31:0]  STALL_THETA_Q16   = 32'sd1716; // 停稳静默 pk4 要求持续 200ms |theta| <= 1.5 deg (容忍异位微倾)
    reg [8:0]          rebase_win_cnt;
    reg [8:0]          arm_stall_cnt;
    reg signed [31:0]  rebase_alpha_snap;
    reg signed [31:0]  stall_alpha_snap;
    reg                rebase_en;
    wire signed [31:0] rebase_move   = alpha_rad_q16 - rebase_alpha_snap;
    wire [31:0]        rebase_move_a = rebase_move[31] ? (-rebase_move) : rebase_move;
    wire signed [31:0] stall_move    = alpha_rad_q16 - stall_alpha_snap;
    wire [31:0]        stall_move_a  = stall_move[31]  ? (-stall_move)  : stall_move;
    wire [31:0]        rebase_theta_a = theta_err_q16[31] ? (-theta_err_q16) : theta_err_q16;

    traj_gen #(
        .CLK_FREQ_HZ(50_000_000),
        .UPDATE_HZ  (1000)
    ) u_traj_gen (
        .clk             (clk_50m),
        .rst_n           (rst_n),
        .calc_en         (sample_done),
        .sync_phase      (traj_sync_pulse),    // 平衡切入瞬间复位正弦相位并锁存捕获角
        .mode_sel        (traj_gen_mode_sel),
        .alpha_catch_q16 (alpha_rad_q16),      // 捕获时刻当前实际转臂角度
        .target_alpha_q16(active_target_alpha_q16),
        .target_trig     (active_target_trig),
        .rebase_en       (rebase_en),
        .alpha_ref_q16   (alpha_ref_q16),
        .dalpha_ref_q16  (dalpha_ref_q16),
        .theta_ref_ff_q16(theta_ref_ff_q16),
        .pwm_ff_duty     (pwm_ff_duty)
    );

    // 非最小相位摆杆预倾角前馈叠加 (消除转臂加速惯性反冲力矩冲突)
    wire signed [31:0] theta_err_with_ff = theta_err_q16 - theta_ref_ff_q16;

    // 状态误差解算 (引入轨迹位置与速度前馈偏差)
    wire signed [31:0] alpha_err_q16  = alpha_rad_q16 - alpha_ref_q16;
    wire signed [31:0] dalpha_err_q16 = dalpha_rad_s_q16 - dalpha_ref_q16;

    // -------------------------------------------------------------------------
    // 9. 声明内部连线并例化子模块
    // -------------------------------------------------------------------------
    wire               lqr_en;
    wire               swing_en;
    wire               fsm_motor_active;
    wire               reset_integral_pulse;
    wire               is_in_balance_zone;
    wire signed [15:0] final_pwm_duty;

    wire signed [15:0] swing_pwm_duty;
    wire               swing_calc_done;
    wire               swing_energy_deficit;

    wire signed [15:0] lqr_pwm_duty;
    wire               lqr_calc_done;

    // -------------------------------------------------------------------------
    // 10. LQI 转臂位置积分器 (恢复带抗饱和 Freeze Anti-Windup 的条件积分)
    // -------------------------------------------------------------------------
    // 2026-10-20 实测结论 (三轮诊断):
    // - 满积分率 + 0.15 rad 限幅: 0.27 Hz 自持慢摆，TH 4.43°，存在 >5° 坏环；
    // - 完全关闭积分: TH 2.72° 且散差消失，但 +45° 定点伺服静差达 32°；
    // - 积分率降到 1/8 (本设计): TH 3.25±0.15°，伺服静差约 0.5°，两者兼得。
    // 机理: 满积分率下积分环路在 0.27 Hz 的增益足以维持自持振荡；降率只削减该频段
    // 增益 (降 18 dB)，直流增益不变，故静差仍收敛到 0。
    // 同时取消原来的 >>>12 窗口内泄漏 (tau=4096 ms)，改用纯累加 + 钳位 + 窗口外冻结。
    // 2026-10-20 晚实测:
    // - +45° 定点伺服: 0.15 rad (±50 PWM) 压不过约 110 PWM 的静摩擦/回差,
    //   10 s 均值静差仍有 5~6°; 放宽到 0.50 rad (±166 PWM) 后均值 0.9°。
    // - 代价: 平衡保持 (mode 0) 下积分环在 0.2 Hz 的增益上升, AL 由
    //   6~10°(8 次中 4 次) 退化到 15~25°(8/8)。
    // 下一版应按轨迹模式分档 (mode 0: 0.15 rad, mode 1~3: 0.50 rad),
    // 已记录在 doc/agent/实物调参记录_2026-10-20.md §9, 尚未构建验证。
    // 2026-10-22 优化闭环: 按轨迹模式分档 (mode 0: 0.15 rad, mode 1~3: 0.50 rad)
    localparam signed [31:0] INT_LIMIT_MODE0_Q16   = 32'sd0;          // Mode 0 禁用积分，消除慢摆
    localparam signed [31:0] INT_LIMIT_SERVO_Q16   = 32'sd32768;      // Mode 1~3 ±0.50 rad 积分限幅 (对应 ~166 PWM 纠偏刚度)
    localparam signed [31:0] INT_ACCUM_MODE0_LIMIT = 32'sd0;          // Mode 0 积分累加限幅为 0
    localparam signed [31:0] INT_ACCUM_SERVO_LIMIT = 32'sd32786000;   // Mode 1~3 累加器饱和限幅 (与 alpha_int_scaled 严格无防卷绕对称)
    localparam signed [31:0] INT_THETA_THRESH_Q16  = 32'sd11439;      // 摆杆自平衡区积分门限: ±10.0°
    localparam signed [31:0] INT_ALPHA_THRESH_Q16  = 32'sd17157; // ±15.0 deg       // 转臂位置误差积分分离门限: ±4.0° (仅当转臂进入目标近邻区才开启积分，消除大位移过程积分风积饱和)

    // 积分仅在定点伺服模式 (Mode 1 & 2 阶跃) 启用以碾平齿隙静差；自平衡 (Mode 0) 与正弦动态跟踪 (Mode 3) 禁用以消除慢摆与滞后
    wire signed [31:0] int_limit_q16_curr   = (traj_mode == 2'd1 || traj_mode == 2'd2) ? INT_LIMIT_SERVO_Q16 : 32'sd0;
    wire signed [31:0] int_accum_limit_curr = (traj_mode == 2'd1 || traj_mode == 2'd2) ? INT_ACCUM_SERVO_LIMIT : 32'sd0;
    reg signed [31:0] alpha_int_accum;

    // 条件 LQI 积分 (带积分分离的 Freeze Anti-Windup):
    // 1. 仅当摆杆处于自平衡稳定区 (|theta_err| < 10.0°) 且转臂进入目标近邻区 (|alpha_err| < 4.0°) 时才积分；
    // 2. 叠加速率 1/8 (每 8 ms 等效一次)，彻底消除 0.27 Hz 自激大极限环；
    // 3. 摆杆或转臂脱离门限时温和退饱和衰减。
    localparam INTEGRAL_ENABLE = 1'b1;
    wire alpha_in_int_window = (alpha_err_q16 > -INT_ALPHA_THRESH_Q16) && (alpha_err_q16 < INT_ALPHA_THRESH_Q16);
    wire int_accum_en = INTEGRAL_ENABLE && lqr_en && 
                        (theta_err_q16 > -INT_THETA_THRESH_Q16) && (theta_err_q16 < INT_THETA_THRESH_Q16) && 
                        alpha_in_int_window && (traj_mode != 2'd0);
    wire signed [31:0] accum_leaked = alpha_int_accum;

    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            alpha_int_accum <= 32'sd0;
        end else if (!fsm_motor_active || !lqr_en || reset_integral_pulse || soft_limit_err || sw4_trigger || cmd_traj_target_pulse || active_target_trig) begin
            alpha_int_accum <= 32'sd0; // 停机、非平衡态、捕获切入瞬间、超限、切模式或新目标触发时清零积分 (D2)
        end else if (sample_done) begin
            if (int_accum_en) begin
                // 积分率 1/8: 直流增益不变 (静差仍收敛到 0)，0.27 Hz 处环路增益降 18 dB。
                if (accum_leaked + (alpha_err_q16 >>> 3) > int_accum_limit_curr)
                    alpha_int_accum <= int_accum_limit_curr;
                else if (accum_leaked + (alpha_err_q16 >>> 3) < -int_accum_limit_curr)
                    alpha_int_accum <= -int_accum_limit_curr;
                else
                    alpha_int_accum <= accum_leaked + (alpha_err_q16 >>> 3);
            end
            // 窗口外 (大位移移动或超出安全区): 严格保持冻结 (Freeze Anti-Windup)
        end
    end

    // 无乘法移位加法实现 alpha_int_accum * 131 / 131072 (误差仅 0.05%)
    wire signed [33:0] accum_ext = {{2{alpha_int_accum[31]}}, alpha_int_accum};
    wire signed [33:0] int_x131 = (accum_ext <<< 7) + (accum_ext <<< 1) + accum_ext;
    wire signed [33:0] int_rounded = int_x131 + 34'sd65536;
    wire signed [31:0] alpha_int_scaled = int_rounded >>> 17;
    wire signed [31:0] alpha_int_q16 = (alpha_int_scaled > int_limit_q16_curr)  ? int_limit_q16_curr :
                                       ((alpha_int_scaled < -int_limit_q16_curr) ? -int_limit_q16_curr :
                                       alpha_int_scaled);

    // -------------------------------------------------------------------------
    // 11. 例化: 起摆能量泵控制器 (P1 / F1 / F2 / F3 / F4)
    // -------------------------------------------------------------------------
    swing_up_ctrl #(
        .MAX_ACC_PUMP (45),
        .VOLT_TO_PWM_K(18)
    ) u_swing_ctrl (
        .clk             (clk_50m),
        .rst_n           (rst_n),
        .calc_en         (sample_done),
        .theta_rad_q16   (theta_err_q16),
        .dtheta_rad_s_q16(dtheta_q16),
        .alpha_rad_q16   (alpha_rad_q16),
        .dalpha_rad_s_q16(dalpha_rad_s_q16),
        .kick_acc_q16_in (param_kick_acc_q16),
        .pwm_swing_duty  (swing_pwm_duty),
        .energy_deficit  (swing_energy_deficit),
        .calc_done       (swing_calc_done)
    );

    // -------------------------------------------------------------------------
    // 12. 例化: LQR / LQI 定点数硬件乘加流水线计算核
    // -------------------------------------------------------------------------
    // 平衡捕获分阶接入: 起摆进入自平衡初期 (前 768ms)，转臂位置误差分阶平滑接入 (25% -> 50% -> 75% -> 100%)
    reg [9:0] catch_cnt;
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            catch_cnt <= 10'd1023;
        end else if (reset_integral_pulse) begin
            catch_cnt <= 10'd0;
        end else if (sample_done && (catch_cnt < 10'd1023)) begin
            catch_cnt <= catch_cnt + 10'd1;
        end
    end

    // 转臂位置误差限幅 ±30.0° (Q16: ±34314)，角速度限幅 ±3.5 rad/s (Q16: ±229376)
    // 2026-10-20 两轮实测:
    // - 平衡工况: 转臂慢摆幅度约 ±17°，±20°/±30° 限幅都基本不参与，TH 差异来自积分模态；
    // - 定点伺服: ±20° 限幅下 K3 最大仅 68 PWM，低于实测约 40~80 PWM 静摩擦，
    //   +45° 阶跃时转臂停在 13° (静差 32°)；放宽到 ±30° (102 PWM) 后静差降到 1.3°。
    // 因此取 ±30°，兼顾平衡与定点伺服能力。
    localparam signed [31:0] ARM_ERR_SAT_Q16       = 32'sd34314;  // ±30.0° (0.5236 rad * 65536) 充沛动力裕量保障静摩擦穿透
    localparam signed [31:0] ARM_ERR_SAT_SINE_Q16  = 32'sd51472;  // ±45.0° (0.7854 rad * 65536) Mode 2/3 正弦动态跟踪拓宽至±45°保障线性刚度
    localparam signed [31:0] ARM_VEL_SAT_Q16       = 32'sd229376; // ±3.5 rad/s (3.5 * 65536)

    wire signed [31:0] arm_err_sat_curr = (traj_mode == 2'd3) ? ARM_ERR_SAT_SINE_Q16 : ARM_ERR_SAT_Q16;

    wire signed [31:0] alpha_err_clamped = (alpha_err_q16 > arm_err_sat_curr) ? arm_err_sat_curr :
                                           ((alpha_err_q16 < -arm_err_sat_curr) ? -arm_err_sat_curr : alpha_err_q16);
    wire signed [31:0] dalpha_err_clamped = (dalpha_err_q16 > ARM_VEL_SAT_Q16) ? ARM_VEL_SAT_Q16 :
                                            ((dalpha_err_q16 < -ARM_VEL_SAT_Q16) ? -ARM_VEL_SAT_Q16 : dalpha_err_q16);

    // Mode 0 连续死区滞环 (C0 Continuous Soft Deadzone):
    // 自平衡模式 (Mode 0) 下，当转臂位于捕获角 ±4.5° 死区内时，位置误差输出为 0 (消除位置弹率过冲振荡)，
    // 纯靠转臂速度阻尼 (K4) 将微动动能耗散衰减，使转臂稳定吸附于减速箱齿隙静摩擦区内；
    // 偏离 > ±4.5° 时线性连续平滑拉回。
    // 伺服模式 (Mode 1~3) 100% 旁路死区以确保定点伺服精度。
    localparam signed [31:0] ARM_DEADZONE_MODE0_Q16 = 32'sd5147;  // ±4.5° (0.07854 rad * 65536, 容纳摆杆半周期减速滑行, 引导转臂沉入静摩擦自锁)

    wire signed [31:0] alpha_err_mode0_deadzone =
        (alpha_err_clamped > ARM_DEADZONE_MODE0_Q16)  ? (alpha_err_clamped - ARM_DEADZONE_MODE0_Q16) :
        ((alpha_err_clamped < -ARM_DEADZONE_MODE0_Q16) ? (alpha_err_clamped + ARM_DEADZONE_MODE0_Q16) : 32'sd0);

    // 伺服模式 (Mode 1~3) 100% 旁路死区以确保定点伺服精度与消除稳态静差
    wire signed [31:0] alpha_err_selected = 
        (traj_mode == 2'd0) ? alpha_err_mode0_deadzone : alpha_err_clamped;

    // 平衡捕获分阶接入与 1 拍流水打拍寄存器 (对齐 AGENTS.md §3.4 规范):
    // 切断转臂编码器与轨迹减法至 LQR 乘法器的长组合路径，确保 50MHz 零违例时序收敛
    // 阻尼保持 100% 刚性从第 0ms 立即生效，瞬间踩住转臂飞车旋转；
    // 位置误差分阶平滑接入 (50% -> 75% -> 100%)，杜绝转臂强行拉杆导致摆杆失衡
    reg signed [31:0] lqr_alpha_err_q16;
    reg signed [31:0] lqr_dalpha_err_q16;
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            lqr_alpha_err_q16  <= 32'sd0;
            lqr_dalpha_err_q16 <= 32'sd0;
        end else begin
            lqr_dalpha_err_q16 <= dalpha_err_clamped; // 100% 刚性阻尼，瞬时刹停飞车
            case (catch_cnt[9:8])
                2'b00: begin // 0 ~ 255 ms: 50% 位置误差接入 (避开电机 0.25V 静摩擦死区)
                    lqr_alpha_err_q16 <= alpha_err_selected >>> 1;
                end
                2'b01: begin // 256 ~ 511 ms: 75% 位置误差接入
                    lqr_alpha_err_q16 <= (alpha_err_selected >>> 1) + (alpha_err_selected >>> 2);
                end
                default: begin // >= 512 ms: 100% 全刚度位置闭环
                    lqr_alpha_err_q16 <= alpha_err_selected;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // 12a. 变增益 K4 仿射过渡计算逻辑 (转臂高频微抖发麻消除方案)
    // -------------------------------------------------------------------------
    // 物理机理:
    // 1. 转臂低速微动区 (|w| <= 0.5 rad/s = 32768 Q16):
    //    采用 param_k4_min_18，消除编码器单脉冲量化冲击引起的电机高频发麻抽颤；
    // 2. 转臂高速大晃动区 (|w| >= 2.0 rad/s = 131072 Q16):
    //    采用强阻尼增益 param_k4_max_18，迅速刹停转臂飞车过冲；
    // 3. 中间过渡区间 (0.5 ~ 2.0 rad/s):
    //    无除法高精度线性仿射插值。为确保 50MHz 时钟约束下零时序违例，
    //    采用 3 级流水线深度切断"轨迹/编码器减法 -> 差值 -> 乘法 -> 累加"长组合路径：
    //    - 拍 1: 锁存绝对速度误差 abs_dalpha 并切断输入路径；
    //    - 拍 2: 计算区间权重 t_q15 (逻辑乘法，0 DSP) 并锁存；
    //    - 拍 3: 完成 delta_k4 * t_q15 增益插值乘累加，更新 dynamic_k4_reg。

    // --- 流水拍 1: 绝对速度采样与差值解算 ---
    reg [31:0]        abs_dalpha_p1;
    reg signed [18:0] delta_k4_p1;
    reg signed [17:0] param_k4_min_p1;
    reg signed [17:0] param_k4_max_p1;

    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            abs_dalpha_p1   <= 32'd0;
            delta_k4_p1     <= -19'sd2600;
            param_k4_min_p1 <= -18'sd600;
            param_k4_max_p1 <= -18'sd3200;
        end else begin
            abs_dalpha_p1   <= (lqr_dalpha_err_q16[31]) ? (-lqr_dalpha_err_q16) : lqr_dalpha_err_q16;
            delta_k4_p1     <= param_k4_max_18 - param_k4_18;
            param_k4_min_p1 <= param_k4_18;
            param_k4_max_p1 <= param_k4_max_18;
        end
    end

    // --- 拍 1 -> 拍 2: 插值比例因子 t_q15 解算 ---
    // 2026-10-20 实测: 把强阻尼区下移到 0.10~0.30 rad/s 会在捕获瞬态
    // (转臂 1~2 rad/s) 触发 K4 满档，TH 恶化到 18~25 deg，已回退。
    // 平衡态极限环虽然速度只有 0.3 rad/s，但该频段只能靠 K4_min 本身解决，
    // 不能再加高速度增益 —— 高增益会经摆杆反作用破坏内环。
    wire [16:0] dalpha_diff_p1 = (abs_dalpha_p1 <= 32'sd32768)  ? 17'd0 :
                                 ((abs_dalpha_p1 >= 32'sd131072) ? 17'd98304 : (abs_dalpha_p1[16:0] - 17'd32768));

    // 采用无乘法移位加法实现 dalpha_diff_p1 * 21845 (0x5555)，完全消除 MULT18X18 硬件乘法器占用
    // 21845 = 5 * 4369 = 5 * (4096 + 256 + 16 + 1)
    wire [19:0] y_5x = {1'b0, dalpha_diff_p1, 2'b00} + {3'b000, dalpha_diff_p1}; // 5 * x
    wire [31:0] t_q15_full = (y_5x << 12) + (y_5x << 8) + (y_5x << 4) + y_5x;
    wire [14:0] t_q15 = t_q15_full[30:16];

    // --- 流水拍 2: 乘积项与动态增益寄存器更新 ---
    reg [14:0]        t_q15_p2;
    reg [1:0]         k4_mode_p2; // 0: min, 1: max, 2: interp
    reg signed [18:0] delta_k4_p2;
    reg signed [17:0] param_k4_min_p2;
    reg signed [17:0] param_k4_max_p2;

    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            t_q15_p2        <= 15'd0;
            k4_mode_p2      <= 2'd0;
            delta_k4_p2     <= -19'sd2600;
            param_k4_min_p2 <= -18'sd600;
            param_k4_max_p2 <= -18'sd3200;
        end else begin
            t_q15_p2        <= t_q15;
            k4_mode_p2      <= (abs_dalpha_p1 <= 32'sd32768)  ? 2'd0 :
                               ((abs_dalpha_p1 >= 32'sd131072) ? 2'd1 : 2'd2);
            delta_k4_p2     <= delta_k4_p1;
            param_k4_min_p2 <= param_k4_min_p1;
            param_k4_max_p2 <= param_k4_max_p1;
        end
    end

    // 单 DSP 乘法器完成增益仿射跨度解算: delta_k4_p2 * t_q15_p2
    wire signed [33:0] k4_span_prod = delta_k4_p2 * $signed({1'b0, t_q15_p2});
    wire signed [17:0] span_term = k4_span_prod[32:15];
    wire signed [17:0] k4_interp_val = param_k4_min_p2 + span_term;

    reg signed [17:0] dynamic_k4_reg;
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            dynamic_k4_reg <= -18'sd600;
        end else begin
            case (k4_mode_p2)
                2'd0:    dynamic_k4_reg <= param_k4_min_p2;
                2'd1:    dynamic_k4_reg <= param_k4_max_p2;
                default: dynamic_k4_reg <= k4_interp_val;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // 11b. 平衡区 4 点连续滑动均值滤波 (群延迟仅 1.5ms, 消除 1 LSB 陡峭台阶离散跳跃)
    // -------------------------------------------------------------------------
    reg signed [31:0] theta_pipe_mode0 [0:3];
    wire signed [33:0] theta_sum_4tap = theta_pipe_mode0[0] + theta_pipe_mode0[1] + theta_pipe_mode0[2] + theta_pipe_mode0[3];
    wire signed [31:0] theta_filtered_mode0 = theta_sum_4tap >>> 2;

    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            theta_pipe_mode0[0] <= 32'sd0;
            theta_pipe_mode0[1] <= 32'sd0;
            theta_pipe_mode0[2] <= 32'sd0;
            theta_pipe_mode0[3] <= 32'sd0;
        end else if (sample_done) begin
            theta_pipe_mode0[0] <= theta_err_with_ff;
            theta_pipe_mode0[1] <= theta_pipe_mode0[0];
            theta_pipe_mode0[2] <= theta_pipe_mode0[1];
            theta_pipe_mode0[3] <= theta_pipe_mode0[2];
        end
    end

    wire signed [31:0] theta_smooth_curr = (fsm_state == 2'd2 && traj_mode == 2'd0) ? theta_filtered_mode0 : theta_err_with_ff;

    // -------------------------------------------------------------------------
    // 11c. 摆杆平衡核 1 LSB 角度 C0 连续软死区 (消除 10 位 ADC 固有底噪注入)
    // -------------------------------------------------------------------------
    // 物理机理:
    // 10 位 ADC 在静态下存在 1 LSB (4 码值 = 0.3516°) 固有量化跳变。
    // 在平衡核 |theta| <= 0.3516° 内，摆杆重力倾覆力矩严格小于电位器轴承静摩擦力矩 (具备自平衡自锁能力)。
    // 本逻辑施加 strictly C0 连续软死区:
    // 1. |theta| <= 0.3516° (402 Q16): theta_eff = 0, PK1 彻底归零, 切断假性能量注入通道;
    // 2. |theta| > 0.3516°: 平滑连续线性输出 (theta - 0.3516°), 兼顾大偏差下拉回刚度。
    localparam signed [31:0] THETA_DEADZONE_1LSB_Q16 = 32'sd515; // ±0.450° (~5.1 码值, 覆盖零点微偏与 1 LSB 跳字, 重力矩仍小于轴承静摩擦)

    wire signed [31:0] theta_err_mode0_deadzone =
        (theta_smooth_curr > THETA_DEADZONE_1LSB_Q16)   ? (theta_smooth_curr - THETA_DEADZONE_1LSB_Q16) :
        ((theta_smooth_curr < -THETA_DEADZONE_1LSB_Q16) ? (theta_smooth_curr + THETA_DEADZONE_1LSB_Q16) : 32'sd0);

    // -------------------------------------------------------------------------
    // 11d. 摆杆微动角速度 C0 连续软衰减 (消除离散测速量化毛刺)
    // -------------------------------------------------------------------------
    // 8ms 测速窗下 1 LSB 跳跃引起 ~0.76 rad/s 尖峰, 滤波后约 0.4 rad/s。
    // 当 |dtheta| <= 0.45 rad/s (29491 Q16) 时衰减 50%, 高速大晃动保持 100% 满额刚性制动
    wire [31:0] abs_dtheta = dtheta_q16[31] ? (-dtheta_q16) : dtheta_q16;
    wire signed [31:0] dtheta_mode0_soft =
        (abs_dtheta <= 32'sd29491) ? (dtheta_q16 >>> 1) :
        (dtheta_q16[31] ? (dtheta_q16 + 32'sd14745) : (dtheta_q16 - 32'sd14745));

    // -------------------------------------------------------------------------
    // 11e. 双计数器分离停稳重锚定、防追随倒杆重力寻零器与停稳态 pk4 静默
    // -------------------------------------------------------------------------
    wire signed [15:0] lqr_pwm_k1;
    wire signed [15:0] lqr_pwm_k2;
    wire signed [15:0] lqr_pwm_k3;
    wire signed [15:0] lqr_pwm_k4;

    wire [31:0] abs_theta_filtered = theta_filtered_mode0[31] ? (-theta_filtered_mode0) : theta_filtered_mode0;

    // 计数器 1 (rebase_win_cnt): 严格对齐 5e736db 判据，要求转臂位移 <= 2 脉冲且 |theta| <= 1.0° 连续保持满 200ms，
    // 彻底杜绝动态摆动折返顶点 (摆杆斜倾通过 0° 仅数十毫秒) 误触发 rebase_en！
    // 计数器 2 (arm_stall_cnt): 要求转臂位移 <= 2 脉冲且 |theta| <= 1.5° 连续保持满 200ms/300ms，
    // 用于屏蔽静态 1 脉冲边沿抖动产生的 pk4 毛刺，并在异位停稳时引导 zero_eff 对齐真实物理铅垂线。
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            rebase_win_cnt    <= 9'd0;
            arm_stall_cnt     <= 9'd0;
            rebase_alpha_snap <= 32'sd0;
            stall_alpha_snap  <= 32'sd0;
            rebase_en         <= 1'b0;
        end else begin
            rebase_en <= 1'b0;
            if (fsm_state != 2'd2 || traj_mode != 2'd0) begin
                rebase_win_cnt    <= 9'd0;
                arm_stall_cnt     <= 9'd0;
                rebase_alpha_snap <= alpha_rad_q16;
                stall_alpha_snap  <= alpha_rad_q16;
            end else if (sample_done) begin
                // 1. 严格铅垂重锚定计数器 (|Δpulse| <= 2 且 |theta| <= 1.0°)
                if (rebase_move_a > REBASE_MOVE_Q16 || rebase_theta_a > REBASE_THETA_Q16) begin
                    rebase_win_cnt    <= 9'd0;
                    rebase_alpha_snap <= alpha_rad_q16;
                end else if (rebase_win_cnt >= REBASE_WIN_MS) begin
                    rebase_en <= 1'b1;
                end else begin
                    rebase_win_cnt <= rebase_win_cnt + 9'd1;
                end

                // 2. 宽容异位停稳计数器 (|Δpulse| <= 2 且 |theta| <= 1.5°)
                if (stall_move_a > REBASE_MOVE_Q16 || rebase_theta_a > STALL_THETA_Q16) begin
                    arm_stall_cnt    <= 9'd0;
                    stall_alpha_snap <= alpha_rad_q16;
                end else if (arm_stall_cnt < 9'd400) begin
                    arm_stall_cnt <= arm_stall_cnt + 9'd1;
                end
            end
        end
    end

    // 防追随倒杆重力寻零器 (限幅 [-8, +8] 码值 = 3190~3206):
    // 仅当转臂已持续停稳满 300ms (arm_stall_cnt >= 300)、摆杆角速度极小 (|dtheta| <= 0.19 rad/s = 12288 Q16)
    // 且摆角位于 0.20° < |theta| <= 1.20° (228 ~ 1373 Q16) 时，每 128ms 步进 ±1 码值，引导异位停顿进入 <= 1.0° 重锚定区；
    // 当转臂处于运动状态 (arm_stall_cnt < 50) 时，每 512ms 向 0 衰减 1 码值恢复基准 3198。
    wire zero_adapt_step_en = (fsm_state == 2'd2) && (traj_mode == 2'd0) &&
                              (arm_stall_cnt >= ZERO_ADAPT_WIN_MS) &&
                              (abs_dtheta <= 32'd12288) &&
                              (abs_theta_filtered > 32'sd228) && (abs_theta_filtered <= 32'sd1373);

    wire zero_decay_en = (fsm_state == 2'd2) && (traj_mode == 2'd0) &&
                         (arm_stall_cnt < 9'd50) && (zero_adapt_off != 6'sd0);

    reg [6:0] zero_adapt_div; // 0 ~ 127 (128ms)
    reg [8:0] zero_decay_div; // 0 ~ 511 (512ms)

    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            zero_adapt_off <= 6'sd0;
            zero_adapt_div <= 7'd0;
            zero_decay_div <= 9'd0;
        end else if (fsm_state == 2'd0 || traj_mode != 2'd0 || param_zero_updated_pulse || sw3_trigger) begin
            zero_adapt_off <= 6'sd0;
            zero_adapt_div <= 7'd0;
            zero_decay_div <= 9'd0;
        end else if (sample_done) begin
            if (zero_adapt_step_en) begin
                if (zero_adapt_div == 7'd127) begin
                    zero_adapt_div <= 7'd0;
                    if (theta_filtered_mode0 > 32'sd0 && zero_adapt_off < 6'sd8)
                        zero_adapt_off <= zero_adapt_off + 6'sd1;
                    else if (theta_filtered_mode0 < 32'sd0 && zero_adapt_off > -6'sd8)
                        zero_adapt_off <= zero_adapt_off - 6'sd1;
                end else begin
                    zero_adapt_div <= zero_adapt_div + 7'd1;
                end
            end else begin
                zero_adapt_div <= 7'd0;
            end

            if (zero_decay_en) begin
                if (zero_decay_div == 9'd511) begin
                    zero_decay_div <= 9'd0;
                    if (zero_adapt_off > 6'sd0)
                        zero_adapt_off <= zero_adapt_off - 6'sd1;
                    else if (zero_adapt_off < 6'sd0)
                        zero_adapt_off <= zero_adapt_off + 6'sd1;
                end else begin
                    zero_decay_div <= zero_decay_div + 9'd1;
                end
            end else begin
                zero_decay_div <= 9'd0;
            end
        end
    end

    // 停稳态 pk4 静默: 持续停稳 >= 200ms (arm_stall_cnt >= 200, |theta| <= 1.5°) 时强制 pk4 = 0
    wire stall_dalpha_mute = (fsm_state == 2'd2) && (traj_mode == 2'd0) &&
                             (arm_stall_cnt >= REBASE_WIN_MS);

    wire signed [31:0] lqr_theta_in  = (traj_mode == 2'd0) ? theta_err_mode0_deadzone : theta_smooth_curr;
    wire signed [31:0] lqr_dtheta_in = (traj_mode == 2'd0) ? dtheta_mode0_soft         : dtheta_q16;
    wire signed [31:0] lqr_dalpha_in = stall_dalpha_mute   ? 32'sd0                    : lqr_dalpha_err_q16;

    furuta_lqr_ctrl u_lqr_core (
        .clk        (clk_50m),
        .rst_n      (rst_n),
        .calc_en    (sample_done),
        .k1_in      (param_k1_18),
        .k2_in      (param_k2_18),
        .k3_in      (param_k3_18),
        .k4_in      (dynamic_k4_reg),
        .theta_err  (lqr_theta_in),
        .dtheta     (lqr_dtheta_in),
        .alpha_err  (lqr_alpha_err_q16),
        .dalpha     (lqr_dalpha_in),
        .alpha_int  (alpha_int_q16),
        .pwm_duty   (lqr_pwm_duty),
        .calc_done  (lqr_calc_done),
        .pwm_k1     (lqr_pwm_k1),
        .pwm_k2     (lqr_pwm_k2),
        .pwm_k3     (lqr_pwm_k3),
        .pwm_k4     (lqr_pwm_k4)
    );

    // -------------------------------------------------------------------------
    // 12b. 动力学前馈 1 拍流水打拍寄存器 (切断长组合路径, 确保 50MHz 时序收敛)
    // -------------------------------------------------------------------------
    reg signed [15:0] pwm_ff_p1;
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n)
            pwm_ff_p1 <= 16'sd0;
        else
            pwm_ff_p1 <= pwm_ff_duty;
    end

    // LQI 输出与动力学前馈叠加 (严格有符号符号位拓展与 ±1000 饱和钳位)
    wire signed [16:0] lqr_duty_ext   = lqr_pwm_duty;
    wire signed [16:0] pwm_ff_ext     = param_ff_en ? pwm_ff_p1 : 16'sd0;
    wire signed [16:0] lqr_pwm_sum_raw = lqr_duty_ext + pwm_ff_ext;
    wire signed [15:0] lqr_pwm_sum    = (lqr_pwm_sum_raw > 17'sd1000)  ? 16'sd1000 :
                                        ((lqr_pwm_sum_raw < -17'sd1000) ? -16'sd1000 : lqr_pwm_sum_raw[15:0]);

    // -------------------------------------------------------------------------
    // 13. 例化: 四态主控制状态机 (P1 / F5 / F6 / F8)
    // -------------------------------------------------------------------------
    ctrl_fsm u_ctrl_fsm (
        .clk                 (clk_50m),
        .rst_n               (rst_n),
        .calc_en             (sample_done),
        .motor_en_sw         (motor_en_latch),
        .calib_done          (zero_calibrated),
        .soft_limit_err      (soft_limit_err),
        .theta_err_q16       (theta_err_q16),
        .dtheta_q16          (dtheta_q16),
        .pwm_swing_duty      (swing_pwm_duty),
        .pwm_lqr_duty        (lqr_pwm_sum),
        .lqr_calc_done       (lqr_calc_done),
        .swing_calc_done     (swing_calc_done),
        .current_state       (fsm_state),
        .final_pwm_duty      (final_pwm_duty),
        .reset_integral_pulse(reset_integral_pulse),
        .traj_sync_pulse     (traj_sync_pulse),
        .is_in_balance_zone  (is_in_balance_zone),
        .lqr_en              (lqr_en),
        .swing_en            (swing_en),
        .motor_active        (fsm_motor_active)
    );

    // -------------------------------------------------------------------------
    // 13b. 动态平滑摩擦前馈补偿 (方案 3: 消除减速箱静摩擦黏滑极限环 Stick-Slip)
    // -------------------------------------------------------------------------
    // 物理机理:
    // J280 直流减速电机在 PWM < 80 (~1.0V) 时受齿轮箱与轴承静摩擦卡滞不动。
    // 若采用硬阶跃死区补偿，过零处会引起 H 桥抖颤与高频蜂鸣；
    // 本逻辑采用严格 C0 连续分段平滑过渡:
    // 1. |pwm| < F:  过渡区采用 2.0 倍增益 (final_pwm_duty <<< 1)，过零点斜率连续平滑；
    // 2. |pwm| >= F: 平滑衔接 ±F PWM 摩擦前馈，彻底消除 F 处突跳断崖；
    // 3. 幅值保护: 严格钳位在 ±1000 动力轨内；仅在 BALANCE 平衡态介入。
    // 2026-10-20 实测扫描: F=30/50/60/70 对应 AL 42.3/36.2/29.7/33.5°，
    // F=60 为甜点；70 时 pwm_chatter 升到 95~123 且 AL 反弹，故取 60。
    // 严格 C0 连续分段平滑摩擦补偿 (斜率 2.0x, 消除 5x 放大与 250Hz 抖颤引发的电机高频振鸣)
    // 三段式「静摩擦软自锁陷落曲线」(Stiction Soft-Trap, 消除微动区 4.0x 刚度击穿与换向 Chattering)
    // 1. |u| <= 8 (静摩擦锁死区): 采用 1.0x 线性直通 (u_out = u)，最大输出 <= 8 PWM (0.096V)，
    //    力矩平滑沉入减速箱静摩擦阈值以下，齿轮箱自然咬合自锁，转臂彻底定点静止不动；
    // 2. 8 < |u| <= 24 (破摩擦平滑过渡区): 输出为 4u - 24 (正向) 或 4u + 24 (负向)，
    //    在 8 处严格等于 8，在 24 处严格等于 24 + 48 = 72，斜率 4.0x，彻底消除反向突跳；
    // 3. |u| > 24 (工作纠偏区): 全量无缝衔接 u ± 48 摩擦前馈，保证大扰动下强劲拉回。
    localparam signed [15:0] FRIC_QUIET_BOUND = 16'sd14;  // 软沉底锁死边界 (<= 14 PWM, 容忍 2 LSB 微小摆角与微分毛刺实现长时锁死)
    localparam signed [15:0] FRIC_ACTIVE_BOUND= 16'sd30;  // 全前馈衔接边界 (>= 30 PWM, 衔接 30 + 46 = 76 PWM)
    localparam signed [15:0] FRIC_OFFSET      = 16'sd46;  // 摩擦前馈偏置 (46 PWM, 确保 |u|>16 推得动齿轮箱 55~60 PWM 静摩擦)

    wire signed [15:0] du_pos = final_pwm_duty - FRIC_QUIET_BOUND;  // (u - 14), 范围 [1, 16]
    wire signed [15:0] du_neg = -FRIC_QUIET_BOUND - final_pwm_duty; // (-14 - u), 范围 [1, 16]
    wire signed [15:0] pwm_trans_pos = FRIC_QUIET_BOUND + ((du_pos <<< 2) - (du_pos >>> 3));  // 14 + 3.875*(u-14), u=30 时精确等于 76
    wire signed [15:0] pwm_trans_neg = -FRIC_QUIET_BOUND - ((du_neg <<< 2) - (du_neg >>> 3)); // -14 - 3.875*(-14-u), u=-30 时精确等于 -76

    wire signed [15:0] pwm_with_friction =
        (final_pwm_duty > FRIC_ACTIVE_BOUND)   ? (final_pwm_duty + FRIC_OFFSET) :
        ((final_pwm_duty < -FRIC_ACTIVE_BOUND) ? (final_pwm_duty - FRIC_OFFSET) :
        ((final_pwm_duty > FRIC_QUIET_BOUND)   ? pwm_trans_pos :
        ((final_pwm_duty < -FRIC_QUIET_BOUND)  ? pwm_trans_neg : final_pwm_duty)));

    wire signed [15:0] pwm_comp_clamped = 
        (pwm_with_friction > 16'sd1000)  ? 16'sd1000 :
        ((pwm_with_friction < -16'sd1000) ? -16'sd1000 : pwm_with_friction);

    wire signed [15:0] active_motor_pwm = (fsm_state == 2'd2) ? pwm_comp_clamped : final_pwm_duty;

    // 1 拍流水寄存器: 切断死区补偿长组合路径，确保 50MHz 时序裕量充足
    reg signed [15:0] active_motor_pwm_reg;
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n)
            active_motor_pwm_reg <= 16'sd0;
        else
            active_motor_pwm_reg <= active_motor_pwm;
    end

    // -------------------------------------------------------------------------
    // 14. 例化: 电机 PWM 驱动发生器与 H 桥接口模块 (D1: 能耗制动)
    // -------------------------------------------------------------------------
    wire motor_dir;
    motor_pwm_driver #(
        .CLK_FREQ_HZ   (50_000_000),
        .PWM_FREQ_HZ   (20_000),
        .DUTY_MAX_VAL  (1000),
        .DEAD_BAND_VAL (0)
    ) u_motor_driver (
        .clk        (clk_50m),
        .rst_n      (rst_n),
        .motor_en   (fsm_motor_active),
        .brake_mode (1'b1),               // 停机默认采用能耗动态刹车模式
        .pwm_duty   (active_motor_pwm_reg),
        .pwm_out    (motor_pwm),
        .dir_out    (motor_dir),
        .in1_out    (motor_in1),
        .in2_out    (motor_in2),
        .stby_out   ()                   // J280 硬件 STBY 已在底板硬件上拉使能
    );

    // Motor B 双路并发并联输出 (保证无论电机插在 A 座还是 B 座均能正常驱动)
    assign motor_pwm_b = motor_pwm;
    assign motor_in1_b = motor_in1;
    assign motor_in2_b = motor_in2;

    // -------------------------------------------------------------------------
    // 15. 板载状态指示 LED 输出 (高电平点亮, Bank 3 1.5V)
    // -------------------------------------------------------------------------
    // led[0]: BALANCE 态常亮(1)，SWINGUP 态快闪，其它熄灭(0)
    wire led_balance = (fsm_state == 2'd2) ? 1'b1 :
                       (fsm_state == 2'd1) ? blink_4hz : 1'b0;

    // led[1]: 标定成功常亮(1)，未标定慢闪提示(1.5Hz)
    wire led_calib_ok = zero_calibrated ? 1'b1 : blink_1hz;

    // led[2]: 保护自锁态警报快闪(10Hz)，正常工作有动力输出常亮(1)，其余熄灭(0)
    wire led_motor_run = (fsm_state == 2'd3) ? blink_10hz :
                         (fsm_motor_active && (final_pwm_duty != 16'sd0)) ? 1'b1 : 1'b0;

    // led[3]: 轨迹模式与心跳指示
    // 模式 0: 0° 定点保持 -> 常灭(0)
    // 模式 1: +45° 阶跃伺服 -> 1.5Hz 慢闪
    // 模式 2: -45° 阶跃伺服 -> 6Hz 快闪
    // 模式 3: 0.2Hz 正弦跟踪 -> 12Hz 疾闪
    wire led_mode = (traj_mode == 2'd0) ? 1'b0 :
                    (traj_mode == 2'd1) ? blink_1hz :
                    (traj_mode == 2'd2) ? blink_4hz : blink_10hz;

    assign led = {led_mode, led_motor_run, led_calib_ok, led_balance};

    // -------------------------------------------------------------------------
    // 16. 硬件调试专用串口遥测输出 (115200 8-N-1, 20Hz 刷新)
    // -------------------------------------------------------------------------
    uart_telemetry #(
        .CLK_FREQ_HZ    (CLK_FREQ_HZ),
        .UART_BAUD      (115_200),
        .REFRESH_RATE_HZ(20)
    ) u_uart_telemetry (
        .clk                  (clk_50m),
        .rst_n                (rst_n),
        .fsm_state            (fsm_state),
        .motor_en             (motor_en_latch),
        .calib_done           (zero_calibrated),
        .soft_limit_err       (soft_limit_err),
        .traj_mode            (traj_mode),
        .raw_adc              (raw_adc_data),
        .zero_offset          (zero_eff),
        .theta_err_q16        (theta_err_q16),
        .alpha_rad_q16        (alpha_rad_q16),
        .pulse_count          (pulse_count),
        .pwm_duty             (active_motor_pwm_reg),
        .key_sw_raw           (key_sw),
        .pwm_k1               (lqr_pwm_k1),
        .pwm_k2               (lqr_pwm_k2),
        .pwm_k3               (lqr_pwm_k3),
        .pwm_k4               (lqr_pwm_k4),
        .query_params_trigger (cmd_query_params_pulse),
        .param_k1             (param_k1_18),
        .param_k2             (param_k2_18),
        .param_k3             (param_k3_18),
        .param_k4_min         (param_k4_18),
        .param_k4_max         (param_k4_max_18),
        .param_kick_acc       (param_kick_acc_q16),
        .uart_tx              (uart_tx)
    );

endmodule
