// =============================================================================
// 全国大学生嵌入式芯片与系统设计竞赛 - 选题一 (J280 姿态控制系统)
// 模块名称: uart_telemetry
// 功能描述: 硬件调试串口遥测模块 (115200 bps, 8-N-1)
//           将 J280 核心控制姿态、ADC 码值、零位标定、按键状态及电机控制量
//           以纯 ASCII 格式周期性 (20Hz / 50ms) 发送至上位机/串口助手。
//
// 格式范例:
// S=0 EN=0 CA=0 LM=0 K=1111 | ADC=2048 ZR=2048 | TH=+180 AL=+000 | PLS=+00000 PWM=+0000\r\n
// =============================================================================

module uart_telemetry #(
    parameter integer CLK_FREQ_HZ     = 50_000_000,
    parameter integer UART_BAUD       = 115_200,
    parameter integer REFRESH_RATE_HZ = 20          // 20Hz 发送频率 (每 50ms 发送一帧)
)(
    input  wire                   clk,
    input  wire                   rst_n,

    // 核心监控状态信号
    input  wire [1:0]             fsm_state,        // 0: HANGING, 1: SWINGUP, 2: BALANCE, 3: PROTECT
    input  wire                   motor_en,         // 电机使能锁存
    input  wire                   calib_done,       // 零位标定完成标志
    input  wire                   soft_limit_err,   // 软限位错误标志
    input  wire [1:0]             traj_mode,        // 轨迹模式 (0~3)
    input  wire [11:0]            raw_adc,          // 原始 12 位 ADC 采样值
    input  wire [11:0]            zero_offset,      // 垂直零位偏移值
    input  wire signed [31:0]     theta_err_q16,    // 摆杆偏角 (Q12.16)
    input  wire signed [31:0]     alpha_rad_q16,    // 转臂偏角 (Q12.16)
    input  wire signed [31:0]     pulse_count,      // 编码器绝对脉冲计数值
    input  wire signed [15:0]     pwm_duty,         // 电机最终输出占空比
    input  wire [3:0]             key_sw_raw,       // 板载 4 位按键当前原始电平 (低有效)

    // 物理 UART 输出
    output reg                    uart_tx
);

    // -------------------------------------------------------------------------
    // 1. 定时发送节拍发生器 (每 50ms 触发一次发送)
    // -------------------------------------------------------------------------
    localparam integer TIMER_50MS_LIMIT = CLK_FREQ_HZ / REFRESH_RATE_HZ;
    reg [23:0] tick_cnt;
    reg        send_trigger;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tick_cnt     <= 24'd0;
            send_trigger <= 1'b0;
        end else if (tick_cnt >= TIMER_50MS_LIMIT - 1) begin
            tick_cnt     <= 24'd0;
            send_trigger <= 1'b1;
        end else begin
            tick_cnt     <= tick_cnt + 1'b1;
            send_trigger <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // 2. 数值预处理与角度/绝对值换算
    // -------------------------------------------------------------------------
    // 摆杆角度換算为度 (0 ~ 180): mag_theta * 14668 >>> 24
    wire        th_neg     = theta_err_q16[31];
    wire [31:0] th_abs_q16 = th_neg ? (-theta_err_q16) : theta_err_q16;
    wire [35:0] th_prod    = {18'd0, th_abs_q16[17:0]} * 36'd14668;
    wire [15:0] th_deg     = th_prod[35:24];

    // 转臂角度換算为度 (0 ~ 720): mag_alpha * 14668 >>> 24
    wire        al_neg     = alpha_rad_q16[31];
    wire [31:0] al_abs_q16 = al_neg ? (-alpha_rad_q16) : alpha_rad_q16;
    wire [35:0] al_prod    = {18'd0, al_abs_q16[17:0]} * 36'd14668;
    wire [15:0] al_deg     = al_prod[35:24];

    // 编码器脉冲绝对值 (0 ~ 32767)
    wire        pls_neg    = pulse_count[31];
    wire [15:0] pls_abs    = pls_neg ? (-pulse_count[15:0]) : pulse_count[15:0];

    // PWM 占空比绝对值 (0 ~ 1000)
    wire        pwm_neg    = pwm_duty[15];
    wire [15:0] pwm_abs    = pwm_neg ? (-pwm_duty) : pwm_duty;

    // -------------------------------------------------------------------------
    // 3. 16 位二进制转 5 位 BCD 函数 (Double-Dabble 算法)
    // -------------------------------------------------------------------------
    function [19:0] bin_to_bcd(input [15:0] val);
        integer k;
        reg [19:0] bcd;
        begin
            bcd = 20'd0;
            for (k = 0; k < 16; k = k + 1) begin
                if (bcd[3:0]   >= 4'd5) bcd[3:0]   = bcd[3:0]   + 4'd3;
                if (bcd[7:4]   >= 4'd5) bcd[7:4]   = bcd[7:4]   + 4'd3;
                if (bcd[11:8]  >= 4'd5) bcd[11:8]  = bcd[11:8]  + 4'd3;
                if (bcd[15:12] >= 4'd5) bcd[15:12] = bcd[15:12] + 4'd3;
                if (bcd[19:16] >= 4'd5) bcd[19:16] = bcd[19:16] + 4'd3;
                bcd = {bcd[18:0], val[15 - k]};
            end
            bin_to_bcd = bcd;
        end
    endfunction

    // -------------------------------------------------------------------------
    // 4. 字符串帧缓冲区装载与打拍
    // -------------------------------------------------------------------------
    localparam FRAME_LEN = 86;
    reg [7:0] frame_buf [0:FRAME_LEN-1];

    reg [19:0] bcd_adc;
    reg [19:0] bcd_zr;
    reg [19:0] bcd_th;
    reg [19:0] bcd_al;
    reg [19:0] bcd_pls;
    reg [19:0] bcd_pwm;

    reg [6:0] byte_idx;
    reg       tx_busy;

    // 格式装载 FSM
    localparam ST_IDLE    = 2'd0;
    localparam ST_CONVERT = 2'd1;
    localparam ST_LOAD    = 2'd2;
    localparam ST_SEND    = 2'd3;
    reg [1:0]  state;

    // 单字节 UART 发送控制
    localparam integer BAUD_DIV = CLK_FREQ_HZ / UART_BAUD;
    reg [15:0] baud_cnt;
    reg [3:0]  bit_idx;
    reg [9:0]  tx_shift;
    reg        byte_sending;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= ST_IDLE;
            byte_idx     <= 7'd0;
            tx_busy      <= 1'b0;
            byte_sending <= 1'b0;
            baud_cnt     <= 16'd0;
            bit_idx      <= 4'd0;
            tx_shift     <= 10'h3FF;
            uart_tx      <= 1'b1;
        end else begin
            case (state)
                ST_IDLE: begin
                    if (send_trigger && !tx_busy) begin
                        state <= ST_CONVERT;
                    end
                end

                ST_CONVERT: begin
                    bcd_adc <= bin_to_bcd({4'd0, raw_adc});
                    bcd_zr  <= bin_to_bcd({4'd0, zero_offset});
                    bcd_th  <= bin_to_bcd(th_deg);
                    bcd_al  <= bin_to_bcd(al_deg);
                    bcd_pls <= bin_to_bcd(pls_abs);
                    bcd_pwm <= bin_to_bcd(pwm_abs);
                    state   <= ST_LOAD;
                end

                ST_LOAD: begin
                    // "S=x EN=x CA=x LM=x K=xxxx | ADC=xxxx ZR=xxxx | TH=±xxx AL=±xxx | PLS=±xxxxx PWM=±xxxx\r\n"
                    frame_buf[0]  <= "S";
                    frame_buf[1]  <= "=";
                    frame_buf[2]  <= 8'h30 + {6'd0, fsm_state};
                    frame_buf[3]  <= " ";
                    frame_buf[4]  <= "E";
                    frame_buf[5]  <= "N";
                    frame_buf[6]  <= "=";
                    frame_buf[7]  <= motor_en ? "1" : "0";
                    frame_buf[8]  <= " ";
                    frame_buf[9]  <= "C";
                    frame_buf[10] <= "A";
                    frame_buf[11] <= "=";
                    frame_buf[12] <= calib_done ? "1" : "0";
                    frame_buf[13] <= " ";
                    frame_buf[14] <= "L";
                    frame_buf[15] <= "M";
                    frame_buf[16] <= "=";
                    frame_buf[17] <= soft_limit_err ? "1" : "0";
                    frame_buf[18] <= " ";
                    frame_buf[19] <= "K";
                    frame_buf[20] <= "=";
                    frame_buf[21] <= key_sw_raw[0] ? "1" : "0";
                    frame_buf[22] <= key_sw_raw[1] ? "1" : "0";
                    frame_buf[23] <= key_sw_raw[2] ? "1" : "0";
                    frame_buf[24] <= key_sw_raw[3] ? "1" : "0";
                    frame_buf[25] <= " ";
                    frame_buf[26] <= "|";
                    frame_buf[27] <= " ";
                    frame_buf[28] <= "A";
                    frame_buf[29] <= "D";
                    frame_buf[30] <= "C";
                    frame_buf[31] <= "=";
                    frame_buf[32] <= 8'h30 + bcd_adc[15:12];
                    frame_buf[33] <= 8'h30 + bcd_adc[11:8];
                    frame_buf[34] <= 8'h30 + bcd_adc[7:4];
                    frame_buf[35] <= 8'h30 + bcd_adc[3:0];
                    frame_buf[36] <= " ";
                    frame_buf[37] <= "Z";
                    frame_buf[38] <= "R";
                    frame_buf[39] <= "=";
                    frame_buf[40] <= 8'h30 + bcd_zr[15:12];
                    frame_buf[41] <= 8'h30 + bcd_zr[11:8];
                    frame_buf[42] <= 8'h30 + bcd_zr[7:4];
                    frame_buf[43] <= 8'h30 + bcd_zr[3:0];
                    frame_buf[44] <= " ";
                    frame_buf[45] <= "|";
                    frame_buf[46] <= " ";
                    frame_buf[47] <= "T";
                    frame_buf[48] <= "H";
                    frame_buf[49] <= "=";
                    frame_buf[50] <= th_neg ? "-" : "+";
                    frame_buf[51] <= 8'h30 + bcd_th[11:8];
                    frame_buf[52] <= 8'h30 + bcd_th[7:4];
                    frame_buf[53] <= 8'h30 + bcd_th[3:0];
                    frame_buf[54] <= " ";
                    frame_buf[55] <= "A";
                    frame_buf[56] <= "L";
                    frame_buf[57] <= "=";
                    frame_buf[58] <= al_neg ? "-" : "+";
                    frame_buf[59] <= 8'h30 + bcd_al[11:8];
                    frame_buf[60] <= 8'h30 + bcd_al[7:4];
                    frame_buf[61] <= 8'h30 + bcd_al[3:0];
                    frame_buf[62] <= " ";
                    frame_buf[63] <= "|";
                    frame_buf[64] <= " ";
                    frame_buf[65] <= "P";
                    frame_buf[66] <= "L";
                    frame_buf[67] <= "S";
                    frame_buf[68] <= "=";
                    frame_buf[69] <= pls_neg ? "-" : "+";
                    frame_buf[70] <= 8'h30 + bcd_pls[15:12];
                    frame_buf[71] <= 8'h30 + bcd_pls[11:8];
                    frame_buf[72] <= 8'h30 + bcd_pls[7:4];
                    frame_buf[73] <= 8'h30 + bcd_pls[3:0];
                    frame_buf[74] <= " ";
                    frame_buf[75] <= "P";
                    frame_buf[76] <= "W";
                    frame_buf[77] <= "M";
                    frame_buf[78] <= "=";
                    frame_buf[79] <= pwm_neg ? "-" : "+";
                    frame_buf[80] <= 8'h30 + bcd_pwm[15:12]; // 千位: 1 或 0 (消除 1000 变 000 假象)
                    frame_buf[81] <= 8'h30 + bcd_pwm[11:8];  // 百位
                    frame_buf[82] <= 8'h30 + bcd_pwm[7:4];   // 十位
                    frame_buf[83] <= 8'h30 + bcd_pwm[3:0];   // 个位
                    frame_buf[84] <= 8'h0D; // \r
                    frame_buf[85] <= 8'h0A; // \n

                    byte_idx <= 7'd0;
                    tx_busy  <= 1'b1;
                    state    <= ST_SEND;
                end

                ST_SEND: begin
                    if (!byte_sending) begin
                        if (byte_idx < 7'd86) begin
                            // 启动发送当前字节 (1起始位 + 8数据位 + 1停止位)
                            tx_shift     <= {1'b1, frame_buf[byte_idx], 1'b0};
                            bit_idx      <= 4'd10;
                            baud_cnt     <= 16'd0;
                            byte_sending <= 1'b1;
                            byte_idx     <= byte_idx + 1'b1;
                        end else begin
                            tx_busy <= 1'b0;
                            state   <= ST_IDLE;
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase

            // -----------------------------------------------------------------
            // 5. 波特率产生与移位寄存器串行输出
            // -----------------------------------------------------------------
            if (byte_sending) begin
                if (baud_cnt >= BAUD_DIV - 1) begin
                    baud_cnt <= 16'd0;
                    uart_tx  <= tx_shift[0];
                    tx_shift <= {1'b1, tx_shift[9:1]};
                    if (bit_idx <= 4'd1) begin
                        byte_sending <= 1'b0;
                    end else begin
                        bit_idx <= bit_idx - 1'b1;
                    end
                end else begin
                    baud_cnt <= baud_cnt + 1'b1;
                end
            end else begin
                uart_tx <= 1'b1; // 空闲态保持高电平
            end
        end
    end

endmodule
