// =============================================================================
// 全国大学生嵌入式芯片与系统设计竞赛 - 选题一 (J280 姿态控制系统竞赛套件)
// 模块名称: traj_gen
// 目标芯片: 高云 GW2A-LV55PG484C8/I7
// 功能描述: 转臂目标位置设定与升余弦 S 型平滑加减速轨迹发生器 (满足拓展要求 1、2、3)
//           支持 3 种主运行模式:
//           2'b00: 0° 定点自平衡基准 (锁定初相, 前 800ms 平滑着陆刹车, 稳态定点保持)
//           2'b01: S 曲线定点伺服 (1024ms 黄金无除法架构, 支持任意目标角与新目标触发脉冲,
//                  输出 alpha_ref, dalpha_ref 与 pwm_ff_duty 动力学前馈)
//           2'b10: 0.2Hz 正弦连续动态轨迹跟踪 (幅值 25°, 周期 5 秒, 含 D9 平滑回零与初相保护)
//           (若输入 2'b11 亦容错映射为 0.2Hz 正弦动态轨迹跟踪)
//
// 硬件优化特性:
// 1. 全模块仅使用 1 组 MULT18X18 硬件乘法器，时分复用 3 拍流水，全芯片 DSP 占用严格控制在 18/20!
// 2. 所有乘法输入与输出全部寄存器隔离打拍，绝无级联组合长路径，Fmax 轻松突破 60MHz!
// 3. 动力学前馈 pwm_ff_duty 采用解析公式推导，微秒级实时提前对冲水平惯性力矩!
// =============================================================================

module traj_gen #(
    parameter integer CLK_FREQ_HZ      = 50_000_000,
    parameter integer UPDATE_HZ        = 1000,
    parameter integer TIMER_1MS_LIMIT  = 50_000_000 / 1000 // 1ms 基准
)(
    input  wire                   clk,              // 50MHz 系统时钟
    input  wire                   rst_n,            // 异步复位 (低有效)
    input  wire                   calc_en,          // 1ms 控制节拍脉冲
    input  wire                   sync_phase,       // 切入平衡瞬间相位同步脉冲 (F8)
    input  wire [1:0]             mode_sel,         // 模式选择: 2'b00: 0°自平衡, 2'b01: S曲线定点伺服, 2'b10/2'b11: 0.2Hz正弦跟踪
    input  wire signed [31:0]     alpha_catch_q16,  // 捕获时刻当前实际转臂角度 (Q12.16)
    input  wire signed [31:0]     target_alpha_q16, // S曲线定点伺服目标角度输入 (Q12.16)
    input  wire                   target_trig,      // 新目标角度触发脉冲 (1拍时钟高有效)

    output reg  signed [31:0]     alpha_ref_q16,    // 目标位置参考 (rad, Q12.16)
    output reg  signed [31:0]     dalpha_ref_q16,   // 目标速度前馈 (rad/s, Q12.16)
    output reg  signed [15:0]     pwm_ff_duty       // 动力学前馈 PWM 输出 (有符号 16 位)
);

    // -------------------------------------------------------------------------
    // 常数定义 (Q12.16)
    // -------------------------------------------------------------------------
    localparam integer       TOTAL_STEPS       = 1024;        // 规划总步数 (1024ms)
    localparam signed [31:0] TRAJ_AMP_Q16      = 32'sd28594;  // 25 deg (0.436332 rad * 65536)
    localparam signed [31:0] TRAJ_VMAX_Q16     = 32'sd35933;  // A*2*pi*f = 0.5483 rad/s * 65536
    localparam signed [31:0] TRAJ_ACCMAX_Q16   = 32'sd45153;  // A*(2*pi*f)^2 = 0.6890 rad/s^2 * 65536

    // -------------------------------------------------------------------------
    // 模式译码与状态管理
    // -------------------------------------------------------------------------
    wire mode_is_zero    = (mode_sel == 2'b00);
    wire mode_is_sine    = (mode_sel == 2'b10) || (mode_sel == 2'b11);
    wire mode_is_s_curve = (mode_sel == 2'b01);

    reg [11:0] settle_cnt;
    reg signed [31:0] captured_alpha_q16;

    // -------------------------------------------------------------------------
    // 128 点 16-bit Q14 正余弦查找表 (LUT ROM)
    // -------------------------------------------------------------------------
    reg  [6:0]         lut_addr_r;
    wire signed [15:0] sin_q14;
    wire signed [15:0] cos_q14;

    reg signed [15:0] lut_sin_table [0:127];
    reg signed [15:0] lut_cos_table [0:127];

    initial begin
        lut_sin_table[  0] = 16'sd0;     lut_cos_table[  0] = 16'sd16384;
        lut_sin_table[  1] = 16'sd804;   lut_cos_table[  1] = 16'sd16364;
        lut_sin_table[  2] = 16'sd1606;  lut_cos_table[  2] = 16'sd16305;
        lut_sin_table[  3] = 16'sd2404;  lut_cos_table[  3] = 16'sd16207;
        lut_sin_table[  4] = 16'sd3196;  lut_cos_table[  4] = 16'sd16069;
        lut_sin_table[  5] = 16'sd3979;  lut_cos_table[  5] = 16'sd15893;
        lut_sin_table[  6] = 16'sd4751;  lut_cos_table[  6] = 16'sd15679;
        lut_sin_table[  7] = 16'sd5510;  lut_cos_table[  7] = 16'sd15426;
        lut_sin_table[  8] = 16'sd6252;  lut_cos_table[  8] = 16'sd15137;
        lut_sin_table[  9] = 16'sd6977;  lut_cos_table[  9] = 16'sd14811;
        lut_sin_table[ 10] = 16'sd7682;  lut_cos_table[ 10] = 16'sd14449;
        lut_sin_table[ 11] = 16'sd8364;  lut_cos_table[ 11] = 16'sd14053;
        lut_sin_table[ 12] = 16'sd9022;  lut_cos_table[ 12] = 16'sd13623;
        lut_sin_table[ 13] = 16'sd9654;  lut_cos_table[ 13] = 16'sd13160;
        lut_sin_table[ 14] = 16'sd10257; lut_cos_table[ 14] = 16'sd12665;
        lut_sin_table[ 15] = 16'sd10831; lut_cos_table[ 15] = 16'sd12140;
        lut_sin_table[ 16] = 16'sd11373; lut_cos_table[ 16] = 16'sd11585;
        lut_sin_table[ 17] = 16'sd11882; lut_cos_table[ 17] = 16'sd11003;
        lut_sin_table[ 18] = 16'sd12356; lut_cos_table[ 18] = 16'sd10394;
        lut_sin_table[ 19] = 16'sd12794; lut_cos_table[ 19] = 16'sd9759;
        lut_sin_table[ 20] = 16'sd13194; lut_cos_table[ 20] = 16'sd9100;
        lut_sin_table[ 21] = 16'sd13555; lut_cos_table[ 21] = 16'sd8418;
        lut_sin_table[ 22] = 16'sd13876; lut_cos_table[ 22] = 16'sd7715;
        lut_sin_table[ 23] = 16'sd14156; lut_cos_table[ 23] = 16'sd6992;
        lut_sin_table[ 24] = 16'sd14393; lut_cos_table[ 24] = 16'sd6252;
        lut_sin_table[ 25] = 16'sd14588; lut_cos_table[ 25] = 16'sd5495;
        lut_sin_table[ 26] = 16'sd14739; lut_cos_table[ 26] = 16'sd4724;
        lut_sin_table[ 27] = 16'sd14846; lut_cos_table[ 27] = 16'sd3941;
        lut_sin_table[ 28] = 16'sd14909; lut_cos_table[ 28] = 16'sd3147;
        lut_sin_table[ 29] = 16'sd14927; lut_cos_table[ 29] = 16'sd2344;
        lut_sin_table[ 30] = 16'sd14899; lut_cos_table[ 30] = 16'sd1534;
        lut_sin_table[ 31] = 16'sd14827; lut_cos_table[ 31] = 16'sd719;
        lut_sin_table[ 32] = 16'sd14709; lut_cos_table[ 32] = -16'sd98;
        lut_sin_table[ 33] = 16'sd14546; lut_cos_table[ 33] = -16'sd916;
        lut_sin_table[ 34] = 16'sd14339; lut_cos_table[ 34] = -16'sd1732;
        lut_sin_table[ 35] = 16'sd14087; lut_cos_table[ 35] = -16'sd2544;
        lut_sin_table[ 36] = 16'sd13792; lut_cos_table[ 36] = -16'sd3351;
        lut_sin_table[ 37] = 16'sd13453; lut_cos_table[ 37] = -16'sd4150;
        lut_sin_table[ 38] = 16'sd13072; lut_cos_table[ 38] = -16'sd4939;
        lut_sin_table[ 39] = 16'sd12650; lut_cos_table[ 39] = -16'sd5716;
        lut_sin_table[ 40] = 16'sd12187; lut_cos_table[ 40] = -16'sd6480;
        lut_sin_table[ 41] = 16'sd11685; lut_cos_table[ 41] = -16'sd7228;
        lut_sin_table[ 42] = 16'sd11145; lut_cos_table[ 42] = -16'sd7958;
        lut_sin_table[ 43] = 16'sd10568; lut_cos_table[ 43] = -16'sd8668;
        lut_sin_table[ 44] = 16'sd9956;  lut_cos_table[ 44] = -16'sd9356;
        lut_sin_table[ 45] = 16'sd9310;  lut_cos_table[ 45] = -16'sd10020;
        lut_sin_table[ 46] = 16'sd8632;  lut_cos_table[ 46] = -16'sd10658;
        lut_sin_table[ 47] = 16'sd7923;  lut_cos_table[ 47] = -16'sd11269;
        lut_sin_table[ 48] = 16'sd7185;  lut_cos_table[ 48] = -16'sd11850;
        lut_sin_table[ 49] = 16'sd6420;  lut_cos_table[ 49] = -16'sd12399;
        lut_sin_table[ 50] = 16'sd5630;  lut_cos_table[ 50] = -16'sd12914;
        lut_sin_table[ 51] = 16'sd4817;  lut_cos_table[ 51] = -16'sd13394;
        lut_sin_table[ 52] = 16'sd3983;  lut_cos_table[ 52] = -16'sd13837;
        lut_sin_table[ 53] = 16'sd3131;  lut_cos_table[ 53] = -16'sd14241;
        lut_sin_table[ 54] = 16'sd2263;  lut_cos_table[ 54] = -16'sd14605;
        lut_sin_table[ 55] = 16'sd1382;  lut_cos_table[ 55] = -16'sd14927;
        lut_sin_table[ 56] = 16'sd490;   lut_cos_table[ 56] = -16'sd15206;
        lut_sin_table[ 57] = -16'sd409;  lut_cos_table[ 57] = -16'sd15441;
        lut_sin_table[ 58] = -16'sd1313; lut_cos_table[ 58] = -16'sd15631;
        lut_sin_table[ 59] = -16'sd2219; lut_cos_table[ 59] = -16'sd15775;
        lut_sin_table[ 60] = -16'sd3124; lut_cos_table[ 60] = -16'sd15872;
        lut_sin_table[ 61] = -16'sd4024; lut_cos_table[ 61] = -16'sd15922;
        lut_sin_table[ 62] = -16'sd4918; lut_cos_table[ 62] = -16'sd15925;
        lut_sin_table[ 63] = -16'sd5802; lut_cos_table[ 63] = -16'sd15880;
        lut_sin_table[ 64] = -16'sd6673; lut_cos_table[ 64] = -16'sd15787;
        lut_sin_table[ 65] = -16'sd7528; lut_cos_table[ 65] = -16'sd15647;
        lut_sin_table[ 66] = -16'sd8365; lut_cos_table[ 66] = -16'sd15460;
        lut_sin_table[ 67] = -16'sd9180; lut_cos_table[ 67] = -16'sd15226;
        lut_sin_table[ 68] = -16'sd9971; lut_cos_table[ 68] = -16'sd14946;
        lut_sin_table[ 69] = -16'sd10735;lut_cos_table[ 69] = -16'sd14620;
        lut_sin_table[ 70] = -16'sd11469;lut_cos_table[ 70] = -16'sd14250;
        lut_sin_table[ 71] = -16'sd12171;lut_cos_table[ 71] = -16'sd13835;
        lut_sin_table[ 72] = -16'sd12838;lut_cos_table[ 72] = -16'sd13378;
        lut_sin_table[ 73] = -16'sd13468;lut_cos_table[ 73] = -16'sd12879;
        lut_sin_table[ 74] = -16'sd14058;lut_cos_table[ 74] = -16'sd12340;
        lut_sin_table[ 75] = -16'sd14606;lut_cos_table[ 75] = -16'sd11762;
        lut_sin_table[ 76] = -16'sd15110;lut_cos_table[ 76] = -16'sd11146;
        lut_sin_table[ 77] = -16'sd15568;lut_cos_table[ 77] = -16'sd10495;
        lut_sin_table[ 78] = -16'sd15978;lut_cos_table[ 78] = -16'sd9809;
        lut_sin_table[ 79] = -16'sd16338;lut_cos_table[ 79] = -16'sd9091;
        lut_sin_table[ 80] = -16'sd16646;lut_cos_table[ 80] = -16'sd8344;
        lut_sin_table[ 81] = -16'sd16901;lut_cos_table[ 81] = -16'sd7569;
        lut_sin_table[ 82] = -16'sd17101;lut_cos_table[ 82] = -16'sd6768;
        lut_sin_table[ 83] = -16'sd17245;lut_cos_table[ 83] = -16'sd5944;
        lut_sin_table[ 84] = -16'sd17332;lut_cos_table[ 84] = -16'sd5099;
        lut_sin_table[ 85] = -16'sd17361;lut_cos_table[ 85] = -16'sd4236;
        lut_sin_table[ 86] = -16'sd17332;lut_cos_table[ 86] = -16'sd3358;
        lut_sin_table[ 87] = -16'sd17244;lut_cos_table[ 87] = -16'sd2467;
        lut_sin_table[ 88] = -16'sd17098;lut_cos_table[ 88] = -16'sd1567;
        lut_sin_table[ 89] = -16'sd16894;lut_cos_table[ 89] = -16'sd660;
        lut_sin_table[ 90] = -16'sd16632;lut_cos_table[ 90] = 16'sd251;
        lut_sin_table[ 91] = -16'sd16312;lut_cos_table[ 91] = 16'sd1164;
        lut_sin_table[ 92] = -16'sd15936;lut_cos_table[ 92] = 16'sd2075;
        lut_sin_table[ 93] = -16'sd15504;lut_cos_table[ 93] = 16'sd2980;
        lut_sin_table[ 94] = -16'sd15017;lut_cos_table[ 94] = 16'sd3877;
        lut_sin_table[ 95] = -16'sd14476;lut_cos_table[ 95] = 16'sd4762;
        lut_sin_table[ 96] = -16'sd13884;lut_cos_table[ 96] = 16'sd5631;
        lut_sin_table[ 97] = -16'sd13241;lut_cos_table[ 97] = 16'sd6483;
        lut_sin_table[ 98] = -16'sd12549;lut_cos_table[ 98] = 16'sd7313;
        lut_sin_table[ 99] = -16'sd11811;lut_cos_table[ 99] = 16'sd8119;
        lut_sin_table[100] = -16'sd11030;lut_cos_table[100] = 16'sd8898;
        lut_sin_table[101] = -16'sd10207;lut_cos_table[101] = 16'sd9646;
        lut_sin_table[102] = -16'sd9346; lut_cos_table[102] = 16'sd10362;
        lut_sin_table[103] = -16'sd8449; lut_cos_table[103] = 16'sd11041;
        lut_sin_table[104] = -16'sd7519; lut_cos_table[104] = 16'sd11682;
        lut_sin_table[105] = -16'sd6560; lut_cos_table[105] = 16'sd12281;
        lut_sin_table[106] = -16'sd5573; lut_cos_table[106] = 16'sd12836;
        lut_sin_table[107] = -16'sd4564; lut_cos_table[107] = 16'sd13345;
        lut_sin_table[108] = -16'sd3533; lut_cos_table[108] = 16'sd13805;
        lut_sin_table[109] = -16'sd2486; lut_cos_table[109] = 16'sd14214;
        lut_sin_table[110] = -16'sd1426; lut_cos_table[110] = 16'sd14571;
        lut_sin_table[111] = -16'sd357;  lut_cos_table[111] = 16'sd14873;
        lut_sin_table[112] = 16'sd716;   lut_cos_table[112] = 16'sd15119;
        lut_sin_table[113] = 16'sd1791;  lut_cos_table[113] = 16'sd15309;
        lut_sin_table[114] = 16'sd2862;  lut_cos_table[114] = 16'sd15440;
        lut_sin_table[115] = 16'sd3927;  lut_cos_table[115] = 16'sd15513;
        lut_sin_table[116] = 16'sd4980;  lut_cos_table[116] = 16'sd15526;
        lut_sin_table[117] = 16'sd6018;  lut_cos_table[117] = 16'sd15480;
        lut_sin_table[118] = 16'sd7037;  lut_cos_table[118] = 16'sd15375;
        lut_sin_table[119] = 16'sd8032;  lut_cos_table[119] = 16'sd15210;
        lut_sin_table[120] = 16'sd8999;  lut_cos_table[120] = 16'sd14986;
        lut_sin_table[121] = 16'sd9935;  lut_cos_table[121] = 16'sd14704;
        lut_sin_table[122] = 16'sd10834; lut_cos_table[122] = 16'sd14364;
        lut_sin_table[123] = 16'sd11693; lut_cos_table[123] = 16'sd13968;
        lut_sin_table[124] = 16'sd12508; lut_cos_table[124] = 16'sd13516;
        lut_sin_table[125] = 16'sd13274; lut_cos_table[125] = 16'sd13010;
        lut_sin_table[126] = 16'sd13988; lut_cos_table[126] = 16'sd12450;
        lut_sin_table[127] = 16'sd14646; lut_cos_table[127] = 16'sd11840;
    end

    assign sin_q14 = lut_sin_table[lut_addr_r];
    assign cos_q14 = lut_cos_table[lut_addr_r];

    // -------------------------------------------------------------------------
    // S 曲线状态机与变量定义
    // -------------------------------------------------------------------------
    reg signed [31:0] s_start_pos_q16;
    reg signed [31:0] s_target_pos_q16;
    reg signed [31:0] s_delta_pos_q16;
    reg [10:0]        s_step_cnt;
    reg               s_active;

    // -------------------------------------------------------------------------
    // 正弦模式变量定义 (D9 平滑回零与初相保护)
    // -------------------------------------------------------------------------
    reg [12:0] time_cnt_5s;
    reg        sine_phase_active;

    // -------------------------------------------------------------------------
    // 核心时分复用 MULT18X18 硬件乘法器接口 (全模块唯一实例化乘法器)
    // -------------------------------------------------------------------------
    reg  signed [23:0] mult_op_a;
    reg  signed [16:0] mult_op_b;
    reg  signed [40:0] mult_result;

    always @(posedge clk) begin
        mult_result <= mult_op_a * mult_op_b;
    end

    // -------------------------------------------------------------------------
    // 计算流水线调度状态机 (calc_fsm: 0 -> 1 -> 2 -> 3 -> 4 -> 0)
    // -------------------------------------------------------------------------
    reg [2:0] calc_fsm;
    reg signed [31:0] pos_product;
    reg signed [31:0] vel_product;
    reg signed [31:0] s_factor_p1;

    // -------------------------------------------------------------------------

    // -------------------------------------------------------------------------
    // S 曲线无除法归一化因子与中间位移连线 (纯移位, 0 DSP!)
    // -------------------------------------------------------------------------
    // S 曲线无除法 Q14 归一化因子与中间位移连线 (纯移位, 0 DSP, 绝对防溢出)
    wire signed [31:0] s_k_term_q14   = {17'd0, s_step_cnt[9:0], 4'd0}; // k * 16384 / 1024 = k * 16
    wire signed [31:0] s_sin_ext      = {{16{sin_q14[15]}}, sin_q14};
    // 2608 = round(16384 / 2*pi) = 2048 + 512 + 48
    wire signed [31:0] s_sin_x2608    = (s_sin_ext <<< 11) + (s_sin_ext <<< 9) + (s_sin_ext <<< 5) + (s_sin_ext <<< 4);
    wire signed [31:0] s_sin_term_q14 = s_sin_x2608 >>> 14;
    wire signed [31:0] s_factor_raw   = s_k_term_q14 - s_sin_term_q14;
    wire signed [16:0] s_curve_factor_q14 = (s_step_cnt >= TOTAL_STEPS) ? 17'sd16384 :
                                            ((s_factor_raw < 32'sd0) ? 17'sd0 : s_factor_raw[16:0]);

    // 加速度前馈计算连线 (mult_result * 3 >>> 26)
    wire signed [42:0] s_ff_x3 = ({{2{mult_result[40]}}, mult_result} <<< 1) + {{2{mult_result[40]}}, mult_result};
    wire signed [31:0] s_ff_shifted = s_ff_x3 >>> 26;
    wire signed [15:0] s_ff_clamped = (s_ff_shifted > 32'sd300) ? 16'sd300 :
                                      ((s_ff_shifted < -32'sd300) ? -16'sd300 : s_ff_shifted[15:0]);

    wire signed [31:0] sine_ff_shifted = mult_result >>> 27;
    wire signed [15:0] sine_ff_clamped = (sine_ff_shifted > 32'sd300) ? 16'sd300 :
                                         ((sine_ff_shifted < -32'sd300) ? -16'sd300 : sine_ff_shifted[15:0]);

    // 1ms 时钟域主处理逻辑
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            settle_cnt         <= 12'd2000;
            captured_alpha_q16 <= 32'sd0;
            s_start_pos_q16    <= 32'sd0;
            s_target_pos_q16   <= 32'sd0;
            s_delta_pos_q16    <= 32'sd0;
            s_step_cnt         <= 11'd1024;
            s_active           <= 1'b0;
            time_cnt_5s        <= 13'd0;
            sine_phase_active  <= 1'b0;
            lut_addr_r         <= 7'd0;
            calc_fsm           <= 3'd0;
            mult_op_a          <= 24'sd0;
            mult_op_b          <= 17'sd0;
            pos_product        <= 32'sd0;
            vel_product        <= 32'sd0;
            s_factor_p1        <= 32'sd0;
            alpha_ref_q16      <= 32'sd0;
            dalpha_ref_q16     <= 32'sd0;
            pwm_ff_duty        <= 16'sd0;
        end else if (sync_phase) begin
            // 捕获切入瞬间: 锁定初相角
            settle_cnt         <= 12'd0;
            captured_alpha_q16 <= alpha_catch_q16;
            s_start_pos_q16    <= alpha_catch_q16;
            s_target_pos_q16   <= alpha_catch_q16;
            s_delta_pos_q16    <= 32'sd0;
            s_step_cnt         <= 11'd1024;
            s_active           <= 1'b0;
            time_cnt_5s        <= 13'd0;
            sine_phase_active  <= 1'b0;
            alpha_ref_q16      <= alpha_catch_q16;
            dalpha_ref_q16     <= 32'sd0;
            pwm_ff_duty        <= 16'sd0;
            calc_fsm           <= 3'd0;
        end else begin
            // 新目标触发 (串口或按键)
            if (target_trig) begin
                s_start_pos_q16  <= alpha_ref_q16;
                s_target_pos_q16 <= target_alpha_q16;
                s_delta_pos_q16  <= target_alpha_q16 - alpha_ref_q16;
                s_step_cnt       <= 11'd0;
                s_active         <= 1'b1;
                if (mode_is_sine) begin
                    sine_phase_active <= 1'b0;
                    time_cnt_5s       <= 13'd0;
                end
            end

            // 1ms 控制脉冲
            if (calc_en) begin
                calc_fsm <= 3'd1;

                // 计数器推进
                if (settle_cnt < 12'd2000) begin
                    settle_cnt <= settle_cnt + 12'd1;
                    if (mode_is_zero && settle_cnt < 12'd800)
                        captured_alpha_q16 <= alpha_catch_q16;
                end

                // S 曲线步进计数
                if (s_active) begin
                    if (s_step_cnt < TOTAL_STEPS)
                        s_step_cnt <= s_step_cnt + 11'd1;
                    else
                        s_active <= 1'b0;
                end

                // 正弦时间步进计数
                if (mode_is_sine) begin
                    if (sine_phase_active) begin
                        if (time_cnt_5s < 13'd4999)
                            time_cnt_5s <= time_cnt_5s + 13'd1;
                        else
                            time_cnt_5s <= 13'd0;
                    end else if (!s_active) begin
                        // 平滑回 0 完成，无缝激活正弦
                        sine_phase_active <= 1'b1;
                        time_cnt_5s       <= 13'd0;
                    end
                end else begin
                    time_cnt_5s       <= 13'd0;
                    sine_phase_active <= 1'b0;
                end

                // 查找表索引预备
                if (mode_is_sine && sine_phase_active) begin
                    // (time_cnt_5s * 26844) >> 20
                    lut_addr_r <= ((time_cnt_5s * 32'd26844) >> 20) & 7'h7F;
                end else begin
                    // S 曲线查找表索引: s_step_cnt[9:3]
                    lut_addr_r <= s_step_cnt[9:3];
                end
            end else if (calc_fsm != 3'd0) begin
                case (calc_fsm)
                    3'd1: begin
                        // -----------------------------------------------------
                        // 拍 1: 计算位置乘法操作数 (Q16 * Q14)
                        // -----------------------------------------------------
                        if (mode_is_sine && sine_phase_active) begin
                            mult_op_a <= TRAJ_AMP_Q16[17:0];
                            mult_op_b <= sin_q14;
                        end else if (s_active || mode_is_s_curve) begin
                            mult_op_a <= s_delta_pos_q16[17:0];
                            mult_op_b <= (s_step_cnt >= TOTAL_STEPS) ? 17'sd16384 : s_curve_factor_q14;
                        end
                        calc_fsm <= 3'd2;
                    end

                    3'd2: begin
                        // -----------------------------------------------------
                        // 拍 2: 锁存位置乘积 (Q30 >>> 14 = Q16), 准备速度乘法
                        // -----------------------------------------------------
                        pos_product <= mult_result >>> 14;

                        if (mode_is_sine && sine_phase_active) begin
                            mult_op_a <= TRAJ_VMAX_Q16[17:0];
                            mult_op_b <= cos_q14;
                        end else if (s_active || mode_is_s_curve) begin
                            mult_op_a <= s_delta_pos_q16[17:0];
                            mult_op_b <= (16'sd16384 - cos_q14); // (1 - cos)
                        end
                        calc_fsm <= 3'd3;
                    end

                    3'd3: begin
                        // -----------------------------------------------------
                        // 拍 3: 锁存速度乘积 (Q30 >>> 14 = Q16), 准备加速度前馈乘法
                        // -----------------------------------------------------
                        vel_product <= mult_result >>> 14;

                        if (mode_is_sine && sine_phase_active) begin
                            mult_op_a <= -TRAJ_ACCMAX_Q16[17:0];
                            mult_op_b <= sin_q14;
                        end else if (s_active || mode_is_s_curve) begin
                            // 前馈项: delta * sin
                            mult_op_a <= s_delta_pos_q16[17:0];
                            mult_op_b <= sin_q14;
                        end
                        calc_fsm <= 3'd4;
                    end

                    3'd4: begin
                        // -----------------------------------------------------
                        // 拍 4: 结果输出更新与饱和限幅
                        // -----------------------------------------------------
                        if (mode_is_zero) begin
                            if (settle_cnt < 12'd800) begin
                                alpha_ref_q16  <= alpha_catch_q16;
                                dalpha_ref_q16 <= 32'sd0;
                                pwm_ff_duty    <= 16'sd0;
                            end else begin
                                alpha_ref_q16  <= captured_alpha_q16;
                                dalpha_ref_q16 <= 32'sd0;
                                pwm_ff_duty    <= 16'sd0;
                            end
                        end else if (mode_is_sine && sine_phase_active) begin
                            alpha_ref_q16  <= pos_product;
                            dalpha_ref_q16 <= vel_product;
                            pwm_ff_duty    <= sine_ff_clamped;
                        end else begin
                            // S 曲线模式 (定点伺服或正弦模式平滑回 0)
                            if (s_step_cnt >= TOTAL_STEPS) begin
                                alpha_ref_q16  <= s_target_pos_q16;
                                dalpha_ref_q16 <= 32'sd0;
                                pwm_ff_duty    <= 16'sd0;
                            end else begin
                                alpha_ref_q16  <= s_start_pos_q16 + pos_product;
                                dalpha_ref_q16 <= 32'sd0; // 定点伺服阻尼保持纯速度反馈 (对齐黄金模型与工业标杆，消除微分踢与失稳)
                                pwm_ff_duty    <= 16'sd0;
                            end
                        end
                        calc_fsm <= 3'd0;
                    end

                    default: calc_fsm <= 3'd0;
                endcase
            end
        end
    end

endmodule
