`timescale 1ns/1ps
// Digital-path checks only; this is not a model of mechanical stability.
module mode2_friction_tb;
    reg clk=0; always #10 clk=~clk;
    reg rst_n=0, sample=0, motor=1;
    reg [1:0] mode=2, fsm=0;
    reg signed [31:0] arm_error=0, pole_error=0, fast_speed=0, servo_speed=0;
    reg signed [15:0] raw_pwm=40;
    integer i;
    j280_hw_top dut(.clk_50m(clk), .rst_n(rst_n), .key_sw(4'b1111),
        .adc_data_in(10'd799), .enc_a(1'b0), .enc_b(1'b0), .uart_rx(1'b1));

    task settle;
        begin repeat(32) @(negedge clk); end
    endtask
    task tick;
        begin @(negedge clk); sample=1; @(negedge clk); sample=0; settle; end
    endtask
    task expect_pwm(input signed [15:0] expected);
        begin
            settle;
            if (dut.active_motor_pwm !== expected)
                $fatal(1,"PWM got=%0d expected=%0d mode=%0d raw=%0d weight=%0d",
                    dut.active_motor_pwm,expected,mode,raw_pwm,dut.mode2_fric_effective_weight);
        end
    endtask

    initial begin
        force dut.traj_mode=mode;
        force dut.fsm_state=fsm;
        force dut.motor_en_latch=motor;
        force dut.sample_done=sample;
        force dut.srv_decel_active=1'b1;
        force dut.srv_position_error_r=arm_error;
        force dut.theta_err_q16=pole_error;
        force dut.dtheta_q16=fast_speed;
        force dut.dtheta_servo_q16=servo_speed;
        force dut.final_pwm_duty=raw_pwm;
        // First exercise the existing magnitude taper independently of its
        // new time-domain reversal allowance.
        force dut.mode2_fric_reversal_allowance=6'd46;
        repeat(6) @(negedge clk); rst_n=1; settle;

        // Full compensation on entry; it fades by at most 4/256 per tick.
        fsm=2; settle; expect_pwm(86);
        tick;
        if (dut.mode2_fric_weight_r !== 9'd252) $fatal(1,"Incorrect fade step");
        expect_pwm(85);

        repeat(31) tick;
        if (dut.mode2_fric_weight_r !== 9'd128) $fatal(1,"Incorrect halfway fade");
        expect_pwm(63);
        repeat(32) tick;
        if (dut.mode2_fric_weight_r !== 9'd0) $fatal(1,"Quiet factor did not reach zero");
        expect_pwm(40);

        // Only the compensation fades; the signed raw LQR output remains.
        raw_pwm=-40; expect_pwm(-40);
        raw_pwm=20; expect_pwm(20);
        raw_pwm=-20; expect_pwm(-20);
        raw_pwm=1000; expect_pwm(1000);
        raw_pwm=-1000; expect_pwm(-1000);
        raw_pwm=40;

        // Symmetric normalized error: 5deg is approximately half; 10deg full.
        arm_error=1487; expect_pwm(63);
        arm_error=-1487; expect_pwm(63);
        raw_pwm=-40; expect_pwm(-63);
        raw_pwm=20; expect_pwm(29);
        raw_pwm=-20; expect_pwm(-29);
        raw_pwm=40; arm_error=2974; expect_pwm(86);
        arm_error=-2974; expect_pwm(86);
        arm_error=0; settle;

        // Pole angle and either measured pole-speed path override a small arm error.
        pole_error=1716; expect_pwm(63);
        pole_error=-1716; expect_pwm(63);
        pole_error=3431; expect_pwm(86);
        pole_error=-3431; expect_pwm(86);
        pole_error=0; fast_speed=32768; expect_pwm(63);
        fast_speed=-32768; expect_pwm(63);
        fast_speed=65536; expect_pwm(86);
        fast_speed=-65536; expect_pwm(86);
        fast_speed=0; servo_speed=65536; expect_pwm(86);
        servo_speed=-65536; expect_pwm(86);
        servo_speed=0; settle;
        arm_error=2974;
        for (i=-1000; i<=1000; i=i+25) begin
            raw_pwm=i; settle;
            if (dut.active_motor_pwm !== dut.pwm_comp_clamped)
                $fatal(1,"Full-weight Mode2 differs from original PWM at %0d",i);
        end
        arm_error=0; raw_pwm=40; settle;
        $display("PASS bidirectional Mode2 taper, thresholds, raw feedback and saturation");

        // A threshold restores full output without waiting for a 1ms tick.
        pole_error=3431; expect_pwm(86);
        tick;
        if (dut.mode2_fric_weight_r !== 9'd256) $fatal(1,"Disturbance not retained");
        pole_error=0; settle; tick;
        if (dut.mode2_fric_weight_r !== 9'd252) $fatal(1,"Recovery fade was not gradual");
        expect_pwm(85);

        // The whole LQR command remains instantaneous on reversal; only the
        // extra friction resets and rises by 2 PWM per stable-direction tick.
        release dut.mode2_fric_reversal_allowance;
        arm_error=2974; raw_pwm=-100; settle;
        if(dut.mode2_fric_reversal_allowance !== 0) $fatal(1,"Reversal allowance not reset");
        expect_pwm(-100);
        tick; expect_pwm(-102);
        repeat(22) tick; expect_pwm(-146);
        raw_pwm=100; settle; expect_pwm(100);
        tick; expect_pwm(102);
        raw_pwm=1000; settle; expect_pwm(1000);
        raw_pwm=0; settle;
        if(dut.mode2_fric_reversal_allowance !== 0) $fatal(1,"Quiet command retained breakaway addition");
        raw_pwm=-100; settle; expect_pwm(-100);
        tick; expect_pwm(-102);
        $display("PASS no opposite-sign residue and bounded friction re-entry on reversal");

        // The Mode 0/1/3 PWM path remains the original compensation.
        raw_pwm=40;
        mode=0; expect_pwm(86);
        for (i=-40; i<=40; i=i+1) begin
            raw_pwm=i; settle;
            if (dut.active_motor_pwm !== dut.pwm_comp_clamped) $fatal(1,"Mode0 PWM changed at %0d",i);
        end
        raw_pwm=40; mode=1; expect_pwm(86);
        for (i=-40; i<=40; i=i+1) begin
            raw_pwm=i; settle;
            if (dut.active_motor_pwm !== dut.pwm_comp_clamped) $fatal(1,"Mode1 PWM changed at %0d",i);
        end
        raw_pwm=40; mode=3; expect_pwm(86);
        for (i=-40; i<=40; i=i+1) begin
            raw_pwm=i; settle;
            if (dut.active_motor_pwm !== dut.pwm_comp_clamped) $fatal(1,"Mode3 PWM changed at %0d",i);
        end
        raw_pwm=40;
        mode=2; fsm=0; expect_pwm(40);
        $display("PASS bounded friction fade and Mode0/1/3 isolation");
        $finish;
    end
    initial begin #10000000; $fatal(1,"Timeout"); end
endmodule
