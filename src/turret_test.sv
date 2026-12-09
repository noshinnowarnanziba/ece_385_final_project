`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// turret_test.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// Manual test patterns for each turret part, no camera involved.
//   en_tilt  : tilt servo sweeps slowly MIN -> MAX -> MIN (about 4 s each way)
//              off = parked at centre (1500 us)
//   en_pan   : pan servo, same sweep;   off = parked at centre
//   en_push  : pusher strokes forward/back every 0.6 s;  off = held back (REST)
//   en_fly   : flywheel MOSFET on at FLY_DUTY % (1 kHz PWM);  off = stopped
//   en_cycle : the REAL fire sequence of turret_ctrl, repeated forever:
//              SPIN 1 s (flywheel) -> FIRE 0.7 s = 1 push (flywheel + pusher
//              350 ms strokes) -> RELOAD 3 s (all off, pusher back) -> again
//              Overrides en_push / en_fly while on.
// Pulse widths / duty / timing match turret_ctrl so the test shows what the
// real turret will do.
//------------------------------------------------------------------------------
module turret_test #(
    parameter int SRV_MIN  = 110_000,   // 1100 us
    parameter int SRV_MID  = 150_000,   // 1500 us
    parameter int SRV_MAX  = 190_000,   // 1900 us
    parameter int STEP     = 400,       // per 20 ms frame -> 200 frames = 4 s per sweep
    parameter int T_STROKE = 60_000_000,// 0.6 s per half stroke (slow, easy to watch)
    parameter int T_PUSH   = 35_000_000,// 350 ms per half stroke (same as turret_ctrl)
    parameter int T_SPIN   = 100_000_000,// 1 s (same as turret_ctrl)
    parameter int T_FIRE   = 70_000_000,// 0.7 s = 1 push
    parameter int T_COOL   = 300_000_000,// 3 s
    parameter int FLY_DUTY = 100        // percent (full power)
)(
    input  logic clk,                   // 100 MHz
    input  logic en_tilt,
    input  logic en_pan,
    input  logic en_push,
    input  logic en_fly,
    input  logic en_cycle,
    input  logic [17:0] rest_w,         // pusher back position  (10 ns ticks)
    input  logic [17:0] fire_w,         // pusher forward position
    output logic tilt_pwm,
    output logic pan_pwm,
    output logic push_pwm,
    output logic fly_on,
    output logic cyc_firing,            // for an LED: 1 during SPIN/FIRE
    output logic cyc_reload,            // for an LED: 1 during RELOAD
    output logic cyc_push               // 1 while the cycle wants the pusher forward
);
    localparam int PERIOD  = 2_000_000; // 20 ms servo frame
    localparam int PWM_PER = 100_000;   // 1 kHz flywheel PWM

    logic [20:0] cnt    = '0;
    logic [16:0] pc     = '0;
    logic [25:0] st     = '0;
    logic [17:0] tilt_w = SRV_MID, pan_w = SRV_MID;
    logic        tilt_up = 1'b1, pan_up = 1'b1;
    logic        pushing = 1'b0;

    typedef enum logic [1:0] {C_IDLE, C_SPIN, C_FIRE, C_COOL} cyc_t;
    cyc_t        cs = C_IDLE;
    logic [28:0] ct = '0;
    logic [25:0] cp = '0;
    logic        c_push = 1'b0;

    always_ff @(posedge clk) begin
        cnt <= (cnt == PERIOD - 1)  ? '0 : cnt + 1;
        pc  <= (pc  == PWM_PER - 1) ? '0 : pc + 1;

        // sweeps: one step per servo frame
        if (cnt == PERIOD - 1) begin
            if (!en_tilt) begin
                tilt_w <= SRV_MID;
            end else if (tilt_up) begin
                if (tilt_w + STEP >= SRV_MAX) begin tilt_w <= SRV_MAX; tilt_up <= 1'b0; end
                else                                tilt_w <= tilt_w + STEP;
            end else begin
                if (tilt_w <= SRV_MIN + STEP) begin tilt_w <= SRV_MIN; tilt_up <= 1'b1; end
                else                                tilt_w <= tilt_w - STEP;
            end

            if (!en_pan) begin
                pan_w <= SRV_MID;
            end else if (pan_up) begin
                if (pan_w + STEP >= SRV_MAX) begin pan_w <= SRV_MAX; pan_up <= 1'b0; end
                else                               pan_w <= pan_w + STEP;
            end else begin
                if (pan_w <= SRV_MIN + STEP) begin pan_w <= SRV_MIN; pan_up <= 1'b1; end
                else                               pan_w <= pan_w - STEP;
            end
        end

        // pusher strokes (slow, manual)
        if (!en_push) begin
            pushing <= 1'b0;
            st      <= '0;
        end else if (st == T_STROKE - 1) begin
            pushing <= ~pushing;
            st      <= '0;
        end else begin
            st <= st + 1;
        end

        // real fire cycle, repeated
        if (!en_cycle) begin
            cs     <= C_IDLE;
            c_push <= 1'b0;
        end else begin
            case (cs)
                C_IDLE: begin cs <= C_SPIN; ct <= T_SPIN; end
                C_SPIN: if (ct == 0) begin
                            cs <= C_FIRE; ct <= T_FIRE;
                            c_push <= 1'b1; cp <= T_PUSH;
                        end else ct <= ct - 1;
                C_FIRE: begin
                            if (cp == 0) begin c_push <= ~c_push; cp <= T_PUSH; end
                            else cp <= cp - 1;
                            if (ct == 0) begin
                                cs <= C_COOL; ct <= T_COOL; c_push <= 1'b0;
                            end else ct <= ct - 1;
                        end
                C_COOL: if (ct == 0) cs <= C_IDLE;
                        else ct <= ct - 1;
            endcase
        end

        tilt_pwm <= (cnt < tilt_w);
        pan_pwm  <= (cnt < pan_w);
        push_pwm <= (cnt < ((en_cycle ? c_push : pushing) ? fire_w : rest_w));
        fly_on   <= (en_cycle ? (cs == C_SPIN || cs == C_FIRE) : en_fly)
                    && (pc < (PWM_PER / 100) * FLY_DUTY);
    end

    assign cyc_firing = en_cycle && (cs == C_SPIN || cs == C_FIRE);
    assign cyc_reload = en_cycle && (cs == C_COOL);
    assign cyc_push   = en_cycle && c_push;
endmodule
