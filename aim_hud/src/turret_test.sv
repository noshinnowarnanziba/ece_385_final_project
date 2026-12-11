`timescale 1ns / 1ps
module turret_test #(
    parameter int SRV_MIN  = 110_000,
    parameter int SRV_MID  = 150_000,
    parameter int SRV_MAX  = 190_000,
    parameter int STEP     = 400,
    parameter int T_STROKE = 60_000_000,
    parameter int T_PUSH   = 35_000_000,
    parameter int T_SPIN   = 100_000_000,
    parameter int T_FIRE   = 70_000_000,
    parameter int T_COOL   = 300_000_000,
    parameter int FLY_DUTY = 100
)(
    input  logic clk,
    input  logic en_tilt,
    input  logic en_pan,
    input  logic en_push,
    input  logic en_fly,
    input  logic en_cycle,
    input  logic [17:0] rest_w,
    input  logic [17:0] fire_w,
    output logic tilt_pwm,
    output logic pan_pwm,
    output logic push_pwm,
    output logic fly_on,
    output logic cyc_firing,
    output logic cyc_reload,
    output logic cyc_push
);
    localparam int PERIOD  = 2_000_000;
    localparam int PWM_PER = 100_000;

    logic [20:0] servo_count    = '0;
    logic [16:0] pwm_count     = '0;
    logic [25:0] stroke_timer     = '0;
    logic [17:0] tilt_width = SRV_MID, pan_width = SRV_MID;
    logic        tilt_up = 1'b1, pan_up = 1'b1;
    logic        pushing = 1'b0;

    typedef enum logic [1:0] {C_IDLE, C_SPIN, C_FIRE, C_COOL} cycle_state_t;
    cycle_state_t        cycle_state = C_IDLE;
    logic [28:0] cycle_timer = '0;
    logic [25:0] push_timer = '0;
    logic        cycle_pushing = 1'b0;

    always_ff @(posedge clk) begin
        servo_count <= (servo_count == PERIOD - 1)  ? '0 : servo_count + 1;
        pwm_count  <= (pwm_count  == PWM_PER - 1) ? '0 : pwm_count + 1;

        if (servo_count == PERIOD - 1) begin
            if (!en_tilt) begin
                tilt_width <= SRV_MID;
            end else if (tilt_up) begin
                if (tilt_width + STEP >= SRV_MAX) begin tilt_width <= SRV_MAX; tilt_up <= 1'b0; end
                else                                tilt_width <= tilt_width + STEP;
            end else begin
                if (tilt_width <= SRV_MIN + STEP) begin tilt_width <= SRV_MIN; tilt_up <= 1'b1; end
                else                                tilt_width <= tilt_width - STEP;
            end

            if (!en_pan) begin
                pan_width <= SRV_MID;
            end else if (pan_up) begin
                if (pan_width + STEP >= SRV_MAX) begin pan_width <= SRV_MAX; pan_up <= 1'b0; end
                else                               pan_width <= pan_width + STEP;
            end else begin
                if (pan_width <= SRV_MIN + STEP) begin pan_width <= SRV_MIN; pan_up <= 1'b1; end
                else                               pan_width <= pan_width - STEP;
            end
        end

        if (!en_push) begin
            pushing <= 1'b0;
            stroke_timer      <= '0;
        end else if (stroke_timer == T_STROKE - 1) begin
            pushing <= ~pushing;
            stroke_timer      <= '0;
        end else begin
            stroke_timer <= stroke_timer + 1;
        end

        if (!en_cycle) begin
            cycle_state     <= C_IDLE;
            cycle_pushing <= 1'b0;
        end else begin
            case (cycle_state)
                C_IDLE: begin cycle_state <= C_SPIN; cycle_timer <= T_SPIN; end
                C_SPIN: if (cycle_timer == 0) begin
                            cycle_state <= C_FIRE; cycle_timer <= T_FIRE;
                            cycle_pushing <= 1'b1; push_timer <= T_PUSH;
                        end else cycle_timer <= cycle_timer - 1;
                C_FIRE: begin
                            if (push_timer == 0) begin cycle_pushing <= ~cycle_pushing; push_timer <= T_PUSH; end
                            else push_timer <= push_timer - 1;
                            if (cycle_timer == 0) begin
                                cycle_state <= C_COOL; cycle_timer <= T_COOL; cycle_pushing <= 1'b0;
                            end else cycle_timer <= cycle_timer - 1;
                        end
                C_COOL: if (cycle_timer == 0) cycle_state <= C_IDLE;
                        else cycle_timer <= cycle_timer - 1;
            endcase
        end

        tilt_pwm <= (servo_count < tilt_width);
        pan_pwm  <= (servo_count < pan_width);
        push_pwm <= (servo_count < ((en_cycle ? cycle_pushing : pushing) ? fire_w : rest_w));
        fly_on   <= (en_cycle ? (cycle_state == C_SPIN || cycle_state == C_FIRE) : en_fly)
                    && (pwm_count < (PWM_PER / 100) * FLY_DUTY);
    end

    assign cyc_firing = en_cycle && (cycle_state == C_SPIN || cycle_state == C_FIRE);
    assign cyc_reload = en_cycle && (cycle_state == C_COOL);
    assign cyc_push   = en_cycle && cycle_pushing;
endmodule
