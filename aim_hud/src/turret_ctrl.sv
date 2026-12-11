`timescale 1ns / 1ps
module turret_ctrl #(
    parameter int IMG_H    = 480,
    parameter int DEAD     = 12,
    parameter int LOCK_TOL = 35,
    parameter int LOCK_N   = 10,
    parameter int MOVE_TH  = 8,
    parameter int GAIN     = 30,
    parameter bit TILT_DIR = 1'b0,
    parameter int FLY_DUTY = 100
)(
    input  logic       clk,
    input  logic       arm,
    input  logic       track_en,
    input  logic       frame_tick,
    input  logic       obj_valid,
    input  logic       x_ok,
    input  logic [9:0] obj_y,
    output logic       tilt_pwm,
    output logic       push_pwm,
    output logic       push_on,
    output logic       fly_on,
    output logic [2:0] status,
    output logic       tilt_lim
);
    localparam int PERIOD   = 2_000_000;
    localparam int TILT_MIN = 110_000;
    localparam int TILT_MID = 150_000;
    localparam int TILT_MAX = 190_000;
    localparam int REST     = 250_000;
    localparam int FIRE     = 50_000;
    localparam int T_PUSH   = 35_000_000;
    localparam int T_BACK   = 35_000_000;
    localparam int T_SPIN   = 100_000_000;
    localparam int T_FIRE   = 70_000_000;
    localparam int T_COOL   = 300_000_000;
    localparam int PWM_PER  = 100_000;

    typedef enum logic [1:0] {S_TRACK, S_SPIN, S_FIRE, S_COOL} state_t;
    state_t state = S_TRACK;

    logic [20:0] servo_count      = '0;
    logic [16:0] pwm_count       = '0;
    logic [28:0] state_timer        = '0;
    logic [25:0] push_timer       = '0;
    logic        pushing  = 1'b0;
    logic [17:0] tilt_width   = TILT_MID;
    logic [9:0]  last_y   = '0;
    logic        last_valid   = 1'b0;
    logic        moving   = 1'b0;
    logic [7:0]  lock_count = '0;

    logic signed [11:0] tilt_error, y_delta;
    logic        [11:0] abs_error, abs_y_delta;
    logic signed [19:0] tilt_step, next_width;
    logic signed [19:0] next_width_q;

    assign tilt_error  = $signed({2'b00, obj_y})  - $signed(12'(IMG_H / 2));
    assign y_delta   = $signed({2'b00, obj_y})  - $signed({2'b00, last_y});
    assign abs_error = tilt_error[11] ? 12'(-tilt_error) : 12'(tilt_error);
    assign abs_y_delta  = y_delta[11]  ? 12'(-y_delta)  : 12'(y_delta);
    assign tilt_step = TILT_DIR ? -(20'(tilt_error) * GAIN) : (20'(tilt_error) * GAIN);
    assign next_width   = $signed({2'b00, tilt_width}) + tilt_step;

    always_ff @(posedge clk) begin
        next_width_q <= next_width;
        servo_count <= (servo_count == PERIOD - 1)  ? '0 : servo_count + 1;
        pwm_count  <= (pwm_count  == PWM_PER - 1) ? '0 : pwm_count + 1;

        if (frame_tick) begin
            if (obj_valid) begin
                if (track_en && abs_error > DEAD) begin
                    if      (next_width_q < TILT_MIN) tilt_width <= TILT_MIN;
                    else if (next_width_q > TILT_MAX) tilt_width <= TILT_MAX;
                    else                      tilt_width <= next_width_q[17:0];
                end
                moving <= last_valid && (abs_y_delta > MOVE_TH);
                if (abs_error < LOCK_TOL && x_ok) begin
                    if (lock_count != 8'hFF) lock_count <= lock_count + 1;
                end else begin
                    lock_count <= '0;
                end
            end else begin
                moving   <= 1'b0;
                lock_count <= '0;
            end
            last_y <= obj_y;
            last_valid <= obj_valid;
        end

        case (state)
            S_TRACK: if (arm && lock_count >= LOCK_N) begin
                         state <= S_SPIN;
                         state_timer     <= T_SPIN;
                     end
            S_SPIN:  if (state_timer == 0) begin
                         state   <= S_FIRE;
                         state_timer       <= T_FIRE;
                         pushing <= 1'b1;
                         push_timer      <= T_PUSH;
                     end else state_timer <= state_timer - 1;
            S_FIRE:  begin
                         if (push_timer == 0) begin
                             pushing <= ~pushing;
                             push_timer      <= pushing ? T_BACK : T_PUSH;
                         end else push_timer <= push_timer - 1;
                         if (state_timer == 0) begin
                             state   <= S_COOL;
                             state_timer       <= T_COOL;
                             pushing <= 1'b0;
                         end else state_timer <= state_timer - 1;
                     end
            S_COOL:  if (state_timer == 0) state <= S_TRACK;
                     else        state_timer <= state_timer - 1;
        endcase

        if (!arm) begin
            state   <= S_TRACK;
            pushing <= 1'b0;
        end

        tilt_pwm <= (servo_count < tilt_width);
        tilt_lim <= (tilt_width == TILT_MIN) || (tilt_width == TILT_MAX);
        push_pwm <= (servo_count < (pushing ? FIRE : REST));
        fly_on   <= (state == S_SPIN || state == S_FIRE)
                    && (pwm_count < (PWM_PER / 100) * FLY_DUTY);
    end

    assign push_on = pushing;

    always_comb begin
        case (state)
            S_SPIN:  status = 3'd3;
            S_FIRE:  status = 3'd4;
            S_COOL:  status = 3'd5;
            default: if      (!last_valid)            status = 3'd0;
                     else if (lock_count >= LOCK_N) status = 3'd3;
                     else if (moving)             status = 3'd2;
                     else                         status = 3'd1;
        endcase
    end
endmodule
