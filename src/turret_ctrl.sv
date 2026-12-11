`timescale 1ns / 1ps
module turret_ctrl #(
    parameter int IMG_H    = 480,  // camera rows (240 if you run QVGA)
    parameter int DEAD     = 12,   // px: no tilt inside this band
    parameter int LOCK_TOL = 35,   // px: counts as centered
    parameter int LOCK_N   = 10,   // centered frames before lock
    parameter int MOVE_TH  = 8,    // px per frame = moving
    parameter int GAIN     = 30,   // tilt speed
    parameter bit TILT_DIR = 1'b0, // flip if it runs away from the target
    parameter int FLY_DUTY = 100   // flywheel speed, percent (100 = full power, no PWM whine)
)(
    input  logic       clk,        // 100 MHz
    input  logic       arm,        // SW0: allow firing
    input  logic       track_en,   // SW1: allow tilt
    input  logic       frame_tick, // 1-cycle pulse per frame
    input  logic       obj_valid,  // detector sees the target
    input  logic       x_ok,       // target also centred on the axis tilt can't fix (no pan)
    input  logic [9:0] obj_y,      // target centre row
    output logic       tilt_pwm,
    output logic       push_pwm,
    output logic       push_on,    // 1 while the pusher should be forward (stepper trigger)
    output logic       fly_on,
    output logic [2:0] status,
    output logic       tilt_lim,   // tilt is stuck at TILT_MIN or TILT_MAX
    input  logic       search,     // target lost: drift between search heights
    input  logic       sweep_turn  // pan sweep reversed: go to the next height
);
    localparam int PERIOD   = 2_000_000;    // 20 ms servo frame
    localparam int TILT_MIN = 110_000;      // 1100 us
    localparam int TILT_MID = 150_000;      // 1500 us
    localparam int TILT_MAX = 190_000;      // 1900 us
    localparam int REST     = 250_000;      // pusher rest    (2500 us) - swapped ends after board test
    localparam int FIRE     = 50_000;       // pusher push    (500 us)
    localparam int T_PUSH   = 35_000_000;   // 350 ms (full sweep needs more time)
    localparam int T_BACK   = 35_000_000;   // 350 ms (time for next dart to drop)
    localparam int T_SPIN   = 100_000_000;  // 1 s spin-up (wheels must be at speed before the dart)
    localparam int T_FIRE   = 70_000_000;   // 0.7 s = 1 push (forward + back)
    localparam int T_COOL   = 300_000_000;  // 3 s cooldown
    localparam int PWM_PER  = 100_000;      // 1 kHz flywheel PWM

    typedef enum logic [1:0] {S_TRACK, S_SPIN, S_FIRE, S_COOL} state_t;
    state_t state = S_TRACK;

    logic [20:0] cnt      = '0;
    logic [16:0] pc       = '0;
    logic [28:0] t        = '0;
    logic [25:0] pt       = '0;
    logic        pushing  = 1'b0;
    logic [17:0] tilt_w   = TILT_MID;
    logic [9:0]  last_y   = '0;
    logic        last_v   = 1'b0;
    logic        moving   = 1'b0;
    logic [7:0]  lock_cnt = '0;

    // SEARCH heights, visited in turn at each end of the pan sweep:
    // middle -> up -> middle -> down (1500 / 1350 / 1500 / 1650 us)
    localparam int SRCH_TILT = 100;         // 1 us per 20 ms: a gentle drift
    logic [1:0]  srow = '0;
    logic [17:0] s_goal;
    always_comb
        case (srow)
            2'd1:    s_goal = 18'd135_000;
            2'd3:    s_goal = 18'd165_000;
            default: s_goal = 18'd150_000;
        endcase

    logic signed [11:0] err, dy;
    logic        [11:0] aerr, ady;
    logic signed [19:0] step, nt;
    logic signed [19:0] nt_q;     // nt registered: mult+add+clamp in one clock failed
                                  // timing. frame_tick must come >= 1 clock after obj_y settles.

    assign err  = $signed({2'b00, obj_y})  - $signed(12'(IMG_H / 2));
    assign dy   = $signed({2'b00, obj_y})  - $signed({2'b00, last_y});
    assign aerr = err[11] ? 12'(-err) : 12'(err);
    assign ady  = dy[11]  ? 12'(-dy)  : 12'(dy);
    assign step = TILT_DIR ? -(20'(err) * GAIN) : (20'(err) * GAIN);
    assign nt   = $signed({2'b00, tilt_w}) + step;

    always_ff @(posedge clk) begin
        nt_q <= nt;
        cnt <= (cnt == PERIOD - 1)  ? '0 : cnt + 1;
        pc  <= (pc  == PWM_PER - 1) ? '0 : pc + 1;

        // once per frame: aim and check lock
        if (frame_tick) begin
            if (obj_valid) begin
                if (track_en && aerr > DEAD) begin
                    if      (nt_q < TILT_MIN) tilt_w <= TILT_MIN;
                    else if (nt_q > TILT_MAX) tilt_w <= TILT_MAX;
                    else                      tilt_w <= nt_q[17:0];
                end
                moving <= last_v && (ady > MOVE_TH);
                if (aerr < LOCK_TOL && x_ok) begin
                    if (lock_cnt != 8'hFF) lock_cnt <= lock_cnt + 1;
                end else begin
                    lock_cnt <= '0;
                end
            end else begin
                moving   <= 1'b0;
                lock_cnt <= '0;
            end
            last_y <= obj_y;
            last_v <= obj_valid;
        end

        // fire sequence
        case (state)
            S_TRACK: if (arm && lock_cnt >= LOCK_N) begin
                         state <= S_SPIN;
                         t     <= T_SPIN;
                     end
            S_SPIN:  if (t == 0) begin
                         state   <= S_FIRE;
                         t       <= T_FIRE;
                         pushing <= 1'b1;
                         pt      <= T_PUSH;
                     end else t <= t - 1;
            S_FIRE:  begin
                         if (pt == 0) begin
                             pushing <= ~pushing;
                             pt      <= pushing ? T_BACK : T_PUSH;
                         end else pt <= pt - 1;
                         if (t == 0) begin
                             state   <= S_COOL;
                             t       <= T_COOL;
                             pushing <= 1'b0;
                         end else t <= t - 1;
                     end
            S_COOL:  if (t == 0) state <= S_TRACK;
                     else        t <= t - 1;
        endcase

        if (!arm) begin                 // safety off: stop at once
            state   <= S_TRACK;
            pushing <= 1'b0;
        end

        if (search) begin
            if (sweep_turn) srow <= srow + 1'b1;
            if (cnt == PERIOD - 1) begin                 // every 20 ms
                if      (tilt_w + SRCH_TILT < s_goal) tilt_w <= tilt_w + SRCH_TILT;
                else if (tilt_w > s_goal + SRCH_TILT) tilt_w <= tilt_w - SRCH_TILT;
                else                                  tilt_w <= s_goal;
            end
        end

        tilt_pwm <= (cnt < tilt_w);
        tilt_lim <= (tilt_w == TILT_MIN) || (tilt_w == TILT_MAX);
        push_pwm <= (cnt < (pushing ? FIRE : REST));
        fly_on   <= (state == S_SPIN || state == S_FIRE)
                    && (pc < (PWM_PER / 100) * FLY_DUTY);
    end

    assign push_on = pushing;

    always_comb begin
        case (state)
            S_SPIN:  status = 3'd3;
            S_FIRE:  status = 3'd4;
            S_COOL:  status = 3'd5;
            default: if      (!last_v)            status = 3'd0;
                     else if (lock_cnt >= LOCK_N) status = 3'd3;
                     else if (moving)             status = 3'd2;
                     else                         status = 3'd1;
        endcase
    end
endmodule
