`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// stepper_pusher.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// 28BYJ-48 stepper (via ULN2003 board) as the dart pusher, 2-wire drive:
//   a -> IN1, and through a 74HC04 inverter -> IN3  (IN3 = not a)
//   b -> IN2, and through a 74HC04 inverter -> IN4  (IN4 = not b)
// Full-step sequence (a,b): 11 -> 01 -> 00 -> 10 -> 11 ...  = forward
// 28BYJ-48: 2048 full steps per output-shaft turn (1024 = 180 deg).
//
//   go       : 1-clock pulse -> one push = n_steps FORWARD, then stop there
//              (no return: the next push carries on the same way, so two
//               180 deg pushes = one full turn)
//   spin     : held high -> turn continuously (spin_rev picks direction)
//   slow     : diagnostic speed, 0.5 s per step (watch the ULN2003 LEDs)
//   busy/fwd : a push is in progress
//
// Speed: every move starts at T_START per step and speeds up by T_DEC each
// step down to T_MIN. Starting slow stops this small motor from stalling
// (just vibrating) when asked to start at full speed.
// The coils stay powered when idle (2-wire drive can't switch them off), so
// the motor holds its position; it gets warm, that is normal.
//------------------------------------------------------------------------------
module stepper_pusher #(
    parameter int T_START = 250_000,    // 2.5 ms per step at the start (known good)
    parameter int T_MIN   = 250_000,    // 2.5 ms per step: proven reliable under load (1.5 ms stalled with a dart)
    parameter int T_DEC   = 2_000,      // speed-up per step (top speed after 50 steps)
    parameter int T_SLOW  = 50_000_000, // 0.5 s per step: diagnostic
    parameter bit REV     = 1'b1         // 1 = turn the other way (set after board test)
)(
    input  logic        clk,            // 100 MHz
    input  logic        go,
    input  logic        spin,
    input  logic        spin_rev,
    input  logic        slow,
    input  logic [11:0] n_steps,
    output logic        a,
    output logic        b,
    output logic        busy,
    output logic        fwd
);
    typedef enum logic [0:0] {P_IDLE, P_FWD} pst_t;
    pst_t        st = P_IDLE;
    logic [25:0] tmr  = '0;
    logic [17:0] per  = T_START;        // current step period
    logic [11:0] left = '0;
    logic [1:0]  ph   = '0;
    logic        moving, tick;

    assign moving = (st == P_FWD) || spin;
    assign tick   = moving && (tmr >= (slow ? T_SLOW : per) - 1);

    always_ff @(posedge clk) begin
        if (!moving) begin
            tmr <= '0;
            per <= T_START;                      // next move starts gently again
        end else if (tick) begin
            tmr <= '0;
            per <= (per > T_MIN + T_DEC) ? per - T_DEC : T_MIN;
        end else begin
            tmr <= tmr + 1;
        end

        case (st)
            P_IDLE: begin
                if (go && n_steps != 0) begin
                    st   <= P_FWD;
                    left <= n_steps;
                    tmr  <= '0;
                    per  <= T_START;
                end else if (spin && tick) begin
                    ph <= (spin_rev ^ REV) ? ph - 1 : ph + 1;
                end
            end
            P_FWD: if (tick) begin
                ph <= REV ? ph - 1 : ph + 1;
                if (left == 1) st <= P_IDLE;
                else left <= left - 1;
            end
            default: st <= P_IDLE;
        endcase
    end

    assign a    = (ph == 2'd0) || (ph == 2'd3);
    assign b    = (ph == 2'd0) || (ph == 2'd1);
    assign busy = (st != P_IDLE);
    assign fwd  = (st == P_FWD);
endmodule
