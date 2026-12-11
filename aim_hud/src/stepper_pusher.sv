`timescale 1ns / 1ps
module stepper_pusher #(
    parameter int T_START = 250_000,
    parameter int T_MIN   = 250_000,
    parameter int T_DEC   = 2_000,
    parameter int T_SLOW  = 50_000_000,
    parameter bit REV     = 1'b1
)(
    input  logic        clk,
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
    typedef enum logic [0:0] {P_IDLE, P_FWD} push_state_t;
    push_state_t        state = P_IDLE;
    logic [25:0] step_timer  = '0;
    logic [17:0] step_period  = T_START;
    logic [11:0] steps_left = '0;
    logic [1:0]  phase   = '0;
    logic        moving, step_tick;

    assign moving = (state == P_FWD) || spin;
    assign step_tick   = moving && (step_timer >= (slow ? T_SLOW : step_period) - 1);

    always_ff @(posedge clk) begin
        if (!moving) begin
            step_timer <= '0;
            step_period <= T_START;
        end else if (step_tick) begin
            step_timer <= '0;
            step_period <= (step_period > T_MIN + T_DEC) ? step_period - T_DEC : T_MIN;
        end else begin
            step_timer <= step_timer + 1;
        end

        case (state)
            P_IDLE: begin
                if (go && n_steps != 0) begin
                    state   <= P_FWD;
                    steps_left <= n_steps;
                    step_timer  <= '0;
                    step_period  <= T_START;
                end else if (spin && step_tick) begin
                    phase <= (spin_rev ^ REV) ? phase - 1 : phase + 1;
                end
            end
            P_FWD: if (step_tick) begin
                phase <= REV ? phase - 1 : phase + 1;
                if (steps_left == 1) state <= P_IDLE;
                else steps_left <= steps_left - 1;
            end
            default: state <= P_IDLE;
        endcase
    end

    assign a    = (phase == 2'd0) || (phase == 2'd3);
    assign b    = (phase == 2'd0) || (phase == 2'd1);
    assign busy = (state != P_IDLE);
    assign fwd  = (state == P_FWD);
endmodule
