`timescale 1ns / 1ps
module pan_ctrl #(
    parameter int IMG_W   = 240,
    parameter int DEAD    = 12,
    parameter int GAIN    = 30,
    parameter int PAN_MIN = 110_000,
    parameter int PAN_MID = 150_000,
    parameter int PAN_MAX = 190_000
)(
    input  logic       clk,
    input  logic       track_en,
    input  logic       frame_tick,
    input  logic       obj_valid,
    input  logic [9:0] obj_x,
    output logic       pan_pwm,
    output logic       at_lim
);
    localparam int PERIOD = 2_000_000;

    logic [20:0] pwm_count   = '0;
    logic [17:0] pan_width = PAN_MID;

    logic signed [11:0] pos_error;
    logic        [11:0] abs_error;
    logic signed [19:0] pan_step, next_width, next_width_q;

    assign pos_error  = $signed({2'b00, obj_x}) - $signed(12'(IMG_W / 2));
    assign abs_error = pos_error[11] ? 12'(-pos_error) : 12'(pos_error);
    assign pan_step = 20'(pos_error) * GAIN;
    assign next_width   = $signed({2'b00, pan_width}) + pan_step;

    always_ff @(posedge clk) begin
        next_width_q <= next_width;
        pwm_count  <= (pwm_count == PERIOD - 1) ? '0 : pwm_count + 1;

        if (frame_tick && obj_valid && track_en && abs_error > DEAD) begin
            if      (next_width_q < PAN_MIN) pan_width <= PAN_MIN;
            else if (next_width_q > PAN_MAX) pan_width <= PAN_MAX;
            else                     pan_width <= next_width_q[17:0];
        end

        pan_pwm <= (pwm_count < pan_width);
        at_lim  <= (pan_width == PAN_MIN) || (pan_width == PAN_MAX);
    end
endmodule
