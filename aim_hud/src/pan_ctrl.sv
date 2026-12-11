`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// pan_ctrl.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// Pan (left/right) servo, same control law as the tilt in turret_ctrl:
// once per camera frame, if the target is found and further than DEAD pixels
// from the image centre, move the servo by err * GAIN (clamped to
// PAN_MIN..PAN_MAX). Holds its position when the target is lost.
//
// obj_x is the target position on the pan axis, 0..IMG_W-1.
// frame_tick must arrive at least 1 clock after obj_x settles (the new
// position nt is registered first, for timing).
// Servo: 50 Hz, pulse width in 10 ns ticks (150_000 = 1500 us = centre).
//------------------------------------------------------------------------------
module pan_ctrl #(
    parameter int IMG_W   = 240,       // pan-axis size in pixels, centre = IMG_W/2
    parameter int DEAD    = 12,        // px: no movement inside this band
    parameter int GAIN    = 30,        // pan speed
    parameter int PAN_MIN = 110_000,   // 1100 us
    parameter int PAN_MID = 150_000,   // 1500 us
    parameter int PAN_MAX = 190_000    // 1900 us
)(
    input  logic       clk,            // 100 MHz
    input  logic       track_en,       // allow pan to move
    input  logic       frame_tick,     // 1-cycle pulse per frame
    input  logic       obj_valid,      // detector sees the target
    input  logic [9:0] obj_x,          // target position on the pan axis
    output logic       pan_pwm,
    output logic       at_lim          // pan is stuck at PAN_MIN or PAN_MAX
);
    localparam int PERIOD = 2_000_000; // 20 ms

    logic [20:0] cnt   = '0;
    logic [17:0] pan_w = PAN_MID;

    logic signed [11:0] err;
    logic        [11:0] aerr;
    logic signed [19:0] step, nt, nt_q;

    assign err  = $signed({2'b00, obj_x}) - $signed(12'(IMG_W / 2));
    assign aerr = err[11] ? 12'(-err) : 12'(err);
    assign step = 20'(err) * GAIN;
    assign nt   = $signed({2'b00, pan_w}) + step;

    always_ff @(posedge clk) begin
        nt_q <= nt;
        cnt  <= (cnt == PERIOD - 1) ? '0 : cnt + 1;

        if (frame_tick && obj_valid && track_en && aerr > DEAD) begin
            if      (nt_q < PAN_MIN) pan_w <= PAN_MIN;
            else if (nt_q > PAN_MAX) pan_w <= PAN_MAX;
            else                     pan_w <= nt_q[17:0];
        end

        pan_pwm <= (cnt < pan_w);
        at_lim  <= (pan_w == PAN_MIN) || (pan_w == PAN_MAX);
    end
endmodule
