`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// frame_buffer.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// 320x240 x 12-bit (RGB444) simple dual-port block RAM, inferred.
// Write port on the camera PCLK, read port on the 25 MHz HDMI pixel clock.
// The two independent clocks handle the clock-domain crossing for us.
// Read latency = 1 clock. Uses about 30 of the 75 BRAM36 blocks.
//------------------------------------------------------------------------------
module frame_buffer #(
    parameter int WIDTH = 12,
    parameter int DEPTH = 320 * 240,
    parameter int AW    = 17
) (
    input  logic             wclk,
    input  logic             we,
    input  logic [AW-1:0]    waddr,
    input  logic [WIDTH-1:0] wdata,

    input  logic             rclk,
    input  logic [AW-1:0]    raddr,
    output logic [WIDTH-1:0] rdata
);
    (* ram_style = "block" *) logic [WIDTH-1:0] mem [0:DEPTH-1];

    always_ff @(posedge wclk)
        if (we) mem[waddr] <= wdata;

    always_ff @(posedge rclk)
        rdata <= mem[raddr];

endmodule
