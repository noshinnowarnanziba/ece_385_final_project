`timescale 1ns / 1ps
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
    (* ram_style = "block" *) logic [WIDTH-1:0] ram [0:DEPTH-1];

    always_ff @(posedge wclk)
        if (we) ram[waddr] <= wdata;

    always_ff @(posedge rclk)
        rdata <= ram[raddr];

endmodule
