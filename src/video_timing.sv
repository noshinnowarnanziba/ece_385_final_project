`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// video_timing.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// 640x480 @ 60 Hz sync generator (25 MHz pixel clock), same timing as the
// course vga_controller: 800 clocks per line, 525 lines per frame.
// Outputs are combinational from the counters; the top level registers them
// together with the frame-buffer read so everything stays aligned.
//------------------------------------------------------------------------------
module video_timing (
    input  logic       clk,      // 25 MHz pixel clock
    input  logic       reset,
    output logic       hs,       // active low
    output logic       vs,       // active low
    output logic       de,       // high inside the visible 640x480 area
    output logic [9:0] x,        // 0..799
    output logic [9:0] y         // 0..524
);
    localparam int H_VISIBLE = 640, H_FRONT = 16, H_SYNC = 96, H_TOTAL = 800;
    localparam int V_VISIBLE = 480, V_FRONT = 10, V_SYNC = 2,  V_TOTAL = 525;

    always_ff @(posedge clk) begin
        if (reset) begin
            x <= '0;
            y <= '0;
        end else if (x == H_TOTAL - 1) begin
            x <= '0;
            y <= (y == V_TOTAL - 1) ? '0 : y + 1'b1;
        end else begin
            x <= x + 1'b1;
        end
    end

    assign hs = ~((x >= H_VISIBLE + H_FRONT) && (x < H_VISIBLE + H_FRONT + H_SYNC));
    assign vs = ~((y >= V_VISIBLE + V_FRONT) && (y < V_VISIBLE + V_FRONT + V_SYNC));
    assign de = (x < H_VISIBLE) && (y < V_VISIBLE);

endmodule
