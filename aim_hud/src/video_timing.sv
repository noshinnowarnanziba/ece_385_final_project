`timescale 1ns / 1ps
module video_timing (
    input  logic       clk,
    input  logic       reset,
    output logic       hs,
    output logic       vs,
    output logic       de,
    output logic [9:0] x,
    output logic [9:0] y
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
