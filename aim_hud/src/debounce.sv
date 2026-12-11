`timescale 1ns / 1ps
module debounce #(
    parameter int STABLE = 2_000_000
)(
    input  logic clk,
    input  logic in,
    output logic out = 1'b0
);
    logic in_meta = 1'b0, in_sync = 1'b0;
    logic [21:0] hold_count = '0;
    always_ff @(posedge clk) begin
        in_meta <= in;
        in_sync <= in_meta;
        if (in_sync == out)              hold_count <= '0;
        else if (hold_count == STABLE - 1) begin out <= in_sync; hold_count <= '0; end
        else                        hold_count <= hold_count + 1'b1;
    end
endmodule
