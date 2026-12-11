`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// debounce.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// Push-buttons bounce: one press gives several on/off edges for a few ms.
// The output only changes after the (synchronised) input has been stable
// for STABLE clocks (default 20 ms at 100 MHz), so one press = one edge.
//------------------------------------------------------------------------------
module debounce #(
    parameter int STABLE = 2_000_000
)(
    input  logic clk,
    input  logic in,        // raw button
    output logic out = 1'b0 // clean level
);
    logic s1 = 1'b0, s2 = 1'b0;
    logic [21:0] cnt = '0;
    always_ff @(posedge clk) begin
        s1 <= in;
        s2 <= s1;
        if (s2 == out)              cnt <= '0;           // no change pending
        else if (cnt == STABLE - 1) begin out <= s2; cnt <= '0; end
        else                        cnt <= cnt + 1'b1;
    end
endmodule
