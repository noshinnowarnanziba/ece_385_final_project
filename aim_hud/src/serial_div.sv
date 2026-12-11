`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// serial_div.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// Unsigned restoring divider, one quotient bit per clock (NW clocks total).
// Used once per frame for centroid = sum / count, so speed doesn't matter and
// this is far smaller than a combinational divider.
// quo is valid on the same cycle `done` is high (and stays until next start).
// Dividing by zero gives all ones; the caller ignores it (count = 0 -> no target).
//------------------------------------------------------------------------------
module serial_div #(
    parameter int NW = 25,      // numerator width
    parameter int DW = 17       // denominator width
) (
    input  logic          clk,
    input  logic          reset,
    input  logic          start,
    input  logic [NW-1:0] num,
    input  logic [DW-1:0] den,
    output logic [NW-1:0] quo,
    output logic          done
);
    logic [NW-1:0] n;
    logic [DW-1:0] d, rem;
    logic [DW:0]   r2;
    logic [$clog2(NW+1)-1:0] i;
    logic          busy;

    assign r2 = {rem, n[NW-1]};

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (reset) begin
            busy <= 1'b0;
            quo  <= '0;
        end else if (start) begin
            n    <= num;
            d    <= den;
            rem  <= '0;
            quo  <= '0;
            i    <= ($clog2(NW+1))'(NW);
            busy <= 1'b1;
        end else if (busy) begin
            n <= n << 1;
            if (r2 >= {1'b0, d}) begin
                rem <= DW'(r2 - {1'b0, d});
                quo <= {quo[NW-2:0], 1'b1};
            end else begin
                rem <= r2[DW-1:0];
                quo <= {quo[NW-2:0], 1'b0};
            end
            i <= i - 1'b1;
            if (i == 1) begin
                busy <= 1'b0;
                done <= 1'b1;
            end
        end
    end
endmodule
