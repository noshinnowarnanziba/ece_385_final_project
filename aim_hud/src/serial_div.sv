`timescale 1ns / 1ps
module serial_div #(
    parameter int NW = 25,
    parameter int DW = 17
) (
    input  logic          clk,
    input  logic          reset,
    input  logic          start,
    input  logic [NW-1:0] num,
    input  logic [DW-1:0] den,
    output logic [NW-1:0] quo,
    output logic          done
);
    logic [NW-1:0] num_shift;
    logic [DW-1:0] divisor, remainder;
    logic [DW:0]   trial;
    logic [$clog2(NW+1)-1:0] bits_left;
    logic          busy;

    assign trial = {remainder, num_shift[NW-1]};

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (reset) begin
            busy <= 1'b0;
            quo  <= '0;
        end else if (start) begin
            num_shift    <= num;
            divisor    <= den;
            remainder  <= '0;
            quo  <= '0;
            bits_left    <= ($clog2(NW+1))'(NW);
            busy <= 1'b1;
        end else if (busy) begin
            num_shift <= num_shift << 1;
            if (trial >= {1'b0, divisor}) begin
                remainder <= DW'(trial - {1'b0, divisor});
                quo <= {quo[NW-2:0], 1'b1};
            end else begin
                remainder <= trial[DW-1:0];
                quo <= {quo[NW-2:0], 1'b0};
            end
            bits_left <= bits_left - 1'b1;
            if (bits_left == 1) begin
                busy <= 1'b0;
                done <= 1'b1;
            end
        end
    end
endmodule
