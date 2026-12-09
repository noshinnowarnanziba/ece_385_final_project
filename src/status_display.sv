`timescale 1ns / 1ps
module status_display #(
    parameter bit SEG_LOW  = 1'b1, // segments light on 0
    parameter bit GRID_LOW = 1'b1, // digit enable on 0
    parameter bit REV      = 1'b0  // set 1 if letters show reversed
)(
    input  logic       clk,
    input  logic [2:0] status,
    output logic [7:0] hex_segA,
    output logic [3:0] hex_gridA,
    output logic [7:0] hex_segB,
    output logic [3:0] hex_gridB
);
    logic [18:0] div = '0;
    logic [1:0]  idx, p;
    logic [63:0] msg;
    logic [7:0]  ca, cb;

    function automatic logic [6:0] seg(input logic [7:0] c); // gfedcba
        case (c)
            "A": seg = 7'h77;  "C": seg = 7'h39;  "E": seg = 7'h79;
            "F": seg = 7'h71;  "H": seg = 7'h76;  "I": seg = 7'h30;
            "K": seg = 7'h76;  "L": seg = 7'h38;  "O": seg = 7'h3F;
            "S": seg = 7'h6D;  "c": seg = 7'h58;  "d": seg = 7'h5E;
            "g": seg = 7'h6F;  "n": seg = 7'h54;  "r": seg = 7'h50;
            "t": seg = 7'h78;
            default: seg = 7'h00;
        endcase
    endfunction

    always_comb begin
        case (status)
            3'd0:    msg = "SEArCH  ";
            3'd1:    msg = "dEtEct  ";
            3'd2:    msg = "trAcIng ";
            3'd3:    msg = "LOCKEd  ";
            3'd4:    msg = "FIrE    ";
            3'd5:    msg = "rELOAd  ";
            default: msg = "        ";
        endcase
    end

    assign idx = div[18:17];
    assign p   = REV ? 2'd3 - idx : idx;
    assign ca  = msg[63 - 8 * p       -: 8];
    assign cb  = msg[63 - 8 * (p + 4) -: 8];

    always_ff @(posedge clk) begin
        div       <= div + 1;
        hex_segA  <= SEG_LOW  ? ~{1'b0, seg(ca)} : {1'b0, seg(ca)};
        hex_segB  <= SEG_LOW  ? ~{1'b0, seg(cb)} : {1'b0, seg(cb)};
        hex_gridA <= GRID_LOW ? ~(4'b0001 << idx) : (4'b0001 << idx);
        hex_gridB <= GRID_LOW ? ~(4'b0001 << idx) : (4'b0001 << idx);
    end
endmodule
