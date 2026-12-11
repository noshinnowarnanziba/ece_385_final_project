`timescale 1ns / 1ps
module status_display #(
    parameter bit SEG_LOW  = 1'b1,
    parameter bit GRID_LOW = 1'b1,
    parameter bit REV      = 1'b0
)(
    input  logic       clk,
    input  logic [2:0] status,
    output logic [7:0] hex_segA,
    output logic [3:0] hex_gridA,
    output logic [7:0] hex_segB,
    output logic [3:0] hex_gridB
);
    logic [18:0] scan_div = '0;
    logic [1:0]  digit, digit_pos;
    logic [63:0] message;
    logic [7:0]  char_a, char_b;

    function automatic logic [6:0] seg_pattern(input logic [7:0] ch);
        case (ch)
            "A": seg_pattern = 7'h77;  "C": seg_pattern = 7'h39;  "E": seg_pattern = 7'h79;
            "F": seg_pattern = 7'h71;  "H": seg_pattern = 7'h76;  "I": seg_pattern = 7'h30;
            "K": seg_pattern = 7'h76;  "L": seg_pattern = 7'h38;  "O": seg_pattern = 7'h3F;
            "S": seg_pattern = 7'h6D;  "c": seg_pattern = 7'h58;  "d": seg_pattern = 7'h5E;
            "g": seg_pattern = 7'h6F;  "n": seg_pattern = 7'h54;  "r": seg_pattern = 7'h50;
            "t": seg_pattern = 7'h78;
            default: seg_pattern = 7'h00;
        endcase
    endfunction

    always_comb begin
        case (status)
            3'd0:    message = "SEArCH  ";
            3'd1:    message = "dEtEct  ";
            3'd2:    message = "trAcIng ";
            3'd3:    message = "LOCKEd  ";
            3'd4:    message = "FIrE    ";
            3'd5:    message = "rELOAd  ";
            default: message = "        ";
        endcase
    end

    assign digit = scan_div[18:17];
    assign digit_pos   = REV ? 2'd3 - digit : digit;
    assign char_a  = message[63 - 8 * digit_pos       -: 8];
    assign char_b  = message[63 - 8 * (digit_pos + 4) -: 8];

    always_ff @(posedge clk) begin
        scan_div       <= scan_div + 1;
        hex_segA  <= SEG_LOW  ? ~{1'b0, seg_pattern(char_a)} : {1'b0, seg_pattern(char_a)};
        hex_segB  <= SEG_LOW  ? ~{1'b0, seg_pattern(char_b)} : {1'b0, seg_pattern(char_b)};
        hex_gridA <= GRID_LOW ? ~(4'b0001 << digit) : (4'b0001 << digit);
        hex_gridB <= GRID_LOW ? ~(4'b0001 << digit) : (4'b0001 << digit);
    end
endmodule
