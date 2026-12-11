`timescale 1ns / 1ps

module hud_text (
    input  logic [9:0]  x, y,
    input  logic [9:0]  x0, y0,
    input  logic [59:0] str,
    input  logic [3:0]  len,
    output logic        on
);
    localparam logic [4:0] C_SP = 5'd0,  C_A = 5'd1,  C_C = 5'd2,  C_D = 5'd3,
                           C_E  = 5'd4,  C_F = 5'd5,  C_G = 5'd6,  C_H = 5'd7,
                           C_I  = 5'd8,  C_K = 5'd9,  C_L = 5'd10, C_N = 5'd11,
                           C_O  = 5'd12, C_R = 5'd13, C_S = 5'd14, C_T = 5'd15,
                           C_U  = 5'd16, C_M = 5'd17, C_P = 5'd18, C_Q = 5'd19,
                           C_W  = 5'd20, C_V = 5'd21, C_B = 5'd22, C_X = 5'd23,
                           C_Y  = 5'd24, C_DASH = 5'd25;

    function automatic logic [4:0] glyph(input logic [4:0] code, input logic [2:0] row);
        logic [34:0] bitmap;
        case (code)
            C_A:    bitmap = 35'b01110_10001_10001_11111_10001_10001_10001;
            C_B:    bitmap = 35'b11110_10001_10001_11110_10001_10001_11110;
            C_C:    bitmap = 35'b01110_10001_10000_10000_10000_10001_01110;
            C_D:    bitmap = 35'b11110_10001_10001_10001_10001_10001_11110;
            C_E:    bitmap = 35'b11111_10000_10000_11110_10000_10000_11111;
            C_F:    bitmap = 35'b11111_10000_10000_11110_10000_10000_10000;
            C_G:    bitmap = 35'b01110_10001_10000_10111_10001_10001_01111;
            C_H:    bitmap = 35'b10001_10001_10001_11111_10001_10001_10001;
            C_I:    bitmap = 35'b01110_00100_00100_00100_00100_00100_01110;
            C_K:    bitmap = 35'b10001_10010_10100_11000_10100_10010_10001;
            C_L:    bitmap = 35'b10000_10000_10000_10000_10000_10000_11111;
            C_M:    bitmap = 35'b10001_11011_10101_10101_10001_10001_10001;
            C_N:    bitmap = 35'b10001_11001_10101_10011_10001_10001_10001;
            C_O:    bitmap = 35'b01110_10001_10001_10001_10001_10001_01110;
            C_P:    bitmap = 35'b11110_10001_10001_11110_10000_10000_10000;
            C_Q:    bitmap = 35'b01110_10001_10001_10001_10101_10010_01101;
            C_R:    bitmap = 35'b11110_10001_10001_11110_10100_10010_10001;
            C_S:    bitmap = 35'b01111_10000_10000_01110_00001_00001_11110;
            C_T:    bitmap = 35'b11111_00100_00100_00100_00100_00100_00100;
            C_U:    bitmap = 35'b10001_10001_10001_10001_10001_10001_01110;
            C_V:    bitmap = 35'b10001_10001_10001_10001_10001_01010_00100;
            C_W:    bitmap = 35'b10001_10001_10001_10101_10101_11011_10001;
            C_X:    bitmap = 35'b10001_10001_01010_00100_01010_10001_10001;
            C_Y:    bitmap = 35'b10001_10001_01010_00100_00100_00100_00100;
            C_DASH: bitmap = 35'b00000_00000_00000_11111_00000_00000_00000;
            default: bitmap = '0;
        endcase
        return bitmap[34 - 5*row -: 5];
    endfunction

    logic [9:0]  rel_x, rel_y;
    logic [17:0] char_mult;
    logic [3:0]  char_index;
    logic [3:0]  char_col;
    logic [2:0]  glyph_col, glyph_row;
    logic [4:0]  char_code;
    logic [9:0]  text_width;
    logic        in_text_box;
    logic [4:0]  row_bits;

    assign text_width      = {len, 3'b000} + {1'b0, len, 2'b00};
    assign rel_x     = x - x0;
    assign rel_y     = y - y0;
    assign in_text_box = (x >= x0) && (rel_x < text_width) && (y >= y0) && (rel_y < 10'd14);
    assign char_mult      = rel_x[7:0] * 10'd171;
    assign char_index    = char_mult[14:11];
    assign char_col    = 4'(rel_x - ({2'b0, char_index, 3'b000} + {3'b0, char_index, 2'b00}));
    assign glyph_col     = char_col[3:1];
    assign glyph_row     = rel_y[3:1];
    assign char_code     = str[59 - 5*char_index -: 5];
    assign row_bits = glyph(char_code, glyph_row);
    assign on     = in_text_box && (glyph_col < 3'd5) && row_bits[3'd4 - glyph_col];
endmodule
