`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// hud_text.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// Draws one line of text (up to 12 characters) on the HDMI screen.
// Font: 5x7 pixels, drawn 2x (10x14 on screen), 12 px per character.
// Purely combinational: give it the pixel being drawn (x, y), the text's
// top-left corner (x0, y0), the string and its length; 'on' = text pixel.
//
// String: 12 character codes of 5 bits, FIRST character in the TOP bits,
// so {C_L, C_O, C_C, ...} reads left to right. Codes are the C_* below
// (cam_test_top has the same list).
//------------------------------------------------------------------------------

module hud_text (
    input  logic [9:0]  x, y,          // pixel being drawn
    input  logic [9:0]  x0, y0,        // top-left corner of the text
    input  logic [59:0] str,           // 12 chars x 5 bits, first char on top
    input  logic [3:0]  len,           // number of characters (0..12)
    output logic        on
);
    localparam logic [4:0] C_SP = 5'd0,  C_A = 5'd1,  C_C = 5'd2,  C_D = 5'd3,
                           C_E  = 5'd4,  C_F = 5'd5,  C_G = 5'd6,  C_H = 5'd7,
                           C_I  = 5'd8,  C_K = 5'd9,  C_L = 5'd10, C_N = 5'd11,
                           C_O  = 5'd12, C_R = 5'd13, C_S = 5'd14, C_T = 5'd15,
                           C_U  = 5'd16, C_M = 5'd17, C_P = 5'd18, C_Q = 5'd19,
                           C_W  = 5'd20, C_V = 5'd21, C_B = 5'd22, C_X = 5'd23,
                           C_Y  = 5'd24, C_DASH = 5'd25;   // same codes as cam_test_top

    // 5x7 glyphs, row 0 on top, bit 4 = leftmost column
    function automatic logic [4:0] glyph(input logic [4:0] c, input logic [2:0] r);
        logic [34:0] g;
        case (c)
            C_A:    g = 35'b01110_10001_10001_11111_10001_10001_10001;
            C_B:    g = 35'b11110_10001_10001_11110_10001_10001_11110;
            C_C:    g = 35'b01110_10001_10000_10000_10000_10001_01110;
            C_D:    g = 35'b11110_10001_10001_10001_10001_10001_11110;
            C_E:    g = 35'b11111_10000_10000_11110_10000_10000_11111;
            C_F:    g = 35'b11111_10000_10000_11110_10000_10000_10000;
            C_G:    g = 35'b01110_10001_10000_10111_10001_10001_01111;
            C_H:    g = 35'b10001_10001_10001_11111_10001_10001_10001;
            C_I:    g = 35'b01110_00100_00100_00100_00100_00100_01110;
            C_K:    g = 35'b10001_10010_10100_11000_10100_10010_10001;
            C_L:    g = 35'b10000_10000_10000_10000_10000_10000_11111;
            C_M:    g = 35'b10001_11011_10101_10101_10001_10001_10001;
            C_N:    g = 35'b10001_11001_10101_10011_10001_10001_10001;
            C_O:    g = 35'b01110_10001_10001_10001_10001_10001_01110;
            C_P:    g = 35'b11110_10001_10001_11110_10000_10000_10000;
            C_Q:    g = 35'b01110_10001_10001_10001_10101_10010_01101;
            C_R:    g = 35'b11110_10001_10001_11110_10100_10010_10001;
            C_S:    g = 35'b01111_10000_10000_01110_00001_00001_11110;
            C_T:    g = 35'b11111_00100_00100_00100_00100_00100_00100;
            C_U:    g = 35'b10001_10001_10001_10001_10001_10001_01110;
            C_V:    g = 35'b10001_10001_10001_10001_10001_01010_00100;
            C_W:    g = 35'b10001_10001_10001_10101_10101_11011_10001;
            C_X:    g = 35'b10001_10001_01010_00100_01010_10001_10001;
            C_Y:    g = 35'b10001_10001_01010_00100_00100_00100_00100;
            C_DASH: g = 35'b00000_00000_00000_11111_00000_00000_00000;
            default: g = '0;
        endcase
        return g[34 - 5*r -: 5];
    endfunction

    logic [9:0]  rx, ry;
    logic [17:0] m;
    logic [3:0]  idx;
    logic [3:0]  col;
    logic [2:0]  gx, gy;
    logic [4:0]  ch;
    logic [9:0]  w;
    logic        in_box;
    logic [4:0]  row_bits;

    assign w      = {len, 3'b000} + {1'b0, len, 2'b00};          // len * 12
    assign rx     = x - x0;
    assign ry     = y - y0;
    assign in_box = (x >= x0) && (rx < w) && (y >= y0) && (ry < 10'd14);
    assign m      = rx[7:0] * 10'd171;                           // rx / 12, exact for rx < 144 (12 chars)
    assign idx    = m[14:11];
    assign col    = 4'(rx - ({2'b0, idx, 3'b000} + {3'b0, idx, 2'b00}));   // rx - idx*12 (0..11)
    assign gx     = col[3:1];
    assign gy     = ry[3:1];
    assign ch     = str[59 - 5*idx -: 5];
    assign row_bits = glyph(ch, gy);
    assign on     = in_box && (gx < 3'd5) && row_bits[3'd4 - gx];
endmodule
