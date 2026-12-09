`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// color_classify.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// Purely combinational: decides if one RGB565 pixel looks like the target.
//
//   target_sel 00 = RED   : R is more than 3x G and 3x B (loose: 2x) - rejects skin
//              01 = GREEN : G is more than 2x R and 2x B
//              10 = BLUE  : B is more than 2x R and 2x G
//              11 = DARK  : R, G and B all below `dark_max`
//   loose = 1 relaxes "2x" to "1.5x" (and raises the dark limit).
//
// Ratios instead of fixed differences: orange (R high, G medium), skin and
// warm lamp light all have R well above G but NOT 2x, so they are rejected,
// while a saturated red object passes in both bright and dim light.
// The 5/6-bit channels are stretched to 8 bits first so all three compare on
// the same 0..255 scale. 11-bit math so nothing overflows (3 * 255 = 765).
//------------------------------------------------------------------------------
module color_classify (
    input  logic [15:0] rgb565,
    input  logic [1:0]  target_sel,
    input  logic        loose,
    output logic        hit
);
    localparam logic [10:0] DARK_STRICT = 11'd40;
    localparam logic [10:0] DARK_LOOSE  = 11'd70;
    localparam logic [10:0] MIN_BRIGHT  = 11'd60;   // ignore dim pixels for colors

    logic [10:0] r, g, b, dark_max;

    assign r = {3'b0, rgb565[15:11], rgb565[15:13]};   // 5 -> 8 bits
    assign g = {3'b0, rgb565[10:5],  rgb565[10:9]};    // 6 -> 8 bits
    assign b = {3'b0, rgb565[4:0],   rgb565[4:2]};     // 5 -> 8 bits

    assign dark_max = loose ? DARK_LOOSE : DARK_STRICT;

    // "c dominates o": strict c > 2*o, loose 2*c > 3*o (c > 1.5*o)
    function automatic logic dom(input logic [10:0] c, input logic [10:0] o, input logic lz);
        return lz ? ((c << 1) > (o + (o << 1))) : (c > (o << 1));
    endfunction

    // RED is stricter: skin on this camera reaches about 2x, a real red object
    // is 3-5x. strict (SW3 down) c > 3*o, loose (SW3 up) c > 2*o.
    function automatic logic dom_red(input logic [10:0] c, input logic [10:0] o, input logic lz);
        return lz ? (c > (o << 1)) : (c > (o + (o << 1)));
    endfunction

    always_comb begin
        case (target_sel)
            2'b00:   hit = dom_red(r, g, loose) && dom_red(r, b, loose) && (r > MIN_BRIGHT);
            2'b01:   hit = dom(g, r, loose) && dom(g, b, loose) && (g > MIN_BRIGHT);
            2'b10:   hit = dom(b, r, loose) && dom(b, g, loose) && (b > MIN_BRIGHT);
            default: hit = (r < dark_max) && (g < dark_max) && (b < dark_max);
        endcase
    end
endmodule
