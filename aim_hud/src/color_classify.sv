`timescale 1ns / 1ps
module color_classify (
    input  logic [15:0] rgb565,
    input  logic [1:0]  target_sel,
    input  logic        loose,
    output logic        hit
);
    localparam logic [10:0] DARK_STRICT = 11'd40;
    localparam logic [10:0] DARK_LOOSE  = 11'd70;
    localparam logic [10:0] MIN_BRIGHT  = 11'd60;

    logic [10:0] red, green, blue, dark_limit;

    assign red = {3'b0, rgb565[15:11], rgb565[15:13]};
    assign green = {3'b0, rgb565[10:5],  rgb565[10:9]};
    assign blue = {3'b0, rgb565[4:0],   rgb565[4:2]};

    assign dark_limit = loose ? DARK_LOOSE : DARK_STRICT;

    function automatic logic dominates(input logic [10:0] chan, input logic [10:0] other, input logic is_loose);
        return is_loose ? ((chan << 1) > (other + (other << 1))) : (chan > (other << 1));
    endfunction

    function automatic logic dominates_red(input logic [10:0] chan, input logic [10:0] other, input logic is_loose);
        return is_loose ? (chan > (other << 1)) : (chan > (other + (other << 1)));
    endfunction

    always_comb begin
        case (target_sel)
            2'b00:   hit = dominates_red(red, green, loose) && dominates_red(red, blue, loose) && (red > MIN_BRIGHT);
            2'b01:   hit = dominates(green, red, loose) && dominates(green, blue, loose) && (green > MIN_BRIGHT);
            2'b10:   hit = dominates(blue, red, loose) && dominates(blue, green, loose) && (blue > MIN_BRIGHT);
            default: hit = (red < dark_limit) && (green < dark_limit) && (blue < dark_limit);
        endcase
    end
endmodule
