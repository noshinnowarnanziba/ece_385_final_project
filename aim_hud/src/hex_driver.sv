`timescale 1ns / 1ps
module hex_driver (
    input   logic           clk,
    input   logic           reset,

    input   logic   [3:0]   in[4],

    output  logic   [7:0]   hex_seg,
    output  logic   [3:0]   hex_grid
);

    module nibble_to_hex(
        input   logic   [3:0]   nibble,
        output  logic   [7:0]   hex
    );
        always_comb begin
        case(nibble)
            4'b0000 : hex = 8'b00111111;
            4'b0001 : hex = 8'b00000110;
            4'b0010 : hex = 8'b01011011;
            4'b0011 : hex = 8'b01001111;
            4'b0100 : hex = 8'b01100110;
            4'b0101 : hex = 8'b01101101;
            4'b0110 : hex = 8'b01111101;
            4'b0111 : hex = 8'b00000111;
            4'b1000 : hex = 8'b01111111;
            4'b1001 : hex = 8'b01101111;
            4'b1010 : hex = 8'b01110111;
            4'b1011 : hex = 8'b01111100;
            4'b1100 : hex = 8'b00111001;
            4'b1101 : hex = 8'b01011110;
            4'b1110 : hex = 8'b01111001;
            4'b1111 : hex = 8'b01110001;
        endcase
        end
    endmodule

    logic [7:0] hex [4];

    genvar digit;
    generate
        for(digit = 0; digit < 4; digit++) begin
            nibble_to_hex nibble_to_hex_(
                .nibble(in[digit]),
                .hex(hex[digit])
            );
        end
    endgenerate

    logic [16:0] scan_counter;

    always_ff @( posedge clk ) begin
        if (reset) begin
            scan_counter <= '0;
        end else begin
            scan_counter <= scan_counter + 1;
        end
    end

    always_comb begin
        if (reset) begin
            hex_grid = '1;
            hex_seg = '1;
        end else begin
            case (scan_counter [16:15])
            2'b00: begin
                hex_seg = ~hex[0];
                hex_grid = 4'b1110;
            end
            2'b01: begin
                hex_seg = ~hex[1];
                hex_grid = 4'b1101;
            end
            2'b10: begin
                hex_seg = ~hex[2];
                hex_grid = 4'b1011;
            end
            2'b11: begin
                hex_seg = ~hex[3];
                hex_grid = 4'b0111;
            end
            endcase
        end
    end

endmodule