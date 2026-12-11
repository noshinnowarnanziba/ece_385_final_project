`timescale 1ns / 1ps
module ov7670_capture (
    input  logic        clk,
    input  logic        pclk,
    input  logic [7:0]  d,
    input  logic        href,
    input  logic        vsync,
    input  logic        gray_mode,
    input  logic        byte_sel,

    output logic        we,
    output logic [16:0] waddr,
    output logic [15:0] wdata,

    output logic        pix_valid,
    output logic [8:0]  pix_x,
    output logic [7:0]  pix_y,
    output logic [15:0] pix_raw,
    output logic        frame_start,

    output logic        pclk_tick,
    output logic [11:0] lines_per_frame,
    output logic [11:0] bytes_per_line
);
    (* ASYNC_REG = "TRUE" *) logic [10:0] cam_sync1, cam_sync2;
    logic [3:0]  pclk_history;
    logic [7:0]  data_dly1, data_dly2;
    logic        href_dly1, href_dly2, vsync_dly1, vsync_dly2;
    logic        pclk_rise;

    always_ff @(posedge clk) begin
        cam_sync1 <= {vsync, href, pclk, d};
        cam_sync2 <= cam_sync1;
        pclk_history <= {pclk_history[2:0], cam_sync2[8]};
        data_dly1 <= cam_sync2[7:0];  data_dly2 <= data_dly1;
        href_dly1 <= cam_sync2[9]; href_dly2 <= href_dly1;
        vsync_dly1 <= cam_sync2[10];  vsync_dly2 <= vsync_dly1;
    end

    assign pclk_rise    = (pclk_history == 4'b0011);
    assign pclk_tick = pclk_rise;

    logic [7:0] cam_byte;
    logic       cam_href, cam_vsync;
    assign cam_byte    = data_dly2;
    assign cam_href = href_dly2;
    assign cam_vsync   = vsync_dly2;

    logic        href_prev = 1'b0, vsync_prev = 1'b0;
    logic        second_byte = 1'b0;
    logic [7:0]  first_byte;
    logic [10:0] col = '0;
    logic [9:0]  row = '0;
    logic [11:0] line_count = '0, byte_count = '0;

    logic [15:0] pixel16;
    logic [7:0]  gray_level;
    logic [15:0] pixel_rgb565;

    assign pixel16   = byte_sel ? {cam_byte, first_byte} : {first_byte, cam_byte};
    assign gray_level  = byte_sel ? cam_byte : first_byte;
    assign pixel_rgb565 = gray_mode ? {gray_level[7:3], gray_level[7:2], gray_level[7:3]} : pixel16;

    always_ff @(posedge clk) begin
        we          <= 1'b0;
        pix_valid   <= 1'b0;
        frame_start <= 1'b0;

        if (pclk_rise) begin
            href_prev <= cam_href;
            vsync_prev   <= cam_vsync;

            if (cam_vsync) begin
                col     <= '0;
                row     <= '0;
                second_byte <= 1'b0;
                if (!vsync_prev) begin
                    frame_start     <= 1'b1;
                    lines_per_frame <= line_count;
                    line_count        <= '0;
                end
            end else begin
                if (cam_href) begin
                    byte_count <= byte_count + 1'b1;
                    if (!second_byte) begin
                        first_byte <= cam_byte;
                    end else begin
                        if (!col[0] && !row[0] && col < 11'd640 && row < 10'd480) begin
                            we        <= 1'b1;
                            waddr     <= {1'b0, row[8:1], 8'b0} + {3'b0, row[8:1], 6'b0} + {7'b0, col[10:1]};
                            wdata     <= pixel_rgb565;
                            pix_valid <= 1'b1;
                            pix_x     <= col[9:1];
                            pix_y     <= row[8:1];
                            pix_raw   <= pixel16;
                        end
                        col <= col + 1'b1;
                    end
                    second_byte <= ~second_byte;
                end
                if (href_prev && !cam_href) begin
                    col              <= '0;
                    second_byte          <= 1'b0;
                    row              <= row + 1'b1;
                    line_count       <= line_count + 1'b1;
                    bytes_per_line <= byte_count;
                    byte_count       <= '0;
                end
            end
        end
    end
endmodule
