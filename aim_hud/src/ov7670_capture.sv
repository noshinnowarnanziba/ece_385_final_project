`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// ov7670_capture.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// NOISE-TOLERANT VERSION: PCLK is NOT used as a clock. Everything runs on the
// 100 MHz system clock, which samples PCLK/HREF/VSYNC/D about 8 times per
// camera pixel clock (PCLK = 12.5 MHz, set by CLKRC in ov7670_regs).
// A PCLK rising edge only counts if PCLK was low for 2 samples and then high
// for 2 samples, so ringing / glitches on jumper wires (< ~20 ns) are ignored.
// Data is taken from the same delayed samples ~20 ns after the real edge,
// safely inside the window where the camera holds D steady.
//
// The camera sends 640x480 pixels, two bytes per pixel, while HREF is high;
// VSYNC is high between frames. We keep every 2nd pixel of every 2nd line
// -> 320x240, written to the frame buffer as RGB565.
//
//   RGB mode  : pixel = {byte0, byte1} = RGB565
//   gray mode : use one byte as brightness (works with the camera's power-on
//               YUV output, so you get a picture even before SCCB works)
//   byte_sel  : swaps the two bytes (RGB) / picks the other byte (gray)
//
// Also measures lines per frame (expect 480 = 0x1E0) and bytes per line
// (expect 1280 = 0x500). The detection block taps pix_valid/pix_*.
//------------------------------------------------------------------------------
module ov7670_capture (
    input  logic        clk,              // 100 MHz system clock
    input  logic        pclk,             // camera pins (asynchronous)
    input  logic [7:0]  d,
    input  logic        href,
    input  logic        vsync,
    input  logic        gray_mode,        // switches (already synced to clk)
    input  logic        byte_sel,

    // frame buffer write port (320x240), clk domain
    output logic        we,
    output logic [16:0] waddr,
    output logic [15:0] wdata,            // RGB565

    // stream tap for the detection block (one pulse per stored pixel)
    output logic        pix_valid,
    output logic [8:0]  pix_x,            // 0..319
    output logic [7:0]  pix_y,            // 0..239
    output logic [15:0] pix_raw,          // full 16-bit pixel (RGB565 in RGB mode)
    output logic        frame_start,      // 1-cycle pulse at VSYNC rising edge

    // diagnostics
    output logic        pclk_tick,        // 1-cycle pulse per accepted PCLK edge
    output logic [11:0] lines_per_frame,
    output logic [11:0] bytes_per_line
);
    //--------------------------------------------------------------------------
    // Synchronize all camera pins (2 flops), then a short history for PCLK
    //--------------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) logic [10:0] s1, s2;   // {vsync, href, pclk, d[7:0]}
    logic [3:0]  pclk_hist;                         // newest in bit 0
    logic [7:0]  d_h1, d_h2;                        // data delayed to match
    logic        href_h1, href_h2, vs_h1, vs_h2;
    logic        strobe;

    always_ff @(posedge clk) begin
        s1 <= {vsync, href, pclk, d};
        s2 <= s1;
        pclk_hist <= {pclk_hist[2:0], s2[8]};
        d_h1 <= s2[7:0];  d_h2 <= d_h1;
        href_h1 <= s2[9]; href_h2 <= href_h1;
        vs_h1 <= s2[10];  vs_h2 <= vs_h1;
    end

    // 0,0 then 1,1 (oldest -> newest) = one clean rising edge
    assign strobe    = (pclk_hist == 4'b0011);
    assign pclk_tick = strobe;

    // values the camera put out for this edge (sampled 1 clock after it
    // first looked high, i.e. well after the edge, well before the next change)
    logic [7:0] d_e;
    logic       href_e, vs_e;
    assign d_e    = d_h2;
    assign href_e = href_h2;
    assign vs_e   = vs_h2;

    //--------------------------------------------------------------------------
    // Pixel assembly - only advances on accepted PCLK edges
    //--------------------------------------------------------------------------
    logic        href_q = 1'b0, vs_q = 1'b0;
    logic        phase = 1'b0;          // 0 = first byte of a pixel, 1 = second
    logic [7:0]  byte0;
    logic [10:0] x = '0;                // pixel within the line
    logic [9:0]  y = '0;                // line within the frame
    logic [11:0] line_cnt = '0, byte_cnt = '0;

    logic [15:0] p16;
    logic [7:0]  gray;
    logic [15:0] px565;                 // full RGB565 pixel stored in the frame buffer

    assign p16   = byte_sel ? {d_e, byte0} : {byte0, d_e};
    assign gray  = byte_sel ? d_e : byte0;
    assign px565 = gray_mode ? {gray[7:3], gray[7:2], gray[7:3]} : p16;

    always_ff @(posedge clk) begin
        we          <= 1'b0;
        pix_valid   <= 1'b0;
        frame_start <= 1'b0;

        if (strobe) begin
            href_q <= href_e;
            vs_q   <= vs_e;

            if (vs_e) begin                              // between frames
                x     <= '0;
                y     <= '0;
                phase <= 1'b0;
                if (!vs_q) begin                         // VSYNC rising edge
                    frame_start     <= 1'b1;
                    lines_per_frame <= line_cnt;
                    line_cnt        <= '0;
                end
            end else begin
                if (href_e) begin                        // a byte is on the bus
                    byte_cnt <= byte_cnt + 1'b1;
                    if (!phase) begin
                        byte0 <= d_e;
                    end else begin
                        // keep every 2nd pixel of every 2nd line: 640x480 -> 320x240
                        if (!x[0] && !y[0] && x < 11'd640 && y < 10'd480) begin
                            we        <= 1'b1;
                            // (y/2)*320 + x/2 == (y/2)*256 + (y/2)*64 + x/2
                            waddr     <= {1'b0, y[8:1], 8'b0} + {3'b0, y[8:1], 6'b0} + {7'b0, x[10:1]};
                            wdata     <= px565;
                            pix_valid <= 1'b1;
                            pix_x     <= x[9:1];
                            pix_y     <= y[8:1];
                            pix_raw   <= p16;
                        end
                        x <= x + 1'b1;
                    end
                    phase <= ~phase;
                end
                if (href_q && !href_e) begin             // end of a line
                    x              <= '0;
                    phase          <= 1'b0;
                    y              <= y + 1'b1;
                    line_cnt       <= line_cnt + 1'b1;
                    bytes_per_line <= byte_cnt;
                    byte_cnt       <= '0;
                end
            end
        end
    end
endmodule
