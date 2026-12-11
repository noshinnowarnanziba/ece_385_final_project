`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// clk_gen.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// Makes the two video clocks from the 100 MHz board oscillator with one MMCM:
//   clk_25  : 25 MHz  -> HDMI pixel clock (camera XCLK = clk_25 / 2, made in top)
//   clk_125 : 125 MHz -> HDMI 10:1 serializer (5x pixel clock, DDR)
//
// VCO = 100 MHz * 10 = 1000 MHz (legal range on Spartan-7 -1 is 600-1200 MHz)
// Uses the MMCM primitive directly so no Clocking Wizard IP is needed.
//------------------------------------------------------------------------------
module clk_gen (
    input  logic clk_100,
    input  logic reset,      // active high
    output logic clk_25,
    output logic clk_125,
    output logic locked
);
    logic clkfb, clkfb_buf, clk25_unbuf, clk125_unbuf;

    MMCME2_BASE #(
        .BANDWIDTH        ("OPTIMIZED"),
        .CLKIN1_PERIOD    (10.0),     // 100 MHz in
        .DIVCLK_DIVIDE    (1),
        .CLKFBOUT_MULT_F  (10.0),     // VCO = 1000 MHz
        .CLKOUT0_DIVIDE_F (40.0),     // 25 MHz
        .CLKOUT1_DIVIDE   (8)         // 125 MHz
    ) mmcm_i (
        .CLKIN1   (clk_100),
        .CLKFBIN  (clkfb_buf),
        .CLKFBOUT (clkfb),
        .CLKFBOUTB(),
        .CLKOUT0  (clk25_unbuf),
        .CLKOUT0B (),
        .CLKOUT1  (clk125_unbuf),
        .CLKOUT1B (),
        .CLKOUT2  (), .CLKOUT2B(),
        .CLKOUT3  (), .CLKOUT3B(),
        .CLKOUT4  (), .CLKOUT5 (), .CLKOUT6(),
        .LOCKED   (locked),
        .PWRDWN   (1'b0),
        .RST      (reset)
    );

    BUFG bufg_fb  (.I(clkfb),        .O(clkfb_buf));
    BUFG bufg_25  (.I(clk25_unbuf),  .O(clk_25));
    BUFG bufg_125 (.I(clk125_unbuf), .O(clk_125));

endmodule
