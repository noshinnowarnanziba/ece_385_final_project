`timescale 1ns / 1ps
module clk_gen (
    input  logic clk_100,
    input  logic reset,
    output logic clk_25,
    output logic clk_125,
    output logic locked
);
    logic clkfb, clkfb_buf, clk25_unbuf, clk125_unbuf;

    MMCME2_BASE #(
        .BANDWIDTH        ("OPTIMIZED"),
        .CLKIN1_PERIOD    (10.0),
        .DIVCLK_DIVIDE    (1),
        .CLKFBOUT_MULT_F  (10.0),
        .CLKOUT0_DIVIDE_F (40.0),
        .CLKOUT1_DIVIDE   (8)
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
