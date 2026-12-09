`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// ov7670_regs.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// Register table written to the OV7670 at startup: VGA 640x480, RGB565,
// PCLK = XCLK (12.5 MHz from the top level -> about 15 fps).
//
// Each entry is {register, value}. Two special entries:
//   16'hFFF0 = wait 10 ms (needed after the soft reset)
//   16'hFFFF = end of table
//
// CITATION: register values come from the public OmniVision OV7670 datasheet /
// implementation guide and the open-source Linux ov7670 driver
// (drivers/media/i2c/ov7670.c, ov7670_default_regs + RGB565 format table).
// Cite this in the final report.
//------------------------------------------------------------------------------
module ov7670_regs (
    input  logic [7:0]  addr,
    input  logic        test_bars,   // 1 = camera sends its own 8 color bars
    input  logic        mirror,      // 1 = flip left/right
    input  logic        vflip,       // 1 = flip upside down
    // optional image-quality groups (1 = write the group; 0 = that entry is
    // replaced by a harmless COM8 write, so all-0 == the original table)
    //   [0] gamma curve       [1] auto-exposure tuning   [2] white-balance tuning
    //   [3] denoise/sharpen/saturation/flicker filter    [4] AGC ceiling 8x (brighter in dim light)
    input  logic [4:0]  tune,
    output logic [15:0] dout
);
    logic [7:0]  mvfp, scaling_ypsc;
    logic [15:0] entry;
    assign mvfp         = {2'b00, mirror, vflip, 4'h7};   // low bits 0x07 per Linux driver
    assign scaling_ypsc = test_bars ? 8'hB5 : 8'h35;      // bit 7 of 0x71 = color bar test pattern

    always_comb begin
        dout = entry;
        if      (addr == 8'd31 && tune[4])                    dout = 16'h14_28; // COM9: AGC ceiling 8x
        else if (addr >= 8'd62  && addr <= 8'd77  && !tune[0]) dout = 16'h13_E7;
        else if (addr >= 8'd78  && addr <= 8'd95  && !tune[1]) dout = 16'h13_E7;
        else if (addr >= 8'd96  && addr <= 8'd114 && !tune[2]) dout = 16'h13_E7;
        else if (addr >= 8'd115 && addr <= 8'd136 && !tune[3]) dout = 16'h13_E7;
    end

    always_comb begin
        case (addr)
            // ---- reset ----
            8'd0:  entry = 16'h12_80;   // COM7: soft reset all registers
            8'd1:  entry = 16'hFF_F0;   // wait 10 ms
            // ---- format and clock ----
            8'd2:  entry = 16'h12_04;   // COM7: VGA, RGB output
            8'd3:  entry = 16'h11_80;   // CLKRC: internal clock = XCLK (power-on value)
            8'd4:  entry = 16'h6B_0A;   // DBLV: PLL bypass (power-on value)
            8'd5:  entry = 16'h0C_00;   // COM3: no scaling / DCW
            8'd6:  entry = 16'h3E_00;   // COM14: normal PCLK
            8'd7:  entry = 16'h04_00;   // COM1: no CCIR656
            8'd8:  entry = 16'h40_D0;   // COM15: RGB565, full 00-FF range
            8'd9:  entry = 16'h8C_00;   // RGB444: off
            8'd10: entry = 16'h3A_04;   // TSLB: output byte order
            8'd11: entry = 16'h3D_C0;   // COM13: gamma on, UV saturation auto
            8'd12: entry = 16'h15_00;   // COM10: VSYNC active high, PCLK always on
            // ---- window for 640x480 ----
            8'd13: entry = 16'h17_13;   // HSTART
            8'd14: entry = 16'h18_01;   // HSTOP
            8'd15: entry = 16'h32_B6;   // HREF
            8'd16: entry = 16'h19_02;   // VSTART
            8'd17: entry = 16'h1A_7A;   // VSTOP
            8'd18: entry = 16'h03_0A;   // VREF
            // ---- scaling registers (also hold the test pattern bit) ----
            8'd19: entry = 16'h70_3A;   // SCALING_XSC
            8'd20: entry = {8'h71, scaling_ypsc}; // SCALING_YSC (+ color bars)
            8'd21: entry = 16'h72_11;   // SCALING_DCWCTR
            8'd22: entry = 16'h73_F0;   // SCALING_PCLK_DIV
            8'd23: entry = 16'hA2_02;   // SCALING_PCLK_DELAY
            // ---- color matrix for RGB ----
            8'd24: entry = 16'h4F_B3;   // MTX1
            8'd25: entry = 16'h50_B3;   // MTX2
            8'd26: entry = 16'h51_00;   // MTX3
            8'd27: entry = 16'h52_3D;   // MTX4
            8'd28: entry = 16'h53_A7;   // MTX5
            8'd29: entry = 16'h54_E4;   // MTX6
            8'd30: entry = 16'h58_9E;   // MTXS
            // ---- exposure / gain / white balance ----
            8'd31: entry = 16'h14_18;   // COM9: AGC ceiling 4x
            8'd32: entry = 16'h13_E7;   // COM8: fast AEC, AGC, AWB, AEC on
            // ---- "magic" reserved values from the Linux driver ----
            8'd33: entry = 16'h0E_61;
            8'd34: entry = 16'h0F_4B;
            8'd35: entry = 16'h16_02;
            8'd36: entry = {8'h1E, mvfp}; // MVFP: mirror / vflip
            8'd37: entry = 16'h21_02;
            8'd38: entry = 16'h22_91;
            8'd39: entry = 16'h29_07;
            8'd40: entry = 16'h33_0B;
            8'd41: entry = 16'h35_0B;
            8'd42: entry = 16'h37_1D;
            8'd43: entry = 16'h38_71;
            8'd44: entry = 16'h39_2A;
            8'd45: entry = 16'h3C_78;   // COM12
            8'd46: entry = 16'h4D_40;
            8'd47: entry = 16'h4E_20;
            8'd48: entry = 16'h69_00;   // GFIX
            8'd49: entry = 16'h74_10;
            8'd50: entry = 16'h8D_4F;
            8'd51: entry = 16'h8E_00;
            8'd52: entry = 16'h8F_00;
            8'd53: entry = 16'h90_00;
            8'd54: entry = 16'h91_00;
            8'd55: entry = 16'h96_00;
            8'd56: entry = 16'h9A_00;
            8'd57: entry = 16'hB0_84;   // fixes washed-out / wrong colors on many modules
            8'd58: entry = 16'hB1_0C;
            8'd59: entry = 16'hB2_0E;
            8'd60: entry = 16'hB3_82;
            8'd61: entry = 16'hB8_0A;
            // ==== optional image-quality groups (Linux ov7670 driver defaults) ====
            // [0] gamma curve: less flat / washed out
            8'd62:  entry = 16'h7A_20;  8'd63:  entry = 16'h7B_10;
            8'd64:  entry = 16'h7C_1E;  8'd65:  entry = 16'h7D_35;
            8'd66:  entry = 16'h7E_5A;  8'd67:  entry = 16'h7F_69;
            8'd68:  entry = 16'h80_76;  8'd69:  entry = 16'h81_80;
            8'd70:  entry = 16'h82_88;  8'd71:  entry = 16'h83_8F;
            8'd72:  entry = 16'h84_96;  8'd73:  entry = 16'h85_A3;
            8'd74:  entry = 16'h86_AF;  8'd75:  entry = 16'h87_C4;
            8'd76:  entry = 16'h88_D7;  8'd77:  entry = 16'h89_E8;
            // [1] auto-exposure targets (AEC off while written, back on at the end)
            8'd78:  entry = 16'h13_E0;  // COM8: AEC/AGC off
            8'd79:  entry = 16'h00_00;  // GAIN
            8'd80:  entry = 16'h10_00;  // AECH
            8'd81:  entry = 16'h0D_40;  // COM4
            8'd82:  entry = 16'hA5_05;  // BD50MAX
            8'd83:  entry = 16'hAB_07;  // BD60MAX
            8'd84:  entry = 16'h24_95;  // AEW: bright target
            8'd85:  entry = 16'h25_33;  // AEB: dark target
            8'd86:  entry = 16'h26_E3;  // VPT
            8'd87:  entry = 16'h9F_78;  // HAECC1..7: histogram AEC
            8'd88:  entry = 16'hA0_68;
            8'd89:  entry = 16'hA1_03;
            8'd90:  entry = 16'hA6_D8;
            8'd91:  entry = 16'hA7_D8;
            8'd92:  entry = 16'hA8_F0;
            8'd93:  entry = 16'hA9_90;
            8'd94:  entry = 16'hAA_94;
            8'd95:  entry = 16'h13_E7;  // COM8: AEC, AGC, AWB on
            // [2] white-balance tuning (color cast)
            8'd96:  entry = 16'h43_0A;  8'd97:  entry = 16'h44_F0;
            8'd98:  entry = 16'h45_34;  8'd99:  entry = 16'h46_58;
            8'd100: entry = 16'h47_28;  8'd101: entry = 16'h48_3A;
            8'd102: entry = 16'h59_88;  8'd103: entry = 16'h5A_88;
            8'd104: entry = 16'h5B_44;  8'd105: entry = 16'h5C_67;
            8'd106: entry = 16'h5D_49;  8'd107: entry = 16'h5E_0E;
            8'd108: entry = 16'h6C_0A;  8'd109: entry = 16'h6D_55;
            8'd110: entry = 16'h6E_11;  8'd111: entry = 16'h6F_9F;
            8'd112: entry = 16'h6A_40;  // G gain
            8'd113: entry = 16'h01_40;  // BLUE gain
            8'd114: entry = 16'h02_60;  // RED gain
            // [3] denoise / sharpen / saturation / 50-60 Hz flicker filter
            8'd115: entry = 16'h41_38;  // COM16: AWB gain, auto denoise, auto edge enhance
            8'd116: entry = 16'h3F_00;  // EDGE
            8'd117: entry = 16'h75_05;
            8'd118: entry = 16'h76_E1;
            8'd119: entry = 16'h4C_00;  // DNSTH
            8'd120: entry = 16'h77_01;
            8'd121: entry = 16'h4B_09;
            8'd122: entry = 16'hC9_60;  // saturation control
            8'd123: entry = 16'h56_40;  // contrast
            8'd124: entry = 16'h34_11;
            8'd125: entry = 16'h3B_12;  // COM11: auto 50/60 Hz banding filter
            8'd126: entry = 16'hA4_88;
            8'd127: entry = 16'h97_30;
            8'd128: entry = 16'h98_20;
            8'd129: entry = 16'h99_30;
            8'd130: entry = 16'h9B_29;
            8'd131: entry = 16'h9C_03;
            8'd132: entry = 16'h9D_4C;  // BD50ST
            8'd133: entry = 16'h9E_3F;  // BD60ST
            8'd134: entry = 16'h78_04;
            8'd135: entry = 16'h3D_C0;  // COM13: gamma + UV sat (RGB565 value, re-applied)
            8'd136: entry = 16'h13_E7;  // COM8: AEC, AGC, AWB on
            default: entry = 16'hFF_FF; // end of table
        endcase
    end
endmodule
