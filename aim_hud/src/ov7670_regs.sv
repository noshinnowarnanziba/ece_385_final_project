`timescale 1ns / 1ps
module ov7670_regs (
    input  logic [7:0]  addr,
    input  logic        test_bars,
    input  logic        mirror,
    input  logic        vflip,
    input  logic [4:0]  tune,
    output logic [15:0] dout
);
    logic [7:0]  mvfp, ypsc_value;
    logic [15:0] table_entry;
    assign mvfp         = {2'b00, mirror, vflip, 4'h7};
    assign ypsc_value = test_bars ? 8'hB5 : 8'h35;

    always_comb begin
        dout = table_entry;
        if      (addr == 8'd31 && tune[4])                    dout = 16'h14_28;
        else if (addr >= 8'd62  && addr <= 8'd77  && !tune[0]) dout = 16'h13_E7;
        else if (addr >= 8'd78  && addr <= 8'd95  && !tune[1]) dout = 16'h13_E7;
        else if (addr >= 8'd96  && addr <= 8'd114 && !tune[2]) dout = 16'h13_E7;
        else if (addr >= 8'd115 && addr <= 8'd136 && !tune[3]) dout = 16'h13_E7;
    end

    always_comb begin
        case (addr)
            8'd0:  table_entry = 16'h12_80;
            8'd1:  table_entry = 16'hFF_F0;
            8'd2:  table_entry = 16'h12_04;
            8'd3:  table_entry = 16'h11_80;
            8'd4:  table_entry = 16'h6B_0A;
            8'd5:  table_entry = 16'h0C_00;
            8'd6:  table_entry = 16'h3E_00;
            8'd7:  table_entry = 16'h04_00;
            8'd8:  table_entry = 16'h40_D0;
            8'd9:  table_entry = 16'h8C_00;
            8'd10: table_entry = 16'h3A_04;
            8'd11: table_entry = 16'h3D_C0;
            8'd12: table_entry = 16'h15_00;
            8'd13: table_entry = 16'h17_13;
            8'd14: table_entry = 16'h18_01;
            8'd15: table_entry = 16'h32_B6;
            8'd16: table_entry = 16'h19_02;
            8'd17: table_entry = 16'h1A_7A;
            8'd18: table_entry = 16'h03_0A;
            8'd19: table_entry = 16'h70_3A;
            8'd20: table_entry = {8'h71, ypsc_value};
            8'd21: table_entry = 16'h72_11;
            8'd22: table_entry = 16'h73_F0;
            8'd23: table_entry = 16'hA2_02;
            8'd24: table_entry = 16'h4F_B3;
            8'd25: table_entry = 16'h50_B3;
            8'd26: table_entry = 16'h51_00;
            8'd27: table_entry = 16'h52_3D;
            8'd28: table_entry = 16'h53_A7;
            8'd29: table_entry = 16'h54_E4;
            8'd30: table_entry = 16'h58_9E;
            8'd31: table_entry = 16'h14_18;
            8'd32: table_entry = 16'h13_E7;
            8'd33: table_entry = 16'h0E_61;
            8'd34: table_entry = 16'h0F_4B;
            8'd35: table_entry = 16'h16_02;
            8'd36: table_entry = {8'h1E, mvfp};
            8'd37: table_entry = 16'h21_02;
            8'd38: table_entry = 16'h22_91;
            8'd39: table_entry = 16'h29_07;
            8'd40: table_entry = 16'h33_0B;
            8'd41: table_entry = 16'h35_0B;
            8'd42: table_entry = 16'h37_1D;
            8'd43: table_entry = 16'h38_71;
            8'd44: table_entry = 16'h39_2A;
            8'd45: table_entry = 16'h3C_78;
            8'd46: table_entry = 16'h4D_40;
            8'd47: table_entry = 16'h4E_20;
            8'd48: table_entry = 16'h69_00;
            8'd49: table_entry = 16'h74_10;
            8'd50: table_entry = 16'h8D_4F;
            8'd51: table_entry = 16'h8E_00;
            8'd52: table_entry = 16'h8F_00;
            8'd53: table_entry = 16'h90_00;
            8'd54: table_entry = 16'h91_00;
            8'd55: table_entry = 16'h96_00;
            8'd56: table_entry = 16'h9A_00;
            8'd57: table_entry = 16'hB0_84;
            8'd58: table_entry = 16'hB1_0C;
            8'd59: table_entry = 16'hB2_0E;
            8'd60: table_entry = 16'hB3_82;
            8'd61: table_entry = 16'hB8_0A;
            8'd62:  table_entry = 16'h7A_20;  8'd63:  table_entry = 16'h7B_10;
            8'd64:  table_entry = 16'h7C_1E;  8'd65:  table_entry = 16'h7D_35;
            8'd66:  table_entry = 16'h7E_5A;  8'd67:  table_entry = 16'h7F_69;
            8'd68:  table_entry = 16'h80_76;  8'd69:  table_entry = 16'h81_80;
            8'd70:  table_entry = 16'h82_88;  8'd71:  table_entry = 16'h83_8F;
            8'd72:  table_entry = 16'h84_96;  8'd73:  table_entry = 16'h85_A3;
            8'd74:  table_entry = 16'h86_AF;  8'd75:  table_entry = 16'h87_C4;
            8'd76:  table_entry = 16'h88_D7;  8'd77:  table_entry = 16'h89_E8;
            8'd78:  table_entry = 16'h13_E0;
            8'd79:  table_entry = 16'h00_00;
            8'd80:  table_entry = 16'h10_00;
            8'd81:  table_entry = 16'h0D_40;
            8'd82:  table_entry = 16'hA5_05;
            8'd83:  table_entry = 16'hAB_07;
            8'd84:  table_entry = 16'h24_95;
            8'd85:  table_entry = 16'h25_33;
            8'd86:  table_entry = 16'h26_E3;
            8'd87:  table_entry = 16'h9F_78;
            8'd88:  table_entry = 16'hA0_68;
            8'd89:  table_entry = 16'hA1_03;
            8'd90:  table_entry = 16'hA6_D8;
            8'd91:  table_entry = 16'hA7_D8;
            8'd92:  table_entry = 16'hA8_F0;
            8'd93:  table_entry = 16'hA9_90;
            8'd94:  table_entry = 16'hAA_94;
            8'd95:  table_entry = 16'h13_E7;
            8'd96:  table_entry = 16'h43_0A;  8'd97:  table_entry = 16'h44_F0;
            8'd98:  table_entry = 16'h45_34;  8'd99:  table_entry = 16'h46_58;
            8'd100: table_entry = 16'h47_28;  8'd101: table_entry = 16'h48_3A;
            8'd102: table_entry = 16'h59_88;  8'd103: table_entry = 16'h5A_88;
            8'd104: table_entry = 16'h5B_44;  8'd105: table_entry = 16'h5C_67;
            8'd106: table_entry = 16'h5D_49;  8'd107: table_entry = 16'h5E_0E;
            8'd108: table_entry = 16'h6C_0A;  8'd109: table_entry = 16'h6D_55;
            8'd110: table_entry = 16'h6E_11;  8'd111: table_entry = 16'h6F_9F;
            8'd112: table_entry = 16'h6A_40;
            8'd113: table_entry = 16'h01_40;
            8'd114: table_entry = 16'h02_60;
            8'd115: table_entry = 16'h41_38;
            8'd116: table_entry = 16'h3F_00;
            8'd117: table_entry = 16'h75_05;
            8'd118: table_entry = 16'h76_E1;
            8'd119: table_entry = 16'h4C_00;
            8'd120: table_entry = 16'h77_01;
            8'd121: table_entry = 16'h4B_09;
            8'd122: table_entry = 16'hC9_60;
            8'd123: table_entry = 16'h56_40;
            8'd124: table_entry = 16'h34_11;
            8'd125: table_entry = 16'h3B_12;
            8'd126: table_entry = 16'hA4_88;
            8'd127: table_entry = 16'h97_30;
            8'd128: table_entry = 16'h98_20;
            8'd129: table_entry = 16'h99_30;
            8'd130: table_entry = 16'h9B_29;
            8'd131: table_entry = 16'h9C_03;
            8'd132: table_entry = 16'h9D_4C;
            8'd133: table_entry = 16'h9E_3F;
            8'd134: table_entry = 16'h78_04;
            8'd135: table_entry = 16'h3D_C0;
            8'd136: table_entry = 16'h13_E7;
            default: table_entry = 16'hFF_FF;
        endcase
    end
endmodule
