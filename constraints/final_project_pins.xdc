#-------------------------------------------------------------------------------
# final_project_pins.xdc - ECE 385 Final Project (Vision Tracking Turret)
# Use together with the Lab 7 XDC (mb_usb_hdmi_top.xdc), which already has
# Clk, reset_rtl_0, UART and HDMI.
#
# Pmod pins were checked against the Urbana schematic (sheet 5 + FPGA sheet).
# NOTE: Real Digital's own Urbana XDC is WRONG for Pmod B pins 3/4 (it repeats
# H13/H14 from Pmod A). The real pins are K14 (JB2_P) and J15 (JB2_N).
#
# Pmod pin numbering (looking at the board): top row 1 2 3 4 GND VCC,
#                                             bottom row 7 8 9 10 GND VCC
# Check which of pins 5/6 is GND vs 3.3V on the silkscreen before powering.
#-------------------------------------------------------------------------------

## ---------------- OV7670 data bus on Pmod A ----------------
set_property -dict {PACKAGE_PIN F14 IOSTANDARD LVCMOS33} [get_ports {cam_d[0]}]   ;# JA pin 1
set_property -dict {PACKAGE_PIN F15 IOSTANDARD LVCMOS33} [get_ports {cam_d[1]}]   ;# JA pin 2
set_property -dict {PACKAGE_PIN H13 IOSTANDARD LVCMOS33} [get_ports {cam_d[2]}]   ;# JA pin 3
set_property -dict {PACKAGE_PIN H14 IOSTANDARD LVCMOS33} [get_ports {cam_d[3]}]   ;# JA pin 4
set_property -dict {PACKAGE_PIN J13 IOSTANDARD LVCMOS33} [get_ports {cam_d[4]}]   ;# JA pin 7
set_property -dict {PACKAGE_PIN J14 IOSTANDARD LVCMOS33} [get_ports {cam_d[5]}]   ;# JA pin 8
set_property -dict {PACKAGE_PIN E14 IOSTANDARD LVCMOS33} [get_ports {cam_d[6]}]   ;# JA pin 9
set_property -dict {PACKAGE_PIN E15 IOSTANDARD LVCMOS33} [get_ports {cam_d[7]}]   ;# JA pin 10

## ---------------- OV7670 control on Pmod B ----------------
set_property -dict {PACKAGE_PIN H18 IOSTANDARD LVCMOS33} [get_ports cam_pclk]     ;# JB pin 1  (PLK)
set_property -dict {PACKAGE_PIN G18 IOSTANDARD LVCMOS33} [get_ports cam_href]     ;# JB pin 2  (HS)
set_property -dict {PACKAGE_PIN K14 IOSTANDARD LVCMOS33} [get_ports cam_vsync]    ;# JB pin 3  (VS)
set_property -dict {PACKAGE_PIN J15 IOSTANDARD LVCMOS33} [get_ports cam_xclk]     ;# JB pin 4  (XLK)
set_property -dict {PACKAGE_PIN H16 IOSTANDARD LVCMOS33} [get_ports cam_scl]      ;# JB pin 7  (SCL)
set_property -dict {PACKAGE_PIN H17 IOSTANDARD LVCMOS33 PULLUP TRUE} [get_ports cam_sda] ;# JB pin 8 (SDA)
set_property -dict {PACKAGE_PIN K16 IOSTANDARD LVCMOS33} [get_ports step_a]       ;# JB pin 9  -> stepper ULN2003 IN1 (+74HC04 -> IN3); camera RET now on 3V3
set_property -dict {PACKAGE_PIN J16 IOSTANDARD LVCMOS33} [get_ports step_b]       ;# JB pin 10 -> stepper ULN2003 IN2 (+74HC04 -> IN4); camera PWDN now on GND

## PCLK is NOT used as a clock: ov7670_capture oversamples PCLK, HREF, VSYNC
## and D with the 100 MHz clock through 2-flop synchronizers. These inputs are
## asynchronous, so there is no meaningful timing path to check from the pins.
set_false_path -from [get_ports {cam_pclk cam_href cam_vsync cam_d[*]}]

## ---------------- Buttons / switches (bank is 2.5 V) ----------------
set_property -dict {PACKAGE_PIN J1 IOSTANDARD LVCMOS25} [get_ports btn1]
set_property -dict {PACKAGE_PIN G2 IOSTANDARD LVCMOS25} [get_ports btn2]       ;# BTN2: flip tilt direction
set_property -dict {PACKAGE_PIN H2 IOSTANDARD LVCMOS25} [get_ports btn3]       ;# BTN3: flip pan direction
set_property -dict {PACKAGE_PIN G1 IOSTANDARD LVCMOS25} [get_ports {sw[0]}]    ;# ARM (fire allowed)
set_property -dict {PACKAGE_PIN F2 IOSTANDARD LVCMOS25} [get_ports {sw[1]}]    ;# tilt tracking on
set_property -dict {PACKAGE_PIN F1 IOSTANDARD LVCMOS25} [get_ports {sw[2]}]
set_property -dict {PACKAGE_PIN E2 IOSTANDARD LVCMOS25} [get_ports {sw[3]}]
set_property -dict {PACKAGE_PIN E1 IOSTANDARD LVCMOS25} [get_ports {sw[4]}]
set_property -dict {PACKAGE_PIN D2 IOSTANDARD LVCMOS25} [get_ports {sw[5]}]
set_property -dict {PACKAGE_PIN D1 IOSTANDARD LVCMOS25} [get_ports {sw[6]}]
set_property -dict {PACKAGE_PIN C2 IOSTANDARD LVCMOS25} [get_ports {sw[7]}]
set_property -dict {PACKAGE_PIN B2 IOSTANDARD LVCMOS25} [get_ports {sw[8]}]    ;# target color bit 0
set_property -dict {PACKAGE_PIN A4 IOSTANDARD LVCMOS25} [get_ports {sw[9]}]    ;# target color bit 1
set_property -dict {PACKAGE_PIN A5 IOSTANDARD LVCMOS25} [get_ports {sw[10]}]   ;# TEST: tilt sweep
set_property -dict {PACKAGE_PIN A6 IOSTANDARD LVCMOS25} [get_ports {sw[11]}]   ;# TEST: pan sweep
set_property -dict {PACKAGE_PIN C7 IOSTANDARD LVCMOS25} [get_ports {sw[12]}]   ;# hex = target numbers
set_property -dict {PACKAGE_PIN A7 IOSTANDARD LVCMOS25} [get_ports {sw[13]}]   ;# TEST: pusher (needs SW0)
set_property -dict {PACKAGE_PIN B7 IOSTANDARD LVCMOS25} [get_ports {sw[14]}]   ;# TEST: flywheel (needs SW0)
set_property -dict {PACKAGE_PIN A8 IOSTANDARD LVCMOS25} [get_ports {sw[15]}]   ;# TEST MODE on

## ---------------- Turret on the Urbana servo header, SIG row (pins from course Lab 6 XDC: servo0..2) ----------------
set_property -dict {PACKAGE_PIN L18 IOSTANDARD LVCMOS33} [get_ports servo_tilt]   ;# S0: tilt servo (DS3218)
set_property -dict {PACKAGE_PIN M14 IOSTANDARD LVCMOS33} [get_ports servo_push]   ;# S3: unused (was pusher servo; SERVO3 suspected bad)
set_property -dict {PACKAGE_PIN N14 IOSTANDARD LVCMOS33} [get_ports fly_gate]     ;# S2: flywheel MOSFET gates
set_property -dict {PACKAGE_PIN L17 IOSTANDARD LVCMOS33} [get_ports servo_pan]    ;# S1: pan servo (moved from SERVO3)

## ---------------- LEDs ----------------
set_property -dict {PACKAGE_PIN C13 IOSTANDARD LVCMOS33} [get_ports {led[0]}]
set_property -dict {PACKAGE_PIN C14 IOSTANDARD LVCMOS33} [get_ports {led[1]}]
set_property -dict {PACKAGE_PIN D14 IOSTANDARD LVCMOS33} [get_ports {led[2]}]
set_property -dict {PACKAGE_PIN D15 IOSTANDARD LVCMOS33} [get_ports {led[3]}]
set_property -dict {PACKAGE_PIN D16 IOSTANDARD LVCMOS33} [get_ports {led[4]}]
set_property -dict {PACKAGE_PIN F18 IOSTANDARD LVCMOS33} [get_ports {led[5]}]
set_property -dict {PACKAGE_PIN E17 IOSTANDARD LVCMOS33} [get_ports {led[6]}]
set_property -dict {PACKAGE_PIN D17 IOSTANDARD LVCMOS33} [get_ports {led[7]}]
set_property -dict {PACKAGE_PIN C17 IOSTANDARD LVCMOS33} [get_ports {led[8]}]
set_property -dict {PACKAGE_PIN B18 IOSTANDARD LVCMOS33} [get_ports {led[9]}]   ;# tilt direction flipped
set_property -dict {PACKAGE_PIN A17 IOSTANDARD LVCMOS33} [get_ports {led[10]}]  ;# pan direction flipped
set_property -dict {PACKAGE_PIN B17 IOSTANDARD LVCMOS33} [get_ports {led[11]}]  ;# test mode

## ---------------- Hex displays (same pins as Lab 6) ----------------
set_property -dict {PACKAGE_PIN G6 IOSTANDARD LVCMOS25} [get_ports {hex_gridA[0]}]
set_property -dict {PACKAGE_PIN H6 IOSTANDARD LVCMOS25} [get_ports {hex_gridA[1]}]
set_property -dict {PACKAGE_PIN C3 IOSTANDARD LVCMOS25} [get_ports {hex_gridA[2]}]
set_property -dict {PACKAGE_PIN B3 IOSTANDARD LVCMOS25} [get_ports {hex_gridA[3]}]
set_property -dict {PACKAGE_PIN E6 IOSTANDARD LVCMOS25} [get_ports {hex_segA[0]}]
set_property -dict {PACKAGE_PIN B4 IOSTANDARD LVCMOS25} [get_ports {hex_segA[1]}]
set_property -dict {PACKAGE_PIN D5 IOSTANDARD LVCMOS25} [get_ports {hex_segA[2]}]
set_property -dict {PACKAGE_PIN C5 IOSTANDARD LVCMOS25} [get_ports {hex_segA[3]}]
set_property -dict {PACKAGE_PIN D7 IOSTANDARD LVCMOS25} [get_ports {hex_segA[4]}]
set_property -dict {PACKAGE_PIN D6 IOSTANDARD LVCMOS25} [get_ports {hex_segA[5]}]
set_property -dict {PACKAGE_PIN C4 IOSTANDARD LVCMOS25} [get_ports {hex_segA[6]}]
set_property -dict {PACKAGE_PIN B5 IOSTANDARD LVCMOS25} [get_ports {hex_segA[7]}]
set_property -dict {PACKAGE_PIN E4 IOSTANDARD LVCMOS25} [get_ports {hex_gridB[0]}]
set_property -dict {PACKAGE_PIN E3 IOSTANDARD LVCMOS25} [get_ports {hex_gridB[1]}]
set_property -dict {PACKAGE_PIN F5 IOSTANDARD LVCMOS25} [get_ports {hex_gridB[2]}]
set_property -dict {PACKAGE_PIN H5 IOSTANDARD LVCMOS25} [get_ports {hex_gridB[3]}]
set_property -dict {PACKAGE_PIN F3 IOSTANDARD LVCMOS25} [get_ports {hex_segB[0]}]
set_property -dict {PACKAGE_PIN G5 IOSTANDARD LVCMOS25} [get_ports {hex_segB[1]}]
set_property -dict {PACKAGE_PIN J3 IOSTANDARD LVCMOS25} [get_ports {hex_segB[2]}]
set_property -dict {PACKAGE_PIN H4 IOSTANDARD LVCMOS25} [get_ports {hex_segB[3]}]
set_property -dict {PACKAGE_PIN F4 IOSTANDARD LVCMOS25} [get_ports {hex_segB[4]}]
set_property -dict {PACKAGE_PIN H3 IOSTANDARD LVCMOS25} [get_ports {hex_segB[5]}]
set_property -dict {PACKAGE_PIN E5 IOSTANDARD LVCMOS25} [get_ports {hex_segB[6]}]
set_property -dict {PACKAGE_PIN J4 IOSTANDARD LVCMOS25} [get_ports {hex_segB[7]}]
