# Batch build:  vivado -mode batch -source build.tcl
# Output: build/cam_test_top.bit
set here [file dirname [file normalize [info script]]]
file mkdir $here/build
cd $here/build
read_verilog -sv [glob $here/src/*.sv]
read_verilog     [glob $here/src/hdmi_tx/*.v]
read_xdc $here/constraints/final_project_pins.xdc
read_xdc $here/constraints/mb_usb_hdmi_top.xdc
synth_design -top cam_test_top -part xc7s50csga324-1
opt_design
place_design -directive Explore
phys_opt_design -directive AggressiveExplore
route_design -directive Explore
phys_opt_design
report_timing_summary -file timing.txt
write_bitstream -force cam_test_top.bit
