# Batch build of one feature variant:
#   vivado -mode batch -source build_variant.tcl -tclargs <name> <MULTI> <SHAPE> <HITMISS> <SEARCH>
# Output: build_<name>/cam_test_top.bit
set here [file dirname [file normalize [info script]]]
lassign $argv name m s h r
file mkdir $here/build_$name
cd $here/build_$name
read_verilog -sv [glob $here/src/*.sv]
read_verilog     [glob $here/src/hdmi_tx/*.v]
read_xdc $here/constraints/final_project_pins.xdc
read_xdc $here/constraints/mb_usb_hdmi_top.xdc
synth_design -top cam_test_top -part xc7s50csga324-1 -generic EN_MULTI=$m -generic EN_SHAPE=$s -generic EN_HITMISS=$h -generic EN_SEARCH=$r
opt_design
place_design -directive Explore
phys_opt_design -directive AggressiveExplore
route_design -directive Explore
phys_opt_design
report_timing_summary -file timing.txt
write_bitstream -force cam_test_top.bit
