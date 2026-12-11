#!/bin/bash
# builds the 5 variants, 3 at a time
cd "$(dirname "$0")"
V=/c/Xilinx/Vivado/2022.2/bin/vivado.bat
b() { $V -mode batch -nojournal -source build_variant.tcl -log log_$1.log -tclargs "$@" > /dev/null 2>&1; }
b all 1 1 1 1 & b multi 1 0 0 0 & b shape 0 1 0 0 & wait
b hitmiss 0 0 1 0 & b search 0 0 0 1 & wait
for n in all multi shape hitmiss search; do
  printf "%-8s errors=%s WNS=%s bit=%s\n" $n "$(grep -c '^ERROR' log_$n.log)" \
    "$(grep -A3 '^    WNS' build_$n/timing.txt 2>/dev/null | sed -n 3p | awk '{print $1}')" \
    "$(ls build_$n/cam_test_top.bit 2>/dev/null && echo ok)"
done
