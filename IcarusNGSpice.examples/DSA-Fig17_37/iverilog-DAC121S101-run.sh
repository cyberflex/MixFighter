#!/bin/bash
SCRIPT_PATH=$(dirname $(readlink -f $0))
cd $SCRIPT_PATH


rm *.vvp
rm digital_sim

set -x

iverilog -Wtimescale  -o digital_sim.vvp *.v

vvp -n digital_sim.vvp


