#!/bin/bash
SCRIPT_PATH=$(dirname $(readlink -f $0))
cd $SCRIPT_PATH

export PROJECT_PATH=$SCRIPT_PATH
export MIXFIGHTER=$(readlink -f $SCRIPT_PATH"/../../IcarusNGSpice/mixed_bridge.vpi")

echo "PROJECT_PATH":$PROJECT_PATH
echo "MIXFIGHTER":$MIXFIGHTER

set -e
set -x

#ls -la $MIXFIGHTER

iverilog -g2012 -o digital_sim.vvp  *.v


vvp  -v   -M . digital_sim.vvp 

#vvp -v -M . digital_sim.vvp > digital_sim.log 2>&1 

vcd2fst -p -c -v ./mixed_sim.vcd -f ./mixed_sim.fst
