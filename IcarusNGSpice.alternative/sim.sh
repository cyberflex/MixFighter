
set -e


openvaf duration_sentinel.vams -o duration_sentinel.osdi

## first run generates artefacts (bridge_analog_signals.v) using config file(s)
iverilog -o digital_sim.vvp -DMIXED_SIM  *.v -m ./mixed_bridge.vpi
## the second run include artefacts in compilation process bridge_analog_signals.v
#iverilog -o digital_sim.vvp -DMIXED_SIM  -m ./mixed_bridge.vpi    bridge_analog_signals.v digital_controller.v

vvp  -v -M . digital_sim.vvp 

#vvp -v -M . digital_sim.vvp > digital_sim.log 2>&1 



vcd2fst -p -c -v ./mixed_sim.vcd -f ./mixed_sim.fst
