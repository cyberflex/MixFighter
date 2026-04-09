set -x
set -e
#gcc  mixed_bridge.cpp -shared -fPIC  -shared -L/usr/local/lib -L/usr/lib/x86_64-linux-gnu/  -fPIC -Wall -Wextra -Wshadow -Wstrict-prototypes  -g -O2 -I/usr/local/include/iverilog -lveriuser -lvpi  -lvpi -lngspice -lpthread   -o mixed_bridge.vpi

gcc  mixed_bridge.cpp -shared -fPIC    -L/usr/local/lib -L/usr/lib/x86_64-linux-gnu/ -fPIC -Wall -Wextra -Wshadow -Wstrict-prototypes  -g -O2 -I/usr/local/include/iverilog  -I/usr/local/include/ngspice/ -lveriuser -lvpi -lngspice -lpthread  -lrt -o mixed_bridge.vpi




#LD_DEBUG=libs iverilog -o digital_sim.vvp -DMIXED_SIM  digital_controller.v -m ./mixed_bridge.vpi

#TODO: move it to simulation script
iverilog -o digital_sim.vvp -DMIXED_SIM  digital_controller.v -m ./mixed_bridge.vpi
iverilog -o digital_sim.vvp -DMIXED_SIM     -m ./mixed_bridge.vpi   bridge_analog_signals.v digital_controller.v