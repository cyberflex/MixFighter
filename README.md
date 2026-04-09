# MixFighter
Co-simulation bridge for IcarusVerilog + NGSpice





verified with versions:
   ngspice 4.5, iverilog 13, openvaf 23.5.0

[Mixed simulation approaches]
Approach 1:  NGSpice + Icarus/GHDL via VPI shared memory
             Most compatible, moderate complexity

Approach 2:  NGSpice + Verilator via direct C++ coupling
             Fastest, needs C++ glue code

Approach 3:  cocotb as orchestrator calling NGSpice
             Most flexible, Java/Python-centric coordination



[install tools]
# Ubuntu/Debian
sudo apt install ngspice iverilog gtkwave build-essential



# Or build from source (recommended for now) for latest versions
# NGSpice
git clone https://git.code.sf.net/p/ngspice/ngspice
cd ngspice && ./configure --with-x --enable-xspice \
  --enable-cider --enable-openmp --with-ngshared && make -j4 && sudo make install

NOTE: NGSpice must be built with --with-ngshared due to export ngSpice_Init
(readelf -s libngspice.so | grep ngSpice_Init)

also use these options to NGSpice build if you want to use cider tool of ngdpice to work with Icarus:
./configure --with-x --enable-xspice  --enable-cider --enable-openmp --with-ngshared 


# Icarus Verilog
git clone https://github.com/steveicarus/iverilog
cd iverilog && autoconf && ./configure && make && sudo make install

add this option  --enable-libvvp to Icarus build if you want to use ngspice cider tool of ngdpice to work with Icarus:


# OpenVAF (VerilogA compiler)
# Download binary from https://openvaf.semimod.de
wget https://openva.fra1.cdn.digitaloceanspaces.com/\
openvaf_23_5_0_linux_amd64.tar.gz
tar xzf openvaf*.tar.gz && sudo mv openvaf /usr/local/bin


[Build simulation sources]
#!/bin/bash
# File: build_and_run.sh
# Complete open-source mixed simulation flow

set -e
echo "=== Open-Source Mixed Simulation Build ==="

# ── 1. Compile VPI bridge ─────────────────────────────────
echo "[1/5] Compiling VPI bridge..."
gcc -shared -fPIC -o mixed_bridge.vpi mixed_bridge.c \
    $(iverilog-vpi --ldflags) \
    -I/usr/include/ngspice \
    -lngspice -lpthread \
    $(iverilog-vpi --cflags)

# ── 2. Compile Verilog with Icarus ───────────────────────
echo "[2/5] Compiling Verilog (Icarus)..."
iverilog -o digital_sim.vvp \
    -DMIXED_SIM \
    digital_controller.v \
    -m ./mixed_bridge.vpi

# ── 3. Compile VerilogA model with OpenVAF ───────────────
echo "[3/5] Compiling VerilogA models (OpenVAF)..."
openvaf ota_behavioral.vams \
    --output ota_behavioral.osdi
# NGSpice loads .osdi at runtime via:
# .control
#   pre_osdi ota_behavioral.osdi
# .endc

# ── 4. Compile Java orchestrator ─────────────────────────
echo "[4/5] Compiling Java orchestrator..."
javac MixedSimOrchestrator.java

# ── 5. Run simulation ─────────────────────────────────────
echo "[5/5] Running mixed simulation..."

# Option A: VPI-based (Icarus + NGSpice share memory)
vvp -M . digital_sim.vvp &
ICARUS_PID=$!

ngspice -p ota_analog.sp &
NGSPICE_PID=$!

wait $ICARUS_PID $NGSPICE_PID

# Option B: Java-orchestrated
# java MixedSimOrchestrator

# ── 6. View results ───────────────────────────────────────
echo "Opening GTKWave..."
gtkwave mixed_sim.vcd mixed_sim.gtkw &

echo "Done. Results in mixed_sim_report.csv"
```

[icarus + ngspice implementation]
┌─────────────────────────────────────────────────────────┐
│  vvp -M . digital_sim.vvp                               │
│                                                         │
│  Icarus loads mixed_bridge.vpi via dlopen()             │
│  → vlog_startup_routines[] fires → register_tasks()     │
│                                                         │
│  mixed_bridge.vpi must call ngSpice_Init() HERE         │
│  to load libngspice.so and hand it the callbacks        │
│                                                         │
│  ngSpice_Init() spawns NGSpice in a background thread   │
│  NGSpice reads ota_analog.sp and starts .tran           │
│  → fires ng_send_data() each timestep                   │
│  → pipesem handshake with Icarus VPI calls              │
└─────────────────────────────────────────────────────────┘
The bridge IS the NGSpice host — there's no separate process
mixed_bridge.vpi links against libngspice.so (the shared-library build of NGSpice, not the standalone binary). When Icarus dlopen()s the .vpi, the startup routine calls ngSpice_Init() which loads NGSpice into the same process and registers the callbacks. A pthread then calls ngSpice_Command("source ota_analog.sp") and ngSpice_Command("run") to start the transient — from that point the pipe handshake drives both simulators in lockstep:
Icarus LATCH state
  → $get_analog_voltage(0)
      → pipesem_wait(analog_done)   ← blocks here

                    NGSpice .tran timestep fires
                      → ng_send_data() fills analog_voltages[]
                      → pipesem_post(analog_done)  ← unblocks Icarus

  ← reads analog_voltages[0], computes comp_result
  → $set_digital_output(0, comp_result)
      → pipesem_post(digital_done)  ← unblocks NGSpice

                      → pipesem_wait(digital_done)
                      NGSpice continues to next timestep
One critical prerequisite: NGSpice must be built with --with-ngshared. The standalone ngspice binary doesn't export ngSpice_Init(). Check with:
bash ldconfig -p | grep libngspice
# should show: libngspice.so.0 => /usr/local/lib/libngspice.so.0


 two-phase startup:
vlog_startup_routines[]          cbStartOfSimulation
  (fires on dlopen by iverilog)    (fires when vvp starts)
         │                                │
         ▼                                ▼
  register_tasks()             ngspice_start_cb()
  • register $get_analog_voltage   • ngSpice_Init()
  • register $set_digital_output   • pthread_create(ngspice_thread)
  • init pipes/mutex
  • vpi_register_cb(cbStartOfSimulation) ──► schedules the right callback


Bootstrap LATCH (hs #0):
  SPICE  → records t_spice_hs0 = sim_time_analog   (~0.1ps)
  Icarus → records t_icarus_prev via vpi_time()     (~55ns)

First real LATCH (hs #1):
  SPICE  → spice_latch_step = sim_time_analog - t_spice_hs0
            (SPICE advanced freely, so this = exactly 1 LATCH worth of SPICE time)
  Icarus → logs icarus_latch gap = t_now - t_icarus_prev  (~20ns, for diagnostics)

After hs #1: calibrated = 1
  t_spice_next_hs = t_spice_now + spice_latch_step

[Current Limitations and Workarounds]
```
┌─────────────────────────┬──────────────────────────────────────┐
│ Limitation              │ Workaround                           │
├─────────────────────────┼──────────────────────────────────────┤
│ No native connect       │ Manual VPI bridge (shown above)      │
│ modules like Cadence    │ or behavioral B-sources in NGSpice   │
├─────────────────────────┼──────────────────────────────────────┤
│ Timestep synchronization│ Semaphore protocol in bridge C code  │
│ between tools           │ GHDL-NGSpice has this built-in       │
├─────────────────────────┼──────────────────────────────────────┤
│ VerilogA support        │ OpenVAF compiles to OSDI for NGSpice │
│ limited in open tools   │ ADMS for older models                │
├─────────────────────────┼──────────────────────────────────────┤
│ No unified waveform     │ NGSpice → .raw, Icarus → .vcd        │
│ database                │ merge with custom script + GTKWave   │
├─────────────────────────┼──────────────────────────────────────┤
│ Convergence issues at   │ Add transition() smoothing on        │
│ digital→analog boundary │ B-sources, use Ron/Roff switches     │
├─────────────────────────┼──────────────────────────────────────┤
│ No automatic discipline │ Manually assign electrical vs logic  │
│ resolution              │ at each port                         │
