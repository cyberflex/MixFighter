* ============================================================
* File: ota_analog.sp
* Description: OTA-based 8-bit SAR ADC analog front-end
*              for co-simulation with Icarus Verilog via
*              mixed_bridge.vpi (VPI shared-memory bridge)
*
* INTERFACE CONTRACT (must match mixed_bridge.cpp exactly):
* ─────────────────────────────────────────────────────────
*  ng_send_data() fills analog_voltages[] from vecsa[] in
*  the order that vectors appear in the ng_send_data callback (alphabetical in hs mode):
*
*    vecsa[0] → V(outp)   ← $get_analog_voltage(0) in Verilog
*    vecsa[1] → V(outm)   ← $get_analog_voltage(1) in Verilog
*
*  digital_outputs[0] is written by $set_digital_output(0,v)
*  and fed back to NGSpice via ngSpice_Command("alter Vfb_bit")
*  called from the bridge after each sem_digital_done post.
*
*  Synchronization (one round-trip per SAR bit):
*    NGSpice  posts  sem_analog_done   → Icarus reads voltages
*    Icarus   posts  sem_digital_done  → NGSpice updates DAC
*
* TOPOLOGY:
*   Vin+/Vin- → S/H (SAMPLE) → 8-bit CDAC (CONVERT/LATCH)
*   → Fully-differential OTA → outp / outm  [VPI reads here]
*   → Comparator → Icarus decides bit → $set_digital_output(0,v)
*   → bridge calls alter Vfb_bit → DAC updates for next bit
*
* Timing matches digital_controller.v (100MHz clock, 10ns/cycle):
*   t=0–20ns   IDLE/reset
*   t=20–30ns  SAMPLE  (phase_ctrl=01, sample_en=1)
*   t=30–40ns  CONVERT bit7  (phase_ctrl=10)
*   t=40–50ns  LATCH   bit7  → VPI exchange #1
*   t=50–60ns  CONVERT bit6
*   t=60–70ns  LATCH   bit6  → VPI exchange #2
*   ... ×8 ...
*   t=110–120ns OUTPUT → IDLE
*
* Supply: VDD=1.8V, VCM=0.9V, Vref=1.8V
*
* NOTE on hs compatibility mode:
*   If your .spiceinit contains "set ngbehavior=hs" (required for
*   $=... end-of-line comments from layout extractors), ngspice will
*   deliver vecsa[] in ALPHABETICAL order regardless of .save order.
*   The bridge handles this via sig_map name lookup — no action needed.
*   The .title directive was removed from this netlist because it also
*   triggers hs auto-detection in ngspice-42+.
* ============================================================



*─────────────────────────────────────────────────────────────
* 1. SUPPLIES
*─────────────────────────────────────────────────────────────
.param VDD=1.8  VCM=0.9  Vref=1.8

Vdd   vdd   0    DC 1.8
Vcm   vcm   0    DC 0.9
Vref  vref  0    DC 1.8


*─────────────────────────────────────────────────────────────
* 2. ANALOG INPUT SOURCES
*    Differential 100 kHz sine, amplitude ±0.4 V, CM = 0.9 V
*    Icarus testbench runs 1200 ns; input moves ~0.043 rad
*─────────────────────────────────────────────────────────────
Vinp  inp  0  SIN(0.9  0.4  100k  0  0)
Vinm  inm  0  SIN(0.9 -0.4  100k  0  0)


*─────────────────────────────────────────────────────────────
* 3. PHASE CONTROL CLOCKS
*    Derived from digital_controller.v state-machine timing.
*    These replicate what Icarus drives so NGSpice runs
*    stand-alone too; in full VPI co-sim they can be removed
*    and driven by B-sources polling a shared node instead.
*─────────────────────────────────────────────────────────────
* ph_sample: driven by bridge via "alter Vph_sample dc=1.8/0"
*   watch_digital_8 = tb_mixed.dut.sample_en -> Vph_sample in mixed_bridge.cfg
*   (was PULSE — removed; bridge now controls timing from Verilog sample_en)
Vph_sample  ph_sample  0  DC 0

* ph_conv: driven by bridge via "alter Vph_conv dc=1.8/0"
*   watch_digital_9 = tb_mixed.dut.phase_ctrl[1] -> Vph_conv in mixed_bridge.cfg
*   (was PULSE — removed; bridge drives from Verilog phase_ctrl[1])
Vph_conv  ph_conv  0  DC 0

* comp_latch_clk: driven by bridge via "alter Vcomp_latch dc=1.8/0"
*   watch_digital_10 = tb_mixed.dut.comp_latch -> Vcomp_latch in mixed_bridge.cfg
*   (was PULSE — removed; bridge drives from Verilog comp_latch output)
Vcomp_latch  comp_latch_clk  0  DC 0


*─────────────────────────────────────────────────────────────
* 4. SAMPLE-AND-HOLD
*    SW model: threshold 0.9 V, RON=200 Ω, ROFF=100 MΩ
*    IC=VCM on caps: avoids large initial current through
*    switches before ph_sample goes high at t=20 ns
*─────────────────────────────────────────────────────────────
.model SW_PH  SW (VT=0.9  VH=0.1  RON=200  ROFF=100MEG)

Ssh_p  inp    sh_p  ph_sample  0  SW_PH
Ssh_m  inm    sh_m  ph_sample  0  SW_PH

Csh_p  sh_p  0  1p  IC=0.9
Csh_m  sh_m  0  1p  IC=0.9

* Weak pull to VCM while S/H open (prevents floating)
Rsh_p  sh_p  vcm  100MEG
Rsh_m  sh_m  vcm  100MEG


*─────────────────────────────────────────────────────────────
* 5. S/H → CDAC CONNECTION SWITCHES  →  REMOVED
*
*    Sconn_p and Sconn_m have been deleted. sh_p and dac_p must
*    ALWAYS remain isolated for correct SAR operation.
*
*    CORRECT topology (sh/dac permanently isolated):
*
*      SAMPLE (ph_sample=1):
*        Ssh_p closes → sh_p is driven to Vin_p by the inp SIN source.
*        dac_p is isolated (IC=0V). sar_bits=0x80 pre-set fires:
*          Vbit_p7 alters to 1.8V → dac_p = 128*Cu*1.8/C_dac = 0.897V ≈ Vref/2.
*          (The MSB trial voltage is loaded into dac_p during SAMPLE.)
*        Bbit_m complement: nd_b7m → 0V → dac_m = −0.897V+IC but IC=0 → dac_m=−0.897V.
*        End of SAMPLE: sh_p=Vin_p, sh_m=Vin_m.  dac_p=+Vref/2, dac_m=−Vref/2 (approx).
*
*      CONV+LATCH:
*        Ssh_p opens → sh_p floats, holds Vin_p on Csh_p (leaks slowly through Rsh).
*        Bit alters (bits 6..0) push dac_p further up by w*Cu*Vref/C_dac each.
*        Bdrv comparator: V(sh_p) − V(dac_p) = Vin_p − DAC_reconstruction_voltage.
*          > 0  →  DAC trial < Vin_p  →  comp=1  →  KEEP bit  ✓
*          < 0  →  DAC trial > Vin_p  →  comp=0  →  CLEAR bit ✓
*        This converges in 8 cycles to sar_result ≈ round(Vin_p / Vref * 256). ✓
*
*    WHY SCONN WAS REMOVED (not just changed to ph_sample):
*      Connecting sh_p to dac_p at ANY point during SAMPLE contaminates dac_p:
*      dac_p absorbs Vin_p charge, then bit alters add on top of it.
*      The Vin contribution (Csh/C_total ≈ 16%) is 6× smaller than the MSB weight,
*      so the DAC dominates and the comparator saturates. Result: sar=0xff always.
*─────────────────────────────────────────────────────────────
* (Sconn_p and Sconn_m removed — sh and dac nodes isolated permanently)


*─────────────────────────────────────────────────────────────
* 6. 8-BIT BINARY-WEIGHTED CAPACITOR DAC
*    Unit cap Cu = 20 fF
*    Array: 128Cu 64Cu 32Cu 16Cu 8Cu 4Cu 2Cu 1Cu + 1Cu term
*    Total per side = 256 Cu = 5.12 pF (differential → 2.56 pF)
*
*    IC=0.0 on all CDAC caps: dac_p/dac_m start at 0V.
*    sh_p/sh_m start at VCM (Csh IC=0.9) and charge to Vin during SAMPLE.
*    dac_p/dac_m are isolated (Sconn removed) and driven only by Vbit/Bbit alters.
*
*    DAC BIT VOLTAGE SOURCES:
*    Vfb_bit  = the live comparator feedback from Icarus.
*               The bridge calls:
*                 ngSpice_Command("alter Vfb_bit dc=<0 or 1.8>")
*               after each sem_digital_done post, updating
*               digital_outputs[0] → DAC bit for next cycle.
*
*    Bits b7..b0 are set MSB-first by the SAR algorithm.
*    For simulation purposes each Vbit_pN starts at the
*    mid-scale trial value; the bridge overwrites them each
*    cycle via "alter".
*─────────────────────────────────────────────────────────────
.param Cu=20f

* ── Positive side ────────────────────────────────────────
*    IC=0.0: dac_p starts at 0V at t=0 (before any SAMPLE).
*    dac_p is ALWAYS isolated (Sconn removed). It is charged only by Vbit_pN alters.
*    sar_bits=0x80 fires in SAMPLE → Vbit_p7=1.8V → dac_p = 128*Cu*1.8/C_dac = 0.897V.
*    Subsequent bit alters (CONV) push dac_p higher by w*Cu*1.8/C_dac each.
*    Bdrv_p compares: V(sh_p) − V(dac_p) = Vin_p − DAC_reconstruction.
Cdac_p7  dac_p  nd_b7p  {128*Cu}  IC=0.0
Cdac_p6  dac_p  nd_b6p  {64*Cu}   IC=0.0
Cdac_p5  dac_p  nd_b5p  {32*Cu}   IC=0.0
Cdac_p4  dac_p  nd_b4p  {16*Cu}   IC=0.0
Cdac_p3  dac_p  nd_b3p  {8*Cu}    IC=0.0
Cdac_p2  dac_p  nd_b2p  {4*Cu}    IC=0.0
Cdac_p1  dac_p  nd_b1p  {2*Cu}    IC=0.0
Cdac_p0  dac_p  nd_b0p  {1*Cu}    IC=0.0
Cdac_pt  dac_p  0        {1*Cu}   IC=0.0

* ── Negative side (differential complement) ──────────────
*    IC=0.0: dac_m starts at 0V. Isolated (Sconn removed).
*    Bbit_mN sources mirror complement: when Vbit_pN=1.8V, nd_bNm=0V.
*    bit alters push dac_m DOWN: w*Cu*(0−1.8)/C_dac = −w*Cu*1.8/C_dac each.
*    Bdrv_m: V(sh_m)−V(dac_m) mirrors the p-side for fully differential comparison.
Cdac_m7  dac_m  nd_b7m  {128*Cu}  IC=0.0
Cdac_m6  dac_m  nd_b6m  {64*Cu}   IC=0.0
Cdac_m5  dac_m  nd_b5m  {32*Cu}   IC=0.0
Cdac_m4  dac_m  nd_b4m  {16*Cu}   IC=0.0
Cdac_m3  dac_m  nd_b3m  {8*Cu}    IC=0.0
Cdac_m2  dac_m  nd_b2m  {4*Cu}    IC=0.0
Cdac_m1  dac_m  nd_b1m  {2*Cu}    IC=0.0
Cdac_m0  dac_m  nd_b0m  {1*Cu}    IC=0.0
Cdac_mt  dac_m  0        {1*Cu}   IC=0.0

* ── DAC bit voltage sources ──────────────────────────────
* Vfb_bit: bridge writes this via "alter Vfb_bit dc=X"
*          after Icarus calls $set_digital_output(0, comp_result)
*          Positive side: 1→Vref, 0→0  (bridge sets 0 or 1.8)
*          Negative side: complement   (bridge sets 1.8 or 0)
Vfb_bit   fb_bit    0   DC 0.9

* DAC bit sources initial values must match sar_bits=8'h00 reset state:
*   sar_bit=0 → p-side bottom plate = GND (0V)         (Vbit_pN=0)
*   sar_bit=0 → m-side bottom plate = Vref (1.8V)      (Bbit_mN=1.8-0=1.8V) ✓
*   sar_bit=1 → p-side bottom plate = Vref (1.8V)      (Vbit_pN=1.8 via bridge)
*   sar_bit=1 → m-side bottom plate = GND (0V)         (Bbit_mN=1.8-1.8=0V) ✓
*
*   With IC=0 on all CDAC caps and Sconn closing during SAMPLE:
*     dac_p charges to Vin_p, dac_m charges to Vin_m during SAMPLE.
*     During CONV both Sconn open → dac_p and dac_m float at Vin_p / Vin_m.
*     Bit alters push dac_p UP and dac_m DOWN (complement).
*     Bdrv comparator sees (sh_p - dac_p): positive when DAC trial < Vin_p.
Vbit_p7  nd_b7p  0   DC 0.0
Vbit_p6  nd_b6p  0   DC 0.0
Vbit_p5  nd_b5p  0   DC 0.0
Vbit_p4  nd_b4p  0   DC 0.0
Vbit_p3  nd_b3p  0   DC 0.0
Vbit_p2  nd_b2p  0   DC 0.0
Vbit_p1  nd_b1p  0   DC 0.0
Vbit_p0  nd_b0p  0   DC 0.0

* m-side: B-sources auto-complement p-side. No bridge changes needed.
* Bbit_mN = 1.8 - V(nd_bNp). Instant, zero-impedance, no simulation delay.
Bbit_m7  nd_b7m  0  V = {1.8 - V(nd_b7p)}
Bbit_m6  nd_b6m  0  V = {1.8 - V(nd_b6p)}
Bbit_m5  nd_b5m  0  V = {1.8 - V(nd_b5p)}
Bbit_m4  nd_b4m  0  V = {1.8 - V(nd_b4p)}
Bbit_m3  nd_b3m  0  V = {1.8 - V(nd_b3p)}
Bbit_m2  nd_b2m  0  V = {1.8 - V(nd_b2p)}
Bbit_m1  nd_b1m  0  V = {1.8 - V(nd_b1p)}
Bbit_m0  nd_b0m  0  V = {1.8 - V(nd_b0p)}


*─────────────────────────────────────────────────────────────
* 7. FULLY-DIFFERENTIAL BEHAVIORAL COMPARATOR  (replaces OTA + s_xfer)
*
*    ROOT CAUSE OF PREVIOUS FAILURES:
*    The old model used s_xfer (a state-variable integrator) cascaded with
*    an Rout/CL output stage.  This had two fatal flaws for a SAR ADC:
*
*    FLAW 1 — Integrator windup:
*      Escale drives s_xfer with Ahalf × V(dac_p,dac_m) = 500 × ±1.8V = ±900V.
*      The s_xfer integrator (fp=200kHz, τ=796ns) accumulates this enormous
*      signal: in 10ns it reaches only 1.3% of ±900V, but its INTERNAL STATE
*      keeps winding up every cycle.  There is no way for it to track a
*      100 MHz bit-decision rate.
*
*    FLAW 2 — No state reset:
*      Srst_p/m clamped outp/outm to VCM during SAMPLE, but the s_xfer
*      internal state was untouched.  The instant SAMPLE ended and Srst
*      opened, s_xfer drove ota_int_p straight back to its wound-up value
*      (~900V) → outp railed within 1–2 ns regardless of the new DAC code.
*
*    NEW MODEL — single-pole RC with per-bit reset:
*      Bdrv_p/m:  B-source computes Ahalf × V(dac_p,dac_m) + VCM
*                 This is the "what the OTA wants to drive to" — no state.
*      Rsettle:   Series resistance into CL → τ = Rsettle × CL
*      CL:        Load cap on outp/outm (IC=0.9 = VCM)
*      Srst:      Reset switch shorts outp/outm to VCM each SAMPLE phase
*                 (also freezes Bdrv input because dac_p≈dac_m during SAMPLE)
*
*    SETTLING TIME:
*      τ = Rsettle × CL = 500Ω × 2pF = 1 ns
*      5τ = 5 ns  <  10 ns (one CONV window)  → fully settled before LATCH ✓
*      After 5τ, output is within 0.7% of Ahalf×Vdiff + VCM
*
*    DC GAIN:
*      Av = Ahalf = 500 (single-ended to output)
*      Full-differential gain = 2×Ahalf = 1000  (as before)
*
*    WHY THIS IS CORRECT:
*      A real SAR comparator (StrongARM latch) also has no persistent state:
*      it resets to VCM each cycle, then regenerates from the input difference.
*      The RC settling here models that regeneration with a linear first-order
*      approximation, which is sufficient for behavioral simulation.
*─────────────────────────────────────────────────────────────
.param Ahalf=500
.param CL=2p

* B-source comparator: amplifies (Vin_sampled - DAC_reconstruction).
*
* CORRECT OPERATION (Sconn removed, sh and dac permanently isolated):
*   sh_p  = Vin_p held on Csh_p (1pF, leaks slowly through Rsh=100MEG).
*   sh_m  = Vin_m = Vref−Vin_p, held on Csh_m.
*   dac_p starts at 0V (IC=0), rises with each kept bit: +w*Cu*Vref/C_dac.
*   dac_m starts at 0V (IC=0), falls with complement: −w*Cu*Vref/C_dac.
*
*   Differential output: outp−outm = f(sh_p−dac_p) and (sh_m−dac_m).
*     Bdrv_p = 0.9 + Ahalf*(sh_p−dac_p)  →  outp HIGH when DAC trial < Vin_p.
*     Bdrv_m = 0.9 − Ahalf*(sh_m−dac_m)  →  outm LOW  when DAC trial < Vin_p.
*   comp = (outp > outm):
*     comp=1  →  keep bit  (Vin_p > DAC_trial)  ✓
*     comp=0  →  clear bit (Vin_p < DAC_trial)  ✓
*
*   Sign check for bit7 trial (dac_p=+Vref/2, dac_m=−Vref/2):
*     Vin_p=0.9V (VCM): sh_p−dac_p=+3mV → outp=1.8V.  sh_m−dac_m=+Vref/2+0.9=1.8V
*                        → Bdrv_m=0.9−500*1.8V → clips 0V → outm=0V. Vdiff=+1.8 → comp=1 ✓
*     Vin_p=0.5V:        sh_p−dac_p=−0.4V → outp=0V.  sh_m−dac_m=0.8+0.9=1.7V
*                        → outm=0V. Vdiff=0 → comp=0 ✓ (both clipped low → clear)
*
* WHY ALL PREVIOUS FORMULAS WERE WRONG:
*   "2*V(dac_p)−1.8" compared dac_p to VCM, with Sconn closed during CONV.
*   Vin contribution (Csh*(Vin−VCM)/C_total ≈ 13mV) was 58× smaller than the
*   MSB bit weight (750mV). Every bit saturated high → sar=0xff always.
Bdrv_p  vdrv_p  0  V = min( max( 0.9 + {Ahalf}*(V(sh_p) - V(dac_p)), 0 ), 1.8 )
Bdrv_m  vdrv_m  0  V = min( max( 0.9 - {Ahalf}*(V(sh_m) - V(dac_m)), 0 ), 1.8 )

* Settling RC: vdrv_x → [Rsettle] → outp/outm → CL → GND
* τ = 100Ω × 2pF = 200ps.  5τ = 1ns << 10ns CONV window.
Rsettle_p  vdrv_p  outp  100
Rsettle_m  vdrv_m  outm  100
CL_p       outp  0  {CL}  IC=0.9
CL_m       outm  0  {CL}  IC=0.9

* Per-bit reset: short outp/outm to VCM during every SAMPLE phase.
* τ_reset = RON × CL = 50Ω × 2pF = 100ps  <<  10ns sample window ✓
* Because Bdrv has no state, it immediately re-evaluates for the new
* DAC code the instant ph_sample falls — no windup possible.
Srst_p  outp  vcm  ph_sample  0  SW_PH
Srst_m  outm  vcm  ph_sample  0  SW_PH


*─────────────────────────────────────────────────────────────
* 8. STRONGARM COMPARATOR  (behavioral)
*
*    Reads V(outp, outm) on rising edge of comp_latch_clk.
*    5 mV hysteresis prevents metastability chatter.
*    200 ps regeneration delay modeled by RC on output.
*
*    NOTE: The VPI bridge reads V(outp) and V(outm) raw —
*    Icarus implements the comparator decision in Verilog:
*      comp_result = (Vdiff > 0.0) ? 1 : 0;
*    This comp circuit is for waveform visibility only.
*
*    Hold state uses V(comp_out) not V(comp_raw):
*    Bcomp is a zero-impedance voltage source; self-reference
*    on its own output node (comp_raw) creates a pure algebraic
*    loop → singular matrix.  comp_out has state via Cregen(2p)
*    and is the correct hold node.
*─────────────────────────────────────────────────────────────
.param Vhys=5m

Bcomp  comp_raw  0
+ V = ( V(outp,outm) > {Vhys}  ) ? 1.8 :
+     ( V(outp,outm) < -{Vhys} ) ? 0.0 :
+     V(comp_out)

Rregen  comp_raw  comp_out  100
Cregen  comp_out  0         2p   IC=0.9


*─────────────────────────────────────────────────────────────
* 9. SIMULATION CONTROL
*    10 ps timestep, 1.2 µs total (10 full SAR conversions)
*─────────────────────────────────────────────────────────────
*.tran 10p 1.5u UIC
*.tran 10p 0.5u UIC


*─────────────────────────────────────────────────────────────
* 10. WAVEFORM OUTPUT
*
*  No .save directive — ngspice tracks all nodes automatically.
*  The "write" command in .control writes all tracked vectors to
*  the .raw file for GTKWave / ngspice waveform viewing.
*
*  The VPI bridge is fully independent of .save: it uses sig_map
*  name lookup ($analog_sig_index) not fixed vecsa[] indices, so
*  adding/removing/reordering signals here has no effect on the
*  bridge. Edit freely to control which nodes appear in the .raw.
*
*  To save only specific signals (reduces .raw file size):
*    .save V(outp) V(outm) V(dac_p) V(dac_m) V(comp_out)
*─────────────────────────────────────────────────────────────

.include cmosedu_models.txt

.opt scale=0.025U

.global gnd vdd


*** SUBCIRCUIT CMOSedu_Ch17_50n__NOR FROM CELL NOR{sch}
.SUBCKT CMOSedu_Ch17_50n__NOR A B Out
** GLOBAL gnd
** GLOBAL vdd
MM2 vdd A net@40 vdd P_50n L=2 W=40
MM3 net@40 B Out vdd P_50n L=2 W=40
MM5 Out B gnd gnd N_50n L=2 W=20
MM6 Out A gnd gnd N_50n L=2 W=20
.ENDS CMOSedu_Ch17_50n__NOR


*** TOP LEVEL CELL: Fig17_37{sch}
MM3 vbucki VR net@1 gnd N_50n L=2 W=20
MM4 net@1 Q net@2 gnd N_50n L=2 W=20
MM5 net@2 phi1 net@3 gnd N_50n L=2 W=20
MM6 net@3 phi2 gnd gnd N_50n L=2 W=20
MM7 vbuck VI net@4 gnd N_50n L=2 W=20
MM8 net@4 vdd net@5 gnd N_50n L=2 W=20
MM9 net@5 phi1 net@6 gnd N_50n L=2 W=20
*MM10 net@6 phi2 gnd gnd N_50n L=2 W=20
*MM14 gnd vbuck gnd gnd N_50n L=20 W=1000
*MM15 gnd vbucki gnd gnd N_50n L=20 W=1000
*MM16 Outi phi2 gnd gnd N_50n L=2 W=200
*MM17 Outi Out gnd gnd N_50n L=2 W=200
*MM18 Out Outi gnd gnd N_50n L=2 W=200

*MM19 Out phi2 gnd gnd N_50n L=2 W=200
*Mnmos@0 net@83 Out net@84 vdd P_50n L=2 W=400
*Mpmos@0 net@84 phi2 Outi vdd P_50n L=2 W=400
*Mpmos@1 vdd vbuck net@83 vdd P_50n L=2 W=400
*Mpmos@2 net@156 phi2 Out vdd P_50n L=2 W=400
*Mpmos@3 net@157 Outi net@156 vdd P_50n L=2 W=400
*Mpmos@4 vdd vbucki net@157 vdd P_50n L=2 W=400
*Mpmos@5 vdd net@6 vdd vdd P_50n L=20 W=100
*Mpmos@6 vdd net@3 vdd vdd P_50n L=20 W=100
*Mpmos@7 vdd vbucki vbuck vdd P_50n L=20 W=20
*Mpmos@8 vdd vbucki vbucki vdd P_50n L=20 W=20
XNOR@0 Out Qbar Q CMOSedu_Ch17_50n__NOR
XNOR@1 Q Outi Qbar CMOSedu_Ch17_50n__NOR



Vaaa 77 0 DC 0.0
Vclk CLK 0 DC 0 PULSE 0 1 5n 10p 10p 5n 10n
Vphi1 phi1 0 DC 0 PULSE 0 1  1n 10p 10p 4n 10n
Vphi2 phi2 0 DC 0 PULSE  0 1  6n 10p 10p 4n 10n
** 0 <= VI <= VR 
VI VI 0 DC 640m
VR VR  0 DC 650m





*─────────────────────────────────────────────────────────────
* 11. NGSpice SHARED-LIBRARY CONTROL BLOCK
*
*  mixed_bridge.vpi calls ngSpice_Init() which executes this.
*  "run" launches the transient and begins firing ng_send_data
*  callbacks; the semaphore handshake with Icarus happens
*  inside that callback (see mixed_bridge.cpp).
*
*  After each sem_digital_done (Icarus has set comp_result),
*  the bridge issues alter commands per mixed_bridge.cfg:
*    digital_out_0_source = Vbit_p7  → alter Vbit_p7 dc=<V>
*    digital_out_1_source = Vbit_p6  → alter Vbit_p6 dc=<V>
*    ... etc.
*─────────────────────────────────────────────────────────────


*.tran 10p 0.5u uic

.options noopiter

.control
  * pre_osdi ota_behavioral.osdi

 *set filetype=ascii
  set wr_singlescale
  * Keep all data in memory so write can save everything after run completes
  set keepopinfo
  tran 10p 0.5u uic
 ** run
  * Write waveforms after "run" returns.
  * When run via the VPI bridge, ng_send_data returns 1 on Icarus $finish,
  * which aborts .tran and makes "run" return here.
  write mixed_sim_analog.raw all
  * print V(outp) V(outm) V(dac_p) V(dac_m) V(comp_out)
  * Quit only when running standalone.
  * The bridge calls ngSpice_Command("set co_sim") before source(), so co_sim
  * is already defined here during co-sim and this quit is skipped.
  * Bridge sets: ngSpice_Command("set co_sim") before source().
  if $co_sim
    echo "co-simulation mode: skipping quit (bridge will issue write+quit)"
  else
    plot all
   *quit
  end
.endc


.end
