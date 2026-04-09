* ============================================================
* File: ota_analog.sp  (co-sim diagnostic edition v3)
*
* PURPOSE: Verify the VPI bridge end-to-end by replacing the
* CDAC charge-sharing network with a direct behavioral B-source.
* The B-source computes the SAR residue analytically:
*
*   Vdac = Vin - sum(bit_N × Vref/2^(8-N))   for N=7..0
*
* This eliminates:
*   - Capacitor IC mismatch issues
*   - Charge-sharing settling time
*   - S/H timing dependence
*
* Once end-to-end bridge ↔ Verilog communication is confirmed,
* the behavioral DAC can be replaced with the physical CDAC.
*
* INTERFACE (unchanged from v1):
*   bridge reads:  V(outp), V(outm)  via $get_analog_voltage
*   bridge writes: alter Vbit_p7..Vbit_p0  dc=0 or 1.8
*                  (Vref=1.8V → bit_weight = Vref/2 .. Vref/256)
* ============================================================

*─────────────────────────────────────────────────────────────
* 1. SUPPLIES
*─────────────────────────────────────────────────────────────
.param VDD=1.8  VCM=0.9  Vref=1.8

Vdd   vdd  0   DC 1.8
Vcm   vcm  0   DC 0.9
Vrefv vref 0   DC 1.8

*─────────────────────────────────────────────────────────────
* 2. ANALOG INPUT (100 kHz, ±0.4V around VCM=0.9V)
*─────────────────────────────────────────────────────────────
Vinp  inp  0  SIN(0.9  0.4  100k  0  0)
Vinm  inm  0  SIN(0.9 -0.4  100k  0  0)

*─────────────────────────────────────────────────────────────
* 3. DAC BIT SOURCES  (bridge alters these via "alter Vbit_pN dc=X")
*    0V = bit off (Vref=0), 1.8V = bit on (Vref=1.8)
*─────────────────────────────────────────────────────────────
Vbit_p7  nd_b7p  0   DC 0.0
Vbit_p6  nd_b6p  0   DC 0.0
Vbit_p5  nd_b5p  0   DC 0.0
Vbit_p4  nd_b4p  0   DC 0.0
Vbit_p3  nd_b3p  0   DC 0.0
Vbit_p2  nd_b2p  0   DC 0.0
Vbit_p1  nd_b1p  0   DC 0.0
Vbit_p0  nd_b0p  0   DC 0.0

*─────────────────────────────────────────────────────────────
* 4. BEHAVIORAL DAC + OTA (combined B-source)
*
*    SAR residue:
*      Vdac_p = Vin+ - sum(Vbit_pN × Vref/2^(8-N))
*    where weight of bit N: b7=1/2, b6=1/4, ..., b0=1/256
*
*    Vref=1.8V, so:
*      Vbit_pN = 0 or 1.8V
*      Vbit_pN/Vref = 0 or 1
*      bit_weight × Vref = 0.9, 0.45, 0.225 ... 0.00703125 V
*
*    OTA: outp/outm are clipped linear amplification of Vresid.
*    Gain = 100 (40dB) — enough to saturate on any non-zero bit
*    but not so high that noise causes instability.
*    Clipped to [VCM-0.8, VCM+0.8] = [0.1, 1.7] V.
*─────────────────────────────────────────────────────────────
.param Ota_gain = 100
.param Vclip = 0.8

* Compute DAC output voltage (positive residue)
* Vresid = Vin+ - weighted sum of set bits
Bresid  vresid  0
+ V = V(inp)
+   - V(nd_b7p)/{Vref} * {Vref}/2
+   - V(nd_b6p)/{Vref} * {Vref}/4
+   - V(nd_b5p)/{Vref} * {Vref}/8
+   - V(nd_b4p)/{Vref} * {Vref}/16
+   - V(nd_b3p)/{Vref} * {Vref}/32
+   - V(nd_b2p)/{Vref} * {Vref}/64
+   - V(nd_b1p)/{Vref} * {Vref}/128
+   - V(nd_b0p)/{Vref} * {Vref}/256

* OTA: outp = VCM + Gain × Vresid, outm = VCM - Gain × Vresid
* Clipped to rails to avoid solver issues
Boutp  outp  0
+ V = {VCM} + min({Vclip}, max(-{Vclip}, {Ota_gain} * V(vresid)))

Boutm  outm  0
+ V = {VCM} - min({Vclip}, max(-{Vclip}, {Ota_gain} * V(vresid)))

*─────────────────────────────────────────────────────────────
* 5. COMPARATOR output node (waveform visibility)
*─────────────────────────────────────────────────────────────
Bcomp  comp_out  0
+ V = ( V(outp,outm) > 0.01 ) ? 1.8 :
+     ( V(outp,outm) < -0.01) ? 0.0 :
+     0.9

*─────────────────────────────────────────────────────────────
* 6. SIMULATION CONTROL
*─────────────────────────────────────────────────────────────
*.tran 10p 1.5u UIC
.tran 10p 0.5u UIC


.control
  set filetype=ascii
  set wr_singlescale
  set keepopinfo
  run
  write mixed_sim_analog.raw all
  print V(outp) V(outm) V(vresid) V(inp) V(inm)
  quit
.endc

.end
