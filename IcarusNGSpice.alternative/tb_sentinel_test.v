// ============================================================
// tb_sentinel_test.v
//
// Testbench that exercises the analog event sentinel feature
// of mixed_bridge using the Fig17_37 (Qbar) netlist.
//
// Tests:
//   1. Analog event injection via cbAfterDelay:
//      Icarus pauses at T_event (not just at the next digital
//      clock edge) when a DURATION sentinel fires.
//   2. Multiple sentinels on the same SPICE node.
//   3. Sentinel metadata (event time, event id) delivered
//      to Verilog via time_var= / id_var= attributes.
//   4. Testbench reaction to analog events via always @().
//
// Compile + run:
//   iverilog -D MIXED_SIM -o tb_sentinel_test.vvp tb_sentinel_test.v
//   vvp -M . tb_sentinel_test.vvp -lxtwave
//
// ============================================================
`timescale 1ns/1ps

// ────────────────────────────────────────────────────────────
// Sentinel reaction module
//   Instantiated inside the DUT so ae_time / ae_id are
//   accessible at hierarchical path tb_mixed.dut.*
// ────────────────────────────────────────────────────────────
module sentinel_monitor(
    input  wire clk,
    input  wire rst_n
);
    // Written by the bridge via time_var= / id_var= attributes in cfg.
    // The bridge calls vpi_put_value → drives vpiNoDelay → triggers always @.
    real    ae_time;    // T_event in seconds (absolute SPICE simulation time)
    integer ae_id;      // event index N from analog_event_N

    // Exposed analog signals (written by expose_analog_N)
    real VQbar;
    real vbuck;
    real vbucki;

    real phi1, phi2;
    wire assigned_phi1;
    assign assigned_phi1 = phi1;
    wire assigned_phi2;
    assign assigned_phi2 = phi2;


    // ── React to analog events ─────────────────────────────
    // always @(ae_id) fires whenever the bridge writes a new event id.
    // At this point VQbar etc. already carry the T_event snapshot because
    // update_exposed_reals() runs inside ensure_spice_sync before
    // cbAfterDelay is registered.
    always @(ae_id) begin
        $display("[tb] ANALOG EVENT id=%0d  t_event=%.6f ns  VQbar=%.4f V",
                 ae_id, ae_time * 1e9, VQbar);
        case (ae_id)
            0: begin
                $display("[tb]   → Sentinel 0 (C++ DURATION): Qbar HIGH >= 5ns");
                $display("[tb]     VQbar=%.4f  vbuck=%.4f  vbucki=%.4f",
                         VQbar, vbuck, vbucki);
            end
            1: begin
                $display("[tb]   → Sentinel 1 (ENERGY): Qbar energy >= 4.5 V·ns");
            end
            2: begin
                $display("[tb]   → Sentinel 2 (C++ DURATION): Qbar LOW >= 3ns");
            end
            3: begin
                $display("[tb]   → Sentinel 3 (OSDI threshold): SPICE-accurate hold");
            end
            default:
                $display("[tb]   → Unknown sentinel %0d", ae_id);
        endcase
    end

    // ── Track sentinel fire count for pass/fail ────────────
    integer fire_count_0, fire_count_1, fire_count_2;
    initial begin
        fire_count_0 = 0;
        fire_count_1 = 0;
        fire_count_2 = 0;
    end

    always @(ae_id) begin
        if (ae_id == 0) fire_count_0 = fire_count_0 + 1;
        if (ae_id == 1) fire_count_1 = fire_count_1 + 1;
        if (ae_id == 2) fire_count_2 = fire_count_2 + 1;
    end

endmodule

// ────────────────────────────────────────────────────────────
// Top-level testbench
// ────────────────────────────────────────────────────────────
module tb_mixed;

    // ── Clocks & control ───────────────────────────────────
    reg clk    = 0;
    reg rst_n  = 0;
    always #5 clk = ~clk;        // 100 MHz main clock

    // clkFast: 1 GHz monitoring clock for dense analog sampling
    reg clkFast = 0;
    always #0.5 clkFast = ~clkFast;

    // clkPhi2: drives the phi2 SPICE source (watch_digital_3)
    reg clkPhi2 = 0;
    always #5 clkPhi2 = ~clkPhi2;

    // ── Analog input to SPICE (watch_digital_4 = tb_mixed.VI) ─
    real VI = 0.64;   // real → bridge uses vpiRealVar path

    // Dummy digital signal (watch_digital_5)
    reg bbb = 1;

    // ── Expose targets (written by bridge via expose_analog_N) ──
    // Declared here so the bridge can resolve them hierarchically.
    // (The bridge resolves "tb_mixed.VQbar" etc.)
    real VQbar  = 0.0;
    real vbuck  = 0.0;
    real vbucki = 0.0;

    real phi1, phi2;
    wire assigned_phi1;
    assign assigned_phi1 = phi1;
    wire assigned_phi2;
    assign assigned_phi2 = phi2;


    // ── Sentinel DUT ───────────────────────────────────────
    sentinel_monitor dut(
        .clk(clk),
        .rst_n(rst_n)
    );

    // ── VCD waveform output ────────────────────────────────
    initial begin
        $dumpfile("mixed_sim.vcd");
        $dumpvars(0, tb_mixed);
    end

    // ── High-rate SPICE sync (gives dense analog waveforms) ─
`ifdef MIXED_SIM
    always @(posedge clkFast) $spice_sync();
`endif

    // ── Main stimulus ──────────────────────────────────────
    initial begin
        $display("[tb] ====================================");
        $display("[tb] Analog event sentinel test starting");
        $display("[tb] Netlist: Fig17_37.spi (Qbar circuit)");
        $display("[tb] Sentinels: DURATION on Qbar (0,1,2)");
        $display("[tb] ====================================");

`ifdef MIXED_SIM
        // Bootstrap: wait 1ps so $spice_sync sees t > 0
        #1;
        $spice_sync();
        $display("[tb] SPICE bootstrapped. sig_map ready.");
        $display("[tb] VQbar=%.4f  vbuck=%.4f  vbucki=%.4f",
                 VQbar, vbuck, vbucki);
`endif

        // Release reset
        #24 rst_n = 1;
        $display("[tb] rst_n released at t=%0t", $time);

        // Run for 300 ns.  Qbar oscillates with the phi1/phi2 clocks.
        // DURATION sentinels fire when Qbar stays HIGH (>0.9V) for >= 5ns
        // or LOW (<0.1V) for >= 3ns.
        #300;

`ifdef MIXED_SIM
        $display("[tb] ====================================");
        $display("[tb] End of simulation report:");
        $display("[tb]   Sentinel 0 fired %0d time(s)", dut.fire_count_0);
        $display("[tb]   Sentinel 1 fired %0d time(s)", dut.fire_count_1);
        $display("[tb]   Sentinel 2 fired %0d time(s)", dut.fire_count_2);
        // Pass criterion: all three sentinels must have fired at least once
        if (dut.fire_count_0 > 0 && dut.fire_count_1 > 0 && dut.fire_count_2 > 0)
            $display("[tb] PASS: all sentinels fired.");
        else
            $display("[tb] FAIL: one or more sentinels never fired.");
        $display("[tb] ====================================");
`else
        $display("[tb] Standalone (non-MIXED_SIM) run — no sentinel test.");
`endif

        $finish;
    end

    // ── Periodic display (every 50 ns) ─────────────────────
    always #50 begin
`ifdef MIXED_SIM
        $display("[tb] t=%0t ns  VQbar=%.4f  vbuck=%.4f  vbucki=%.4f",
                 $time/1000, VQbar, vbuck, vbucki);
`endif
    end

endmodule
