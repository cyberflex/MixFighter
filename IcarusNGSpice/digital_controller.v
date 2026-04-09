// File: digital_controller.v
// 8-bit SAR ADC digital controller — example of mixed-signal bridge usage
//
// BRIDGE USAGE — the only three things a testbench writer must know:
//
//   1. ONCE at startup (initial begin):
//        #1; $spice_sync();   // wait past t=0, then bootstrap + build sig_map
//
//   2. WHEREVER you need a fresh SPICE snapshot (e.g. LATCH state):
//        $spice_sync();       // advances SPICE to now, injects expose_analog_N values
//        // Vout_plus, Vout_minus, Vin_analog etc. are now updated — read directly.
//
//   3. WHEREVER you want more time-points for aliasing-free waveforms:
//        always @(posedge clkFast) $spice_sync();  // high-rate monitoring
//
//   DAC updates (Verilog→SPICE) are fully automatic:
//     watch_digital_N entries in mixed_bridge.cfg register cbValueChange on each
//     Verilog signal.  Any bit change queues an NGSpice "alter" command.
//     The alter is applied at the next $spice_sync() handshake (~10ps SPICE time).
//     No $set_digital_output, $commit, or $get_analog_voltage calls needed.
//
//   Analog→Verilog injection is also automatic:
//     expose_analog_N in mixed_bridge.cfg maps SPICE nodes to existing Verilog
//     real variables (hierarchical inject mode).  $spice_sync() writes them all.

`timescale 1ns/1ps

module digital_controller(
    input  wire clk,
    input  wire rst_n,
    output reg  [1:0] phase_ctrl,
    output reg        sample_en,
    output reg        comp_latch,
    output reg  [7:0] sar_result
);

    localparam IDLE    = 3'b000;
    localparam SAMPLE  = 3'b001;
    localparam CONVERT = 3'b010;
    localparam LATCH   = 3'b011;
    localparam OUTPUT  = 3'b100;

    reg [2:0] state, next_state;
    reg [3:0] bit_count;   // 0 = deciding bit7 (MSB), 7 = deciding bit0 (LSB)



    real      Vout_plus, Vout_minus, Vdiff;
    real      Vin_analog;       // raw sine input from NGSpice — for GTKWave
    integer   comp_result;
    reg [7:0] sar_bits;

`ifdef MIXED_SIM
    // Analog values injected by the bridge via expose_analog_N in mixed_bridge.cfg.
    // $spice_sync() advances SPICE to the current Icarus time and updates these.
    // No $get_analog_voltage or index tracking needed.
    // (Vout_plus, Vout_minus, Vin_analog, VoutFast_plus, VoutFast_minus
    //  are declared below with the fast-clock monitoring section.)
`endif

    // ── Analog read + SAR comparator (LATCH state) ─────────
    always @(posedge clk) begin
        if (state == LATCH) begin
`ifdef MIXED_SIM
            // ── $spice_sync() advances SPICE to this Icarus time and injects
            // all expose_analog_N signals (Vout_plus, Vout_minus, Vin_analog ...).
            // No $get_analog_voltage needed — just read the reals directly after.
            $spice_sync();
            Vdiff = Vout_plus - Vout_minus;
            comp_result = (Vdiff > 0.0) ? 1 : 0;

            // bit_count=N → deciding bit (7-N)
            sar_bits[7 - bit_count[2:0]] = comp_result[0];

            // Pre-set next trial (if not last bit)
            if (bit_count < 7)
                sar_bits[6 - bit_count[2:0]] = 1'b1;
            // cbValueChange on sar_bits fires automatically →
            // bridge sets dac_dirty=1 → alter applied at next $spice_sync.
            $display("t=%0t LATCH bit[%0d] Vout+=%f Vout-=%f Vdiff=%f → comp=%b  sar=%08b",
                $time, 7 - bit_count[2:0],
                Vout_plus, Vout_minus, Vdiff, comp_result[0], sar_bits);
`else
            // Standalone: inject synthetic ramp
            Vout_plus  = 0.9 + (bit_count * 0.05);
            Vout_minus = 0.9 - (bit_count * 0.05);
            Vdiff = Vout_plus - Vout_minus;
            comp_result = (Vdiff > 0.0) ? 1 : 0;
            sar_bits[7 - bit_count[2:0]] = comp_result[0];
            if (bit_count < 7)
                sar_bits[6 - bit_count[2:0]] = 1'b1;
            $display("t=%0t bit[%0d] Vout+=%f Vout-=%f → %b  sar=%08b",
                $time, 7 - bit_count[2:0],
                Vout_plus, Vout_minus, comp_result[0], sar_bits);
`endif
        end
    end

    // ── Synchronous state register ──────────────────────────
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= IDLE;
            bit_count  <= 0;
            sar_bits   <= 8'h00;
            sar_result <= 8'h00;
`ifdef MIXED_SIM
            Vout_plus   <= 0.0;
            Vout_minus  <= 0.0;
            Vin_analog  <= 0.0;
`endif
        end else begin
            state <= next_state;

            if (state == LATCH) begin
                bit_count <= bit_count + 1;
            end else if (state == SAMPLE) begin
                // BUG E FIX: pre-set sar_bits[7]=1 as the MSB trial value.
                // cbValueChange fires on sar_bits → bridge alters Vbit_p7/m7
                // so the DAC is loaded with the MSB trial before CONVERT→LATCH.
                sar_bits  <= 8'h80;
                bit_count <= 0;
            end else if (state == IDLE) begin
                bit_count <= 0;
                sar_bits  <= 8'h00;
            end

            if (state == OUTPUT)
                sar_result <= sar_bits;


        end
    end


    real VQbar;
    real      VoutFast_plus, VoutFast_minus;
    wire real      assigned_VoutFast_plus;
    assign assigned_VoutFast_plus = 10000.0 * (VoutFast_plus  - 0.9009);

    wire real      assigned_VoutFast_minus;
    assign assigned_VoutFast_minus = 10000.0 * (VoutFast_minus  - 0.9009);

    wire assigned_VQbar = 1.5 * (VQbar);

    reg clkFast   = 0;
    always #0.5 clkFast = ~clkFast; 
   
    // ── High-rate analog monitoring (clkFast, 1 GHz) ───────────────────────────
    // $spice_sync() here gives more SPICE time-points in the VCD — useful for
    // seeing analog waveforms without aliasing at the slower SAR clock rate.
    // The bridge injects expose_analog values (Vout_plus, VoutFast_plus etc.)
    // at each sync. No $get_analog_voltage or index tracking needed.
    always @(posedge clkFast) begin
`ifdef MIXED_SIM
        $spice_sync();
`endif
    end
   
   
    // ── Combinational next-state ────────────────────────────
    always @(*) begin
        next_state = state;
        phase_ctrl = 2'b00;
        sample_en  = 1'b0;
        comp_latch = 1'b0;

        case (state)
            IDLE:    next_state = SAMPLE;
            SAMPLE: begin
                sample_en  = 1'b1;
                phase_ctrl = 2'b01;
                next_state = CONVERT;
            end
            CONVERT: begin
                phase_ctrl = 2'b10;
                if (bit_count < 8) next_state = LATCH;
                else               next_state = OUTPUT;
            end
            LATCH: begin
                comp_latch = 1'b1;
                phase_ctrl = 2'b10;   // keep DAC→OTA path open during comparison read
                next_state = CONVERT;
            end
            OUTPUT: begin
                // sar_result is registered from sar_bits at this same posedge.
                // Display sar_bits here — it holds the final conversion result.
                $display("t=%0t SAR result = 0x%02h (%0d)  [Vin_analog=%.4f V]",
                         $time, sar_bits, sar_bits, Vin_analog);
                next_state = IDLE;
            end
            default: next_state = IDLE;
        endcase
    end

endmodule


// ── Testbench ────────────────────────────────────────────────────────────────
module tb_mixed;
    reg clk   = 0;
    reg rst_n = 0;
    real VQbar;

    integer outp_idx, outm_idx, inp_idx;

    always #5 clk = ~clk;   // 100 MHz

    initial begin
        $dumpfile("mixed_sim.vcd");
        $dumpvars(0, tb_mixed);

        // #1: wait past t=0 so ensure_spice_sync sees t_now > last_hs=0,
        // bootstraps NGSpice, and builds sig_map before we query indices.
        #1;
        $spice_sync();
        outp_idx = $analog_sig_index("outp");
        outm_idx = $analog_sig_index("outm");
        inp_idx  = $analog_sig_index("inp");

        #24  rst_n = 1;   // release reset at t=25ns (same as before)
        #1500 $finish;
    end

    digital_controller dut(
        .clk(clk), .rst_n(rst_n),
        .phase_ctrl(), .sample_en(), .comp_latch(), .sar_result()
    );
endmodule
