module DSMCounter(
    input i_clk,
    input i_rst,
    input i_Qbar,

    output reg[31:0] o_cntQbar,
    output reg o_ready
);
 parameter CNT_CLK = 22;

 reg [31:0] cnt;
 reg [31:0] cntQbar;
 reg [31:0] cntTotal;



 always @(posedge i_clk) begin
    if(i_rst) begin
	cnt <= 0;
	cntQbar <= 0;
	o_cntQbar <= 0;
	o_ready <= 0;
	cntTotal <= 0;
    end else begin
	o_ready <= 0;
	cntTotal <= cntTotal + 1;
	if(i_Qbar == 1) begin
		cntQbar <= cntQbar + 1;
	end
	if(cnt == CNT_CLK-1) begin
		o_cntQbar <= cntQbar;
		o_ready <= 1;
		cnt <= 0;
		cntQbar <= 0;
	end else begin
	    cnt <= cnt + 1;
	end
    end
 end

endmodule




module tb_mixed;
    parameter CNT_CLK = 22;

    reg clk   = 0;
    reg rst_n = 0;

    localparam vref = 1.0;
    real levelHi = vref * 0.9;
    real levelLo = vref * 0.1;

    integer outp_idx, outm_idx, inp_idx, Qbar_idx;

    always #5 clk = ~clk;   // 100 MHz

//    initial begin
//	clk = 0;          // start low
//	#2;               // wait 2 time units
//	forever #5 clk = ~clk;   // then toggle every 5
//    end

    reg clkFast   = 0;
    always #0.2 clkFast = ~clkFast; 

    reg bbb = 1;
    wire assigned_bbb = bbb;

    ////analog voltages which we send to netlist througth bridge
    real VI =0.64;
    real assigned_VI = VI;

    //// analog signals set by bridge need to be used (at least in assign expression)
    //// due to make icarus to NOT optimise them out
    real VQbar, vbuck, vbucki, analogClk, phi1, phi2, aaa;
    wire assigned_VQbar;
    assign assigned_VQbar = VQbar;
    wire assigned_vbuck;
    assign assigned_vbuck = vbuck;
    wire assigned_vbucki;
    assign assigned_vbucki = vbucki;
    wire assigned_analogClk;
    assign assigned_analogClk = analogClk;
    wire assigned_phi1;
    assign assigned_phi1 = phi1;
    wire assigned_phi2;
    assign assigned_phi2 = phi2;


    reg clkPhi2;
//    wire assigned_clkPhi2 = clkPhi2;
    reg Qbar;

    // ── High-rate analog monitoring (clkFast, 1 GHz) ───────────────────────────
    // $spice_sync() here gives more SPICE time-points in the VCD — useful for
    // seeing analog waveforms without aliasing at the slower clock rate.
    // The bridge injects expose_analog values (Vout_plus, VoutFast_plus etc.)
    // at each sync. No $get_analog_voltage or index tracking needed.
//    always @(posedge clkFast) begin
//`ifdef MIXED_SIM
//        $spice_sync();
//`endif
//    end


    // ── High-rate analog monitoring (clkFast, 1 GHz) ───────────────────────────
    // $spice_sync() here gives more SPICE time-points in the VCD — useful for
    // seeing analog waveforms without aliasing at the slower clock rate.
    // The bridge injects expose_analog values (Vout_plus, VoutFast_plus etc.)
    // at each sync. No $get_analog_voltage or index tracking needed.
    always @(posedge clkFast) begin
`ifdef MIXED_SIM
        $spice_sync();
	//Qbar = $analog_sig_name(Qbar_idx);
`endif
	$display("verilog time=%0t", $time);

	clkPhi2 = (phi2 > levelHi)? 1 :0 ;
	Qbar = (VQbar > levelHi)? 1 :0 ;

    end

//    always begin
//       integer i;
//       for (i = 0; i < 7; i = i + 1) begin
//          @(posedge clk);
//       end
//       // do something
//    end






    initial begin
        $dumpfile("mixed_sim.vcd");
        $dumpvars(0, tb_mixed);
	
        // #1: wait past t=0 so ensure_spice_sync sees t_now > last_hs=0,
        // bootstraps NGSpice, and builds sig_map before we query indices.
        #1;
`ifdef MIXED_SIM
        $spice_sync();
`endif

        //outp_idx = $analog_sig_index("outp");
        //outm_idx = $analog_sig_index("outm");
        //inp_idx  = $analog_sig_index("inp");
        //Qbar_idx  = $analog_sig_index("Qbar");

        #24  rst_n = 1;   // release reset at t=25ns (same as before)
	#1500 $finish;
    end

/*
    initial begin
	#350 VI = 0.6;
	#350 VI = 0.55;
	#350 VI = 0.5;
	#350 VI = 0.45;
    end
*/

function integer spice_sync(input real v);
`ifdef MIXED_SIM
    $spice_sync();
`endif
endfunction

initial begin
`ifdef MIXED_SIM
    #1 $spice_sync();
`endif
    for (integer j = 0; j < 5; j = j + 1) begin
        for (integer i = 0; i < CNT_CLK; i = i + 1) begin
	    @(posedge clkPhi2);
`ifdef MIXED_SIM
		 $spice_sync();
`endif
        end
	VI = VI - 0.03;
`ifdef MIXED_SIM
	$spice_sync();
`endif
    end
end


/* TODO: why VI stay unchanged by this task?
task
swipVI;
begin
`ifdef MIXED_SIM
    #1 $spice_sync();
`endif
    for (integer j = 0; j < 5; j = j + 1) begin
        for (integer i = 0; i < CNT_CLK; i = i + 1) begin
	    @(posedge clkPhi2)
`ifdef MIXED_SIM
		 $spice_sync();
`else
		;
`endif
        end
	VI = VI - 0.03;
	$spice_sync();
    end

end
endtask
*/

/*  ////example of task
task 
//automatic
drive_voltage_ramp;
        input real start_v;
        input real end_v;
        input integer steps;
        real step_size;
        integer i;
    begin
        step_size = (end_v - start_v) / steps;

        $display("=== Starting voltage ramp: %.3f → %.3f V (%0d steps) ===", 
                 start_v, end_v, steps);

        for (i = 0; i <= steps; i = i + 1) begin
            analog_voltage = start_v + i * step_size;   // ← real changes here

            // Let SPICE see the new value and settle a little
            #10;                     // 10 ns per step

            $display("t=%0t  analog_voltage = %.4f V", $time, analog_voltage);
        end

        $display("=== Voltage ramp finished ===\n");
 end
endtask
*/


`ifndef MIXED_SIM
    //// emulate Qbar when simulationg without SPICE analog domain
    reg emulatedQbar;
    reg [31:0] emulatedCntQbar;
    always @(posedge clk) begin
	if(rst_n == 0) begin
	    emulatedQbar <= 0;
	    emulatedCntQbar <= 0;
	end else begin
	    emulatedQbar <= 0;
	    emulatedCntQbar <= emulatedCntQbar + 1;
	    if(emulatedCntQbar == 5) begin
		emulatedCntQbar <= 0;
		emulatedQbar <= 1;
	    end
	end
    end
`endif


    defparam dut.CNT_CLK = CNT_CLK;
    DSMCounter dut (
`ifdef MIXED_SIM
	.i_clk(clkPhi2),
`else
	.i_clk(clk),
`endif
	.i_rst(~rst_n),
`ifdef MIXED_SIM
	.i_Qbar(Qbar),
`else
	.i_Qbar(emulatedQbar),
`endif

	.o_cntQbar()
    );

endmodule
