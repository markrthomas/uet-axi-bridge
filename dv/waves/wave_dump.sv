// ============================================================================
// dv/waves/wave_dump.sv — optional second top-level module that dumps the whole
// uet_axi_bridge hierarchy to VCD when run with +dumpfile=<path>.
//
// Compiled in only with WAVES=1 (dv/cocotb/Makefile adds it with
// `-s uet_wave_dump`, alongside the cocotb TOPLEVEL uet_axi_bridge). The design
// is small enough to dump in full; dv/waves/*.gtkw pick the signals to show.
// ============================================================================
module uet_wave_dump;
  string f;
  initial begin
    if ($value$plusargs("dumpfile=%s", f)) begin
      $dumpfile(f);
      $dumpvars(0, uet_axi_bridge);
    end
  end
endmodule
