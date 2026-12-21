// =============================================================================
// dv/uvm/verilator/tb_top.sv — UVM testbench top for uet_axi_bridge
// (Accellera uvm-core on Verilator --timing): clock, reset, DUT, config_db,
// run_test(). Pick the test with +UVM_TESTNAME=<name>.
// =============================================================================
`timescale 1ns/1ps
`include "uvm_macros.svh"

module tb_top;
  import uvm_pkg::*;
  import uet_uvm_pkg::*;

  logic clk = 1'b0;
  always #2 clk = ~clk;                       // 250 MHz

  uet_bus_if bus (clk);

  // AXI write bursts the DMA keeps in flight (the bridge's DMA_OUTSTANDING);
  // published to the tests through the config_db
  localparam int DMA_OUT = 4;

  uet_axi_bridge #(.DMA_OUTSTANDING(DMA_OUT)) dut (
    .clk(clk), .rst_n(bus.rst_n),
    .s_axis_rx_tdata(bus.rx_tdata), .s_axis_rx_tkeep(bus.rx_tkeep),
    .s_axis_rx_tvalid(bus.rx_tvalid), .s_axis_rx_tready(bus.rx_tready),
    .s_axis_rx_tlast(bus.rx_tlast),
    .m_axis_tx_tdata(bus.tx_tdata), .m_axis_tx_tkeep(bus.tx_tkeep),
    .m_axis_tx_tvalid(bus.tx_tvalid), .m_axis_tx_tready(bus.tx_tready),
    .m_axis_tx_tlast(bus.tx_tlast),
    .m_axi_awaddr(bus.awaddr), .m_axi_awlen(bus.awlen), .m_axi_awsize(bus.awsize),
    .m_axi_awburst(bus.awburst), .m_axi_awvalid(bus.awvalid), .m_axi_awready(bus.awready),
    .m_axi_wdata(bus.wdata), .m_axi_wstrb(bus.wstrb), .m_axi_wlast(bus.wlast),
    .m_axi_wvalid(bus.wvalid), .m_axi_wready(bus.wready),
    .m_axi_bresp(bus.bresp), .m_axi_bvalid(bus.bvalid), .m_axi_bready(bus.bready),
    .s_axil_awaddr(bus.s_axil_awaddr), .s_axil_awvalid(bus.s_axil_awvalid),
    .s_axil_awready(bus.s_axil_awready), .s_axil_wdata(bus.s_axil_wdata),
    .s_axil_wstrb(bus.s_axil_wstrb), .s_axil_wvalid(bus.s_axil_wvalid),
    .s_axil_wready(bus.s_axil_wready), .s_axil_bresp(bus.s_axil_bresp),
    .s_axil_bvalid(bus.s_axil_bvalid), .s_axil_bready(bus.s_axil_bready),
    .s_axil_araddr(bus.s_axil_araddr), .s_axil_arvalid(bus.s_axil_arvalid),
    .s_axil_arready(bus.s_axil_arready), .s_axil_rdata(bus.s_axil_rdata),
    .s_axil_rresp(bus.s_axil_rresp), .s_axil_rvalid(bus.s_axil_rvalid),
    .s_axil_rready(bus.s_axil_rready));

  initial begin
    bus.rst_n = 1'b0;
    repeat (8) @(posedge clk);
    bus.rst_n <= 1'b1;
  end

  initial begin
    uvm_config_db#(virtual uet_bus_if)::set(null, "*", "vif", bus);
    uvm_config_db#(int)::set(null, "*", "dma_outstanding", DMA_OUT);
    run_test();
  end

  initial begin
    #20ms;
    $display("UVM FAIL: global timeout");
    $finish;
  end
endmodule
