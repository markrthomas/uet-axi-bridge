// =============================================================================
// dv/uvm/verilator/uet_bus_if.sv — every uet_axi_bridge port in one interface.
//
// Style (for Verilator): no clocking blocks. Agents drive with non-blocking
// assignments right after @(posedge clk) and sample right after
// @(posedge clk) (the values the DUT saw on that edge).
// =============================================================================
interface uet_bus_if (input logic clk);
  logic         rst_n;
  // AXI4-Lite CSR slave
  logic [11:0]  s_axil_awaddr;  logic s_axil_awvalid; logic s_axil_awready;
  logic [31:0]  s_axil_wdata;   logic [3:0] s_axil_wstrb;
  logic         s_axil_wvalid;  logic s_axil_wready;
  logic [1:0]   s_axil_bresp;   logic s_axil_bvalid;  logic s_axil_bready;
  logic [11:0]  s_axil_araddr;  logic s_axil_arvalid; logic s_axil_arready;
  logic [31:0]  s_axil_rdata;   logic [1:0] s_axil_rresp;
  logic         s_axil_rvalid;  logic s_axil_rready;
  // RX AXI4-Stream (MAC -> bridge)
  logic [511:0] rx_tdata;  logic [63:0] rx_tkeep;
  logic         rx_tvalid; logic rx_tready; logic rx_tlast;
  // TX AXI4-Stream (bridge -> MAC, ACKs)
  logic [511:0] tx_tdata;  logic [63:0] tx_tkeep;
  logic         tx_tvalid; logic tx_tready; logic tx_tlast;
  // AXI4 write master (bridge -> host memory)
  logic [63:0]  awaddr; logic [7:0] awlen; logic [2:0] awsize; logic [1:0] awburst;
  logic         awvalid; logic awready;
  logic [511:0] wdata;  logic [63:0] wstrb; logic wlast; logic wvalid; logic wready;
  logic [1:0]   bresp;  logic bvalid; logic bready;
endinterface
