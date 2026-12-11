// =============================================================================
// fv_uet_axi_dma_wr.sv — environment for the uet_axi_dma_wr proof.
//
// Only constrains the DUT's inputs; the assertions live in
// uet_axi_dma_wr_props.svh (included by the RTL under `ifdef FORMAL`).
//
//   * descriptor: offered only while the engine is idle (the parser admits a
//     packet only when the DMA is free); length <= `FV_DMA_MAXLEN; the address
//     leaves headroom so addr + len cannot wrap 2^64;
//   * payload AXI4-Stream source: TVALID/TDATA held until accepted;
//   * parser abort: only while busy, with no payload offered, held until idle;
//   * AXI4 slave: B only for a burst whose WLAST has gone, held until BREADY;
//     AWREADY / WREADY completely free (arbitrary back-pressure);
//   * no valids during reset.
//
// Research/DV model.
// =============================================================================
`default_nettype none
`include "uet_pkg.sv"

module fv_uet_axi_dma_wr (
    input wire          clk,
    input wire          rst_n,
    input wire [63:0]   d_addr,
    input wire [31:0]   d_len,
    input wire [15:0]   d_psn,
    input wire [15:0]   d_msg_id,
    input wire          s_desc_valid,
    input wire [511:0]  s_pl_tdata,
    input wire [63:0]   s_pl_tkeep,
    input wire          s_pl_tvalid,
    input wire          s_pl_tlast,
    input wire          pl_abort,
    input wire          m_axi_awready,
    input wire          m_axi_wready,
    input wire [1:0]    m_axi_bresp,
    input wire          m_axi_bvalid
);
  wire         busy, s_pl_tready;
  wire [63:0]  m_axi_awaddr;
  wire [7:0]   m_axi_awlen;
  wire [2:0]   m_axi_awsize;
  wire [1:0]   m_axi_awburst;
  wire         m_axi_awvalid, m_axi_wlast, m_axi_wvalid, m_axi_bready;
  wire [511:0] m_axi_wdata;
  wire [63:0]  m_axi_wstrb;
  wire         commit_valid;
  wire [15:0]  commit_psn;

  uet_pkg::wr_desc_t desc;
  assign desc = {d_addr, d_len, d_psn, d_msg_id};

  uet_axi_dma_wr dut (
      .clk(clk), .rst_n(rst_n),
      .s_desc(desc), .s_desc_valid(s_desc_valid), .busy(busy),
      .s_pl_tdata(s_pl_tdata), .s_pl_tkeep(s_pl_tkeep), .s_pl_tvalid(s_pl_tvalid),
      .s_pl_tready(s_pl_tready), .s_pl_tlast(s_pl_tlast), .pl_abort(pl_abort),
      .m_axi_awaddr(m_axi_awaddr), .m_axi_awlen(m_axi_awlen),
      .m_axi_awsize(m_axi_awsize), .m_axi_awburst(m_axi_awburst),
      .m_axi_awvalid(m_axi_awvalid), .m_axi_awready(m_axi_awready),
      .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb), .m_axi_wlast(m_axi_wlast),
      .m_axi_wvalid(m_axi_wvalid), .m_axi_wready(m_axi_wready),
      .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(m_axi_bready),
      .commit_valid(commit_valid), .commit_psn(commit_psn));

  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) if (!f_past_valid) assume (!rst_n);

  // ---- previous-cycle snapshot (explicit; see fv_uet_csr.sv) ----------------
  reg         p_rst_n, p_pl_stall, p_b_stall, p_abort;
  reg [511:0] p_tdata;
  reg [1:0]   p_bresp;
  reg         e_b_owed;                       // a WLAST went, its B not yet
  always @(posedge clk) begin
    p_rst_n    <= rst_n;
    p_pl_stall <= s_pl_tvalid && !s_pl_tready;
    p_b_stall  <= m_axi_bvalid && !m_axi_bready;
    p_tdata    <= s_pl_tdata;
    p_bresp    <= m_axi_bresp;
    p_abort    <= pl_abort;
    if (!rst_n)                                     e_b_owed <= 1'b0;
    else if (m_axi_wvalid && m_axi_wready && m_axi_wlast) e_b_owed <= 1'b1;
    else if (m_axi_bvalid && m_axi_bready)          e_b_owed <= 1'b0;
  end

  always @(*) begin
    if (!rst_n) assume (!s_desc_valid && !s_pl_tvalid && !m_axi_bvalid);
    if (s_desc_valid) begin
      assume (!busy);
      assume (d_len <= `FV_DMA_MAXLEN);   // default in uet_axi_dma_wr_props.svh
      assume (d_addr[63:62] == 2'b00);
    end
    if (m_axi_bvalid) assume (e_b_owed);
    // parser abort: only while a packet is in progress, no payload with it
    // (the parser offers none in S_ABORT), held until the engine is idle
    if (pl_abort) assume (busy && !s_pl_tvalid);
`ifdef FV_DMA_DATA
    assume (!pl_abort);               // placement is checked for whole packets
`endif
`ifndef FV_DMA_DATA
    // protocol job: payload values never steer control, so pin them to zero
    // while TVALID is high and keep the 512-bit lane shifter out of the
    // solver's way. The data job (-D FV_DMA_DATA) frees them and checks
    // placement instead. With TVALID low TDATA is free in both jobs: the parser
    // does not hold it there (S_ABORT, header beats), so W must not follow it.
    if (s_pl_tvalid) assume (s_pl_tdata == '0);
`endif
    if (f_past_valid && rst_n && p_rst_n) begin
      if (p_pl_stall) assume (s_pl_tvalid && s_pl_tdata == p_tdata);
      if (p_b_stall)  assume (m_axi_bvalid && m_axi_bresp == p_bresp);
      if (p_abort && busy) assume (pl_abort);
    end
  end

  // the B-owed tracker above must agree with the DUT (BREADY = waiting for B)
  always @(*) if (f_past_valid && rst_n) assert (e_b_owed == m_axi_bready);
endmodule
`default_nettype wire
