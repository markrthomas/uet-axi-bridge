// =============================================================================
// fv_uet_axi_dma_wr.sv — environment for the uet_axi_dma_wr proof.
//
// Only constrains the DUT's inputs; the assertions live in
// uet_axi_dma_wr_props.svh (included by the RTL under `ifdef FORMAL`).
//
//   * descriptor: offered only while desc_ready (the issue side is idle;
//     bursts of earlier packets may still await their B); length <=
//     `FV_DMA_MAXLEN; the address leaves headroom so addr + len cannot wrap;
//   * payload AXI4-Stream source: TVALID/TDATA held until accepted; payload
//     only for the packet in the issue side, at most ceil(len/64) beats, none
//     after its frame ended;
//   * frame end (the parser's frame_end / frame_abort pulses): exactly what
//     uet_rx_parser produces — once per packet, in its descriptor cycle or
//     later; a whole end only after every payload beat (with the last one at
//     the latest); an abort (frame ended short) only with a payload beat
//     being taken. Its once-per-packet rule is assumed in
//     uet_axi_dma_wr_props.svh, on the same token shadow the invariants use.
//   * AXI4 slave: B only for a burst whose WLAST has gone (any number owed, in
//     order), held until BREADY; AWREADY / WREADY completely free;
//   * MAX_OUT = FV_OUT (2): bursts the engine may keep in flight;
//   * no valids during reset.
//
// Research/DV model.
// =============================================================================
`default_nettype none
`include "uet_pkg.sv"

module fv_uet_axi_dma_wr #(
    parameter int FV_OUT = 2
) (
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
    input wire          frame_end,
    input wire          frame_abort,
    input wire          m_axi_awready,
    input wire          m_axi_wready,
    input wire [1:0]    m_axi_bresp,
    input wire          m_axi_bvalid
);
  wire         busy, desc_ready, s_pl_tready;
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

  uet_axi_dma_wr #(.MAX_OUT(FV_OUT)) dut (
      .clk(clk), .rst_n(rst_n),
      .s_desc(desc), .s_desc_valid(s_desc_valid),
      .desc_ready(desc_ready), .busy(busy),
      .s_pl_tdata(s_pl_tdata), .s_pl_tkeep(s_pl_tkeep), .s_pl_tvalid(s_pl_tvalid),
      .s_pl_tready(s_pl_tready), .s_pl_tlast(s_pl_tlast),
      .frame_end(frame_end), .frame_abort(frame_abort),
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
  reg         p_rst_n, p_pl_stall, p_b_stall;
  reg [511:0] p_tdata;
  reg [1:0]   p_bresp;
  always @(posedge clk) begin
    p_rst_n    <= rst_n;
    p_pl_stall <= s_pl_tvalid && !s_pl_tready;
    p_b_stall  <= m_axi_bvalid && !m_axi_bready;
    p_tdata    <= s_pl_tdata;
    p_bresp    <= m_axi_bresp;
  end

  always @(*) begin
    if (!rst_n) assume (!s_desc_valid && !s_pl_tvalid && !m_axi_bvalid);
    if (s_desc_valid) begin
      assume (desc_ready);
      assume (d_len <= `FV_DMA_MAXLEN);   // default in uet_axi_dma_wr_props.svh
      assume (d_addr[63:62] == 2'b00);
    end
    // "B only for a burst that is done (AW + WLAST)", the payload / frame-end
    // rules that depend on the packet in hand are assumed in
    // uet_axi_dma_wr_props.svh, on the shadow state its invariants use
    // (Yosys 0.33 has no hierarchical references to tie a copy here to it)
    if (frame_abort) assume (frame_end);
`ifdef FV_DMA_DATA
    assume (!frame_abort);            // placement is checked for whole packets
`endif
`ifndef FV_DMA_DATA
    // protocol job: payload values never steer control, so pin them to zero
    // while TVALID is high and keep the 512-bit lane shifter out of the
    // solver's way. The data job (-D FV_DMA_DATA) frees them and checks
    // placement instead. With TVALID low TDATA is free in both jobs: the parser
    // does not hold it there (header beats, between frames), so W must not
    // follow it.
    if (s_pl_tvalid) assume (s_pl_tdata == '0);
`endif
    if (f_past_valid && rst_n && p_rst_n) begin
      if (p_pl_stall) assume (s_pl_tvalid && s_pl_tdata == p_tdata);
      if (p_b_stall)  assume (m_axi_bvalid && m_axi_bresp == p_bresp);
    end
  end


endmodule
`default_nettype wire
