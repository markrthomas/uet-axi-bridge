// =============================================================================
// fv_uet_rx_parser.sv — environment for the uet_rx_parser proof.
//
// Only constrains the DUT's inputs; the assertions (and the two assumptions
// that need the parser's view of the packet) live in uet_rx_parser_props.svh,
// included by the RTL under `ifdef FORMAL`.
//
//   * RX AXI4-Stream source: TVALID / TDATA / TKEEP / TLAST held until
//     accepted; header bytes, lengths and packet sizes otherwise free;
//   * payload sink: TREADY free (arbitrary back-pressure); enable and
//     desc_ready (the DMA can take a descriptor) free;
//   * MR_BASE / MR_LEN / R_KEY change only while the parser is idle;
//   * no valid during reset.
//
// Research/DV model.
// =============================================================================
`default_nettype none
`include "uet_pkg.sv"

module fv_uet_rx_parser (
    input wire          clk,
    input wire          rst_n,
    input wire          enable,
    input wire          desc_ready,
    input wire [63:0]   cfg_mr_base,
    input wire [31:0]   cfg_mr_len,
    input wire [31:0]   cfg_mr_rkey,
    input wire [511:0]  s_axis_rx_tdata,
    input wire [63:0]   s_axis_rx_tkeep,
    input wire          s_axis_rx_tvalid,
    input wire          s_axis_rx_tlast,
    input wire          m_pl_tready
);
  wire                 s_axis_rx_tready, m_desc_valid, m_pl_tvalid, m_pl_tlast;
  wire                 rx_pkt_inc, rkey_err, bounds_err, trunc_err, busy;
  wire                 frame_end, frame_abort;
  wire [15:0]          frame_psn;
  uet_pkg::wr_desc_t   m_desc;
  wire [8*42-1:0]      m_outer;
  wire [511:0]         m_pl_tdata;
  wire [63:0]          m_pl_tkeep;

  uet_rx_parser dut (
      .clk(clk), .rst_n(rst_n), .enable(enable), .desc_ready(desc_ready),
      .cfg_mr_base(cfg_mr_base), .cfg_mr_len(cfg_mr_len), .cfg_mr_rkey(cfg_mr_rkey),
      .s_axis_rx_tdata(s_axis_rx_tdata), .s_axis_rx_tkeep(s_axis_rx_tkeep),
      .s_axis_rx_tvalid(s_axis_rx_tvalid), .s_axis_rx_tready(s_axis_rx_tready),
      .s_axis_rx_tlast(s_axis_rx_tlast),
      .m_desc(m_desc), .m_outer(m_outer), .m_desc_valid(m_desc_valid),
      .m_pl_tdata(m_pl_tdata), .m_pl_tkeep(m_pl_tkeep), .m_pl_tvalid(m_pl_tvalid),
      .m_pl_tready(m_pl_tready), .m_pl_tlast(m_pl_tlast),
      .rx_pkt_inc(rx_pkt_inc), .rkey_err(rkey_err), .bounds_err(bounds_err),
      .trunc_err(trunc_err), .busy(busy), .frame_end(frame_end), .frame_abort(frame_abort),
      .frame_psn(frame_psn));

  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) if (!f_past_valid) assume (!rst_n);

  // previous-cycle snapshot (explicit; see fv_uet_csr.sv)
  reg         p_rst_n, p_stall, p_busy;
  reg [511:0] p_tdata;
  reg [63:0]  p_tkeep, p_base;
  reg         p_tlast;
  reg [31:0]  p_len, p_rkey;
  always @(posedge clk) begin
    p_rst_n <= rst_n;
    p_stall <= s_axis_rx_tvalid && !s_axis_rx_tready;
    p_busy  <= busy;
    p_tdata <= s_axis_rx_tdata; p_tkeep <= s_axis_rx_tkeep; p_tlast <= s_axis_rx_tlast;
    p_base  <= cfg_mr_base;     p_len   <= cfg_mr_len;      p_rkey  <= cfg_mr_rkey;
  end

  always @(*) begin
    if (!rst_n) assume (!s_axis_rx_tvalid);
    if (f_past_valid && rst_n && p_rst_n) begin
      if (p_stall)
        assume (s_axis_rx_tvalid && s_axis_rx_tdata == p_tdata &&
                s_axis_rx_tkeep == p_tkeep && s_axis_rx_tlast == p_tlast);
      if (busy || p_busy)
        assume (cfg_mr_base == p_base && cfg_mr_len == p_len && cfg_mr_rkey == p_rkey);
    end
  end
endmodule
`default_nettype wire
