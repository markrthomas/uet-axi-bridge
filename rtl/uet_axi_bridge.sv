// =============================================================================
// uet_axi_bridge.sv — top-level structural wrapper.
//
// v1 wiring: CSR block (uet_csr) -> RX header parser (uet_rx_parser) ->
// AXI4-MM write engine (uet_axi_dma_wr, DMA_OUTSTANDING bursts in flight) ->
// PSN scoreboard (uet_pds_tracker,
// WIN = PSN_WIN) -> TX ACK framer (uet_tx_framer).
//
// Research/DV model, NOT a compliant UET or AXI implementation.
// =============================================================================
`include "uet_pkg.sv"

module uet_axi_bridge #(
    parameter int DATA_W = 512,
    parameter int ADDR_W = 64,
    parameter int KEEP_W = DATA_W/8,
    // AXI write bursts the DMA keeps in flight (1 = wait for each B before
    // the next AW); see docs/THROUGHPUT.md
    parameter int DMA_OUTSTANDING = 8
) (
    input  logic                clk,
    input  logic                rst_n,

    // 1. Network RX (from Ethernet MAC) — 512b AXI4-Stream slave
    input  logic [DATA_W-1:0]   s_axis_rx_tdata,
    input  logic [KEEP_W-1:0]   s_axis_rx_tkeep,
    input  logic                s_axis_rx_tvalid,
    output logic                s_axis_rx_tready,
    input  logic                s_axis_rx_tlast,

    // 2. Network TX (to Ethernet MAC) — 512b AXI4-Stream master
    output logic [DATA_W-1:0]   m_axis_tx_tdata,
    output logic [KEEP_W-1:0]   m_axis_tx_tkeep,
    output logic                m_axis_tx_tvalid,
    input  logic                m_axis_tx_tready,
    output logic                m_axis_tx_tlast,

    // 3. Host Memory Master (AXI4-MM write channels)
    output logic [ADDR_W-1:0]   m_axi_awaddr,
    output logic [7:0]          m_axi_awlen,
    output logic [2:0]          m_axi_awsize,
    output logic [1:0]          m_axi_awburst,
    output logic                m_axi_awvalid,
    input  logic                m_axi_awready,
    output logic [DATA_W-1:0]   m_axi_wdata,
    output logic [KEEP_W-1:0]   m_axi_wstrb,
    output logic                m_axi_wlast,
    output logic                m_axi_wvalid,
    input  logic                m_axi_wready,
    input  logic [1:0]          m_axi_bresp,
    input  logic                m_axi_bvalid,
    output logic                m_axi_bready,

    // 4. CSR control (AXI4-Lite slave)
    input  logic [11:0]         s_axil_awaddr,
    input  logic                s_axil_awvalid,
    output logic                s_axil_awready,
    input  logic [31:0]         s_axil_wdata,
    input  logic [3:0]          s_axil_wstrb,
    input  logic                s_axil_wvalid,
    output logic                s_axil_wready,
    output logic [1:0]          s_axil_bresp,
    output logic                s_axil_bvalid,
    input  logic                s_axil_bready,
    input  logic [11:0]         s_axil_araddr,
    input  logic                s_axil_arvalid,
    output logic                s_axil_arready,
    output logic [31:0]         s_axil_rdata,
    output logic [1:0]          s_axil_rresp,
    output logic                s_axil_rvalid,
    input  logic                s_axil_rready
);

  // ---- CSR <-> datapath -----------------------------------------------------
  logic        cfg_enable, cfg_soft_reset, cfg_nack_dis;
  logic [63:0] cfg_mr_base;
  logic [31:0] cfg_mr_len, cfg_mr_rkey;
  logic [15:0] cfg_base_psn;
  logic        sts_rx_pkt_inc, sts_rkey_err, sts_bounds_err, sts_trunc_err;
  logic        sts_busy, rx_busy;

  // parser -> DMA
  uet_pkg::wr_desc_t             rx_desc;
  logic                          rx_desc_valid;
  logic [8*uet_pkg::OUTER_LEN-1:0] rx_outer;
  logic                          dma_busy, dma_desc_ready;
  logic [DATA_W-1:0]             pl_tdata;
  logic [KEEP_W-1:0]             pl_tkeep;
  logic                          pl_tvalid, pl_tready, pl_tlast;
  logic                          frame_end, frame_abort;
  logic [15:0]                   frame_psn;
  logic                          commit_valid;
  logic [15:0]                   commit_psn;

  // scoreboard -> framer
  logic                          ack_valid;
  logic [15:0]                   ack_cum_psn, pds_base_psn;
  logic [uet_pkg::PSN_WIN-1:0]   ack_sack;
  logic                          oow_valid;
  logic [15:0]                   oow_psn;

  // ---- NACK sources ---------------------------------------------------------
  // rejected on the header beat (R_Key / bounds: that packet's own PSN and
  // outer header), truncated (frame_abort), or committed ahead of the PSN
  // window (tracker). The parser's two can't coincide (header beat vs frame
  // end); a tracker NACK in the same clock as one of them loses and counts as
  // a drop, like a NACK that finds the framer's slot taken.
  logic                          nk_rej, nk_valid, nk_own, nk_lost, tx_nack_sent, tx_nack_drop;
  logic [7:0]                    nk_code;
  logic [15:0]                   nk_psn;

  uet_csr u_csr (
    .clk            (clk),
    .rst_n          (rst_n),
    .s_axil_awaddr  (s_axil_awaddr),
    .s_axil_awvalid (s_axil_awvalid),
    .s_axil_awready (s_axil_awready),
    .s_axil_wdata   (s_axil_wdata),
    .s_axil_wstrb   (s_axil_wstrb),
    .s_axil_wvalid  (s_axil_wvalid),
    .s_axil_wready  (s_axil_wready),
    .s_axil_bresp   (s_axil_bresp),
    .s_axil_bvalid  (s_axil_bvalid),
    .s_axil_bready  (s_axil_bready),
    .s_axil_araddr  (s_axil_araddr),
    .s_axil_arvalid (s_axil_arvalid),
    .s_axil_arready (s_axil_arready),
    .s_axil_rdata   (s_axil_rdata),
    .s_axil_rresp   (s_axil_rresp),
    .s_axil_rvalid  (s_axil_rvalid),
    .s_axil_rready  (s_axil_rready),
    .cfg_enable     (cfg_enable),
    .cfg_nack_dis   (cfg_nack_dis),
    .cfg_soft_reset (cfg_soft_reset),
    .cfg_mr_base    (cfg_mr_base),
    .cfg_mr_len     (cfg_mr_len),
    .cfg_mr_rkey    (cfg_mr_rkey),
    .cfg_base_psn   (cfg_base_psn),
    .sts_busy       (sts_busy),
    .sts_rx_pkt_inc (sts_rx_pkt_inc),
    .sts_rkey_err   (sts_rkey_err),
    .sts_bounds_err (sts_bounds_err),
    .sts_trunc_err  (sts_trunc_err),
    .sts_commit_inc (commit_valid),
    .sts_nack_sent  (tx_nack_sent),
    .sts_nack_drop  ({1'b0, tx_nack_drop} + {1'b0, nk_lost}),
    .sts_exp_psn    (pds_base_psn)
  );

  uet_rx_parser u_rx_parser (
    .clk              (clk),
    .rst_n            (rst_n),
    .enable           (cfg_enable),
    .desc_ready       (dma_desc_ready),  // header beat waits for the DMA's issue side
    .cfg_mr_base      (cfg_mr_base),
    .cfg_mr_len       (cfg_mr_len),
    .cfg_mr_rkey      (cfg_mr_rkey),
    .s_axis_rx_tdata  (s_axis_rx_tdata),
    .s_axis_rx_tkeep  (s_axis_rx_tkeep),
    .s_axis_rx_tvalid (s_axis_rx_tvalid),
    .s_axis_rx_tready (s_axis_rx_tready),
    .s_axis_rx_tlast  (s_axis_rx_tlast),
    .m_desc           (rx_desc),
    .m_outer          (rx_outer),
    .m_desc_valid     (rx_desc_valid),
    .m_pl_tdata       (pl_tdata),
    .m_pl_tkeep       (pl_tkeep),
    .m_pl_tvalid      (pl_tvalid),
    .m_pl_tready      (pl_tready),
    .m_pl_tlast       (pl_tlast),
    .rx_pkt_inc       (sts_rx_pkt_inc),
    .rkey_err         (sts_rkey_err),
    .bounds_err       (sts_bounds_err),
    .busy             (rx_busy),
    .trunc_err        (sts_trunc_err),
    .frame_end        (frame_end),
    .frame_abort      (frame_abort),
    .frame_psn        (frame_psn)
  );

  // ACTIVE reflects a packet in the parser or a write still in flight
  assign sts_busy = rx_busy | dma_busy;

  uet_axi_dma_wr #(.MAX_OUT(DMA_OUTSTANDING)) u_dma (
    .clk           (clk),
    .rst_n         (rst_n),
    .s_desc        (rx_desc),
    .s_desc_valid  (rx_desc_valid),
    .desc_ready    (dma_desc_ready),
    .busy          (dma_busy),
    .s_pl_tdata    (pl_tdata),
    .s_pl_tkeep    (pl_tkeep),
    .s_pl_tvalid   (pl_tvalid),
    .s_pl_tready   (pl_tready),
    .s_pl_tlast    (pl_tlast),
    .frame_end     (frame_end),
    .frame_abort   (frame_abort),
    .m_axi_awaddr  (m_axi_awaddr),
    .m_axi_awlen   (m_axi_awlen),
    .m_axi_awsize  (m_axi_awsize),
    .m_axi_awburst (m_axi_awburst),
    .m_axi_awvalid (m_axi_awvalid),
    .m_axi_awready (m_axi_awready),
    .m_axi_wdata   (m_axi_wdata),
    .m_axi_wstrb   (m_axi_wstrb),
    .m_axi_wlast   (m_axi_wlast),
    .m_axi_wvalid  (m_axi_wvalid),
    .m_axi_wready  (m_axi_wready),
    .m_axi_bresp   (m_axi_bresp),
    .m_axi_bvalid  (m_axi_bvalid),
    .m_axi_bready  (m_axi_bready),
    .commit_valid  (commit_valid),
    .commit_psn    (commit_psn)
  );

  // ---- PSN scoreboard + TX ACK framer ---------------------------------------
  uet_pds_tracker u_pds (
    .clk           (clk),
    .rst_n         (rst_n),
    .soft_reset    (cfg_soft_reset),
    .base_psn_init (cfg_base_psn),
    .commit_valid  (commit_valid),
    .commit_psn    (commit_psn),
    .ack_valid     (ack_valid),
    .ack_cum_psn   (ack_cum_psn),
    .ack_sack      (ack_sack),
    .base_psn      (pds_base_psn),
    .oow_valid     (oow_valid),
    .oow_psn       (oow_psn)
  );

  assign nk_rej   = sts_rkey_err | sts_bounds_err;
  assign nk_valid = nk_rej | frame_abort | oow_valid;
  assign nk_own   = nk_rej;
  assign nk_code  = sts_rkey_err   ? uet_pkg::NACK_RKEY   :
                    sts_bounds_err ? uet_pkg::NACK_BOUNDS :
                    frame_abort    ? uet_pkg::NACK_TRUNC  : uet_pkg::NACK_OOW;
  assign nk_psn   = nk_rej ? rx_desc.psn : frame_abort ? frame_psn : oow_psn;
  assign nk_lost  = oow_valid & (nk_rej | frame_abort) & ~cfg_nack_dis;

  uet_tx_framer u_tx (
    .clk              (clk),
    .rst_n            (rst_n),
    .enable           (cfg_enable),
    .nack_dis         (cfg_nack_dis),
    .s_outer          (rx_outer),
    .s_outer_valid    (rx_desc_valid),
    .ack_valid        (ack_valid),
    .ack_cum_psn      (ack_cum_psn),
    .ack_sack         (ack_sack),
    .nack_valid       (nk_valid),
    .nack_code        (nk_code),
    .nack_psn         (nk_psn),
    .nack_own_outer   (nk_own),
    .nack_outer       (rx_outer),
    .nack_sent        (tx_nack_sent),
    .nack_drop        (tx_nack_drop),
    .m_axis_tx_tdata  (m_axis_tx_tdata),
    .m_axis_tx_tkeep  (m_axis_tx_tkeep),
    .m_axis_tx_tvalid (m_axis_tx_tvalid),
    .m_axis_tx_tready (m_axis_tx_tready),
    .m_axis_tx_tlast  (m_axis_tx_tlast)
  );

endmodule
