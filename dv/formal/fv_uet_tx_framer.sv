// =============================================================================
// fv_uet_tx_framer.sv — environment for the uet_tx_framer proof.
//
// Every input is free: outer headers, ACK updates, NACK requests (any code,
// PSN, outer, any cycle), NACK_DIS, enable and TX TREADY. Only reset is
// constrained (start in reset). The assertions live in
// uet_tx_framer_props.svh (included by the RTL under `ifdef FORMAL).
//
// Research/DV model.
// =============================================================================
`default_nettype none
`include "uet_pkg.sv"

module fv_uet_tx_framer (
    input wire          clk,
    input wire          rst_n,
    input wire          enable,
    input wire          nack_dis,
    input wire [335:0]  s_outer,
    input wire          s_outer_valid,
    input wire          ack_valid,
    input wire [15:0]   ack_cum_psn,
    input wire [255:0]  ack_sack,
    input wire          nack_valid,
    input wire [7:0]    nack_code,
    input wire [15:0]   nack_psn,
    input wire          nack_own_outer,
    input wire [335:0]  nack_outer,
    input wire          m_axis_tx_tready
);
  wire         nack_sent, nack_drop, m_axis_tx_tvalid, m_axis_tx_tlast;
  wire [511:0] m_axis_tx_tdata;
  wire [63:0]  m_axis_tx_tkeep;

  uet_tx_framer dut (
      .clk(clk), .rst_n(rst_n), .enable(enable), .nack_dis(nack_dis),
      .s_outer(s_outer), .s_outer_valid(s_outer_valid),
      .ack_valid(ack_valid), .ack_cum_psn(ack_cum_psn), .ack_sack(ack_sack),
      .nack_valid(nack_valid), .nack_code(nack_code), .nack_psn(nack_psn),
      .nack_own_outer(nack_own_outer), .nack_outer(nack_outer),
      .nack_sent(nack_sent), .nack_drop(nack_drop),
      .m_axis_tx_tdata(m_axis_tx_tdata), .m_axis_tx_tkeep(m_axis_tx_tkeep),
      .m_axis_tx_tvalid(m_axis_tx_tvalid), .m_axis_tx_tready(m_axis_tx_tready),
      .m_axis_tx_tlast(m_axis_tx_tlast));

  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) if (!f_past_valid) assume (!rst_n);
endmodule
`default_nettype wire
