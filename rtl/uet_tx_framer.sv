// =============================================================================
// uet_tx_framer.sv — TX ACK frame generator.
//
// Stores the most recent accepted packet's outer header (single PDC: every
// incoming packet shares the peer's addressing). On each PSN-scoreboard update
// (ack_valid) it emits one 64-byte UET ACK frame on the TX AXI4-Stream:
//   * Ethernet/IPv4/UDP headers with src<->dst MAC, IP and UDP port swapped;
//   * a PDS ACK header carrying the cumulative-ACK PSN and the low SACK_BYTES
//     of the selective-ACK bitmap.
// ACK requests coalesce (cumulative): a request arriving mid-send is captured
// and sent next. Research/DV model, NOT a compliant UET ACK.
// =============================================================================
`include "uet_pkg.sv"

module uet_tx_framer
  import uet_pkg::*;
(
    input  logic              clk,
    input  logic              rst_n,
    input  logic              enable,

    // outer header of the last accepted packet (1-cycle strobe)
    input  logic [8*OUTER_LEN-1:0] s_outer,
    input  logic              s_outer_valid,

    // scoreboard update
    input  logic              ack_valid,
    input  logic [15:0]       ack_cum_psn,
    input  logic [PSN_WIN-1:0] ack_sack,

    // TX AXI4-Stream master
    output logic [DATA_W-1:0] m_axis_tx_tdata,
    output logic [KEEP_W-1:0] m_axis_tx_tkeep,
    output logic              m_axis_tx_tvalid,
    input  logic              m_axis_tx_tready,
    output logic              m_axis_tx_tlast
);

  localparam int unsigned SACK_W = 8*SACK_BYTES;   // 128

  logic [8*OUTER_LEN-1:0] outer_q;
  logic                   dirty;
  logic [15:0]            cum_q, send_cum;
  logic [SACK_W-1:0]      sack_q, send_sack;

  typedef enum logic [0:0] { S_IDLE, S_SEND } state_e;
  state_e state;

  // byte helper into the stored outer header
  function automatic logic [7:0] ob(input int k);
    return outer_q[8*k +: 8];
  endfunction

  // ---- build the 64-byte ACK frame (combinational, from send_* regs) --------
  logic [DATA_W-1:0] frame;
  // IP total length = 20 (IP) + 8 (UDP) + 22 (PDS ACK: 42..63); UDP len = 8+22
  localparam logic [15:0] ACK_IP_LEN  = 16'd50;
  localparam logic [15:0] ACK_UDP_LEN = 16'd30;

  always_comb begin
    frame = '0;
    // Ethernet: dst = incoming src, src = incoming dst
    for (int k = 0; k < 6; k++) begin
      frame[8*k       +: 8] = ob(6 + k);
      frame[8*(6 + k) +: 8] = ob(k);
    end
    frame[8*12 +: 8] = ETHERTYPE_IPV4[15:8];
    frame[8*13 +: 8] = ETHERTYPE_IPV4[7:0];
    // IPv4: copy incoming 14..41, then fix fixed fields and swap addresses
    for (int k = 14; k < 42; k++) frame[8*k +: 8] = ob(k);
    frame[8*14 +: 8] = 8'h45;              // ver/ihl
    frame[8*16 +: 8] = ACK_IP_LEN[15:8];   // total length
    frame[8*17 +: 8] = ACK_IP_LEN[7:0];
    frame[8*22 +: 8] = 8'd64;              // ttl
    frame[8*23 +: 8] = IP_PROTO_UDP;
    frame[8*24 +: 8] = 8'h00;              // header csum (not computed)
    frame[8*25 +: 8] = 8'h00;
    for (int k = 0; k < 4; k++) begin      // src_ip <-> dst_ip
      frame[8*(26 + k) +: 8] = ob(30 + k);
      frame[8*(30 + k) +: 8] = ob(26 + k);
    end
    // UDP: swap ports, fix length, zero csum
    frame[8*34 +: 8] = ob(36);
    frame[8*35 +: 8] = ob(37);
    frame[8*36 +: 8] = ob(34);
    frame[8*37 +: 8] = ob(35);
    frame[8*38 +: 8] = ACK_UDP_LEN[15:8];
    frame[8*39 +: 8] = ACK_UDP_LEN[7:0];
    frame[8*40 +: 8] = 8'h00;
    frame[8*41 +: 8] = 8'h00;
    // PDS ACK header
    frame[8*42 +: 8] = {PDS_TYPE_ACK, PDS_NEXTHDR_NONE};
    frame[8*43 +: 8] = 8'h00;              // flags
    frame[8*44 +: 8] = send_cum[15:8];     // cumulative ACK PSN
    frame[8*45 +: 8] = send_cum[7:0];
    frame[8*46 +: 8] = 8'h00;
    frame[8*47 +: 8] = 8'h00;
    for (int b = 0; b < SACK_BYTES; b++)   // SACK bitmap (window-pos 0 = byte48 bit0)
      frame[8*(48 + b) +: 8] = send_sack[8*b +: 8];
  end

  assign m_axis_tx_tdata  = frame;
  assign m_axis_tx_tkeep  = '1;
  assign m_axis_tx_tvalid = (state == S_SEND);
  assign m_axis_tx_tlast  = (state == S_SEND);

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      outer_q   <= '0;
      dirty     <= 1'b0;
      cum_q     <= 16'd0;
      sack_q    <= '0;
      send_cum  <= 16'd0;
      send_sack <= '0;
      state     <= S_IDLE;
    end else begin
      if (s_outer_valid)
        outer_q <= s_outer;

      if (ack_valid) begin
        cum_q  <= ack_cum_psn;
        sack_q <= ack_sack[SACK_W-1:0];
      end

      // dirty: set on a new ACK; cleared when captured into the send registers
      if (ack_valid)
        dirty <= 1'b1;
      else if (state == S_IDLE && dirty && enable)
        dirty <= 1'b0;

      unique case (state)
        S_IDLE: begin
          if (dirty && enable) begin
            send_cum  <= cum_q;
            send_sack <= sack_q;
            state     <= S_SEND;
          end
        end
        S_SEND: begin
          if (m_axis_tx_tready)
            state <= S_IDLE;
        end
        default: state <= S_IDLE;
      endcase
    end
  end

  // ---- silence unused bits --------------------------------------------------
  logic _unused;
  assign _unused = &{1'b0, ack_sack[PSN_WIN-1:SACK_W], outer_q[8*14-1:8*12]};

endmodule
