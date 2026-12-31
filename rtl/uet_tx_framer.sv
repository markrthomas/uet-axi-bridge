// =============================================================================
// uet_tx_framer.sv — TX ACK / NACK frame generator.
//
// Stores the most recent accepted packet's outer header (single PDC: every
// incoming packet shares the peer's addressing). On each PSN-scoreboard update
// (ack_valid) it emits one 64-byte UET ACK frame on the TX AXI4-Stream:
//   * Ethernet/IPv4/UDP headers with src<->dst MAC, IP and UDP port swapped;
//   * a PDS ACK header carrying the cumulative-ACK PSN and the low SACK_BYTES
//     of the selective-ACK bitmap.
// ACK requests coalesce (cumulative): a request arriving mid-send is captured
// and sent next.
//
// NACKs (nack_valid: reason code, PSN, and which outer header to answer) are
// events, not state, so they don't coalesce: one slot holds a pending NACK
// until its frame is accepted on TX; a NACK arriving while the slot is taken
// is dropped (nack_drop pulse) — the sender's retransmit timeout still covers
// it. A pending NACK goes out before a pending ACK. A NACK frame is an ACK
// frame (current cumulative PSN + SACK) with PDS type NACK, the reason in the
// flags byte (43) and the NACKed PSN in bytes 46..47. A rejected packet's NACK
// answers that packet's own outer header (nack_own_outer); the others answer
// the stored one. A frame's header is captured when it starts (TDATA holds
// while TREADY is low). nack_dis (CTRL.NACK_DIS) keeps new NACKs out of the slot.
// Research/DV model, NOT a compliant UET ACK / NACK.
// =============================================================================
`include "uet_pkg.sv"

module uet_tx_framer
  import uet_pkg::*;
(
    input  logic              clk,
    input  logic              rst_n,
    input  logic              enable,
    input  logic              nack_dis,

    // outer header of the last accepted packet (1-cycle strobe)
    input  logic [8*OUTER_LEN-1:0] s_outer,
    input  logic              s_outer_valid,

    // scoreboard update
    input  logic              ack_valid,
    input  logic [15:0]       ack_cum_psn,
    input  logic [PSN_WIN-1:0] ack_sack,

    // NACK request (1-cycle strobe)
    input  logic              nack_valid,
    input  logic [7:0]        nack_code,
    input  logic [15:0]       nack_psn,
    input  logic              nack_own_outer,  // answer nack_outer, not the stored one
    input  logic [8*OUTER_LEN-1:0] nack_outer,
    output logic              nack_sent,       // pulse: a NACK frame was accepted
    output logic              nack_drop,       // pulse: a NACK was dropped (slot taken)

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

  // NACK slot
  logic                   nk_v;          // a NACK is pending (or being sent)
  logic [7:0]             nk_code;
  logic [15:0]            nk_psn;
  logic                   nk_own;
  logic [8*OUTER_LEN-1:0] nk_outer;

  typedef enum logic [0:0] { S_IDLE, S_SEND } state_e;
  state_e state;
  logic   send_nack;                     // the frame in S_SEND is the NACK

  // outer header the frame answers: captured when the frame starts, so TDATA
  // stays put while TREADY is low (outer_q moves with every accepted packet)
  logic [8*OUTER_LEN-1:0] hdr, hdr_next;
  assign hdr_next = (nk_v && nk_own) ? nk_outer : outer_q;

  // byte helper into that outer header (Verilog-2005 function form: read by
  // Yosys for formal)
  function automatic [7:0] ob(input integer k);
    ob = hdr[8*k +: 8];
  endfunction

  // ---- build the 64-byte ACK / NACK frame (combinational) -------------------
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
    // PDS ACK / NACK header
    frame[8*42 +: 8] = {send_nack ? PDS_TYPE_NACK : PDS_TYPE_ACK, PDS_NEXTHDR_NONE};
    frame[8*43 +: 8] = send_nack ? nk_code : 8'h00;        // flags: NACK reason
    frame[8*OFF_ACK_CUM       +: 8] = send_cum[15:8];     // cumulative ACK PSN
    frame[8*(OFF_ACK_CUM + 1) +: 8] = send_cum[7:0];
    frame[8*OFF_NACK_PSN       +: 8] = send_nack ? nk_psn[15:8] : 8'h00;
    frame[8*(OFF_NACK_PSN + 1) +: 8] = send_nack ? nk_psn[7:0]  : 8'h00;
    for (int b = 0; b < SACK_BYTES; b++)   // SACK bitmap (window-pos 0 = byte48 bit0)
      frame[8*(OFF_ACK_SACK + b) +: 8] = send_sack[8*b +: 8];
  end

  assign m_axis_tx_tdata  = frame;
  assign m_axis_tx_tkeep  = '1;
  assign m_axis_tx_tvalid = (state == S_SEND);
  assign m_axis_tx_tlast  = (state == S_SEND);

  // the NACK frame is accepted this cycle: its slot frees now
  logic nk_done, nk_take;
  assign nk_done   = (state == S_SEND) & send_nack & m_axis_tx_tready;
  assign nk_take   = nack_valid & ~nack_dis & (~nk_v | nk_done);
  assign nack_sent = nk_done;
  assign nack_drop = nack_valid & ~nack_dis & nk_v & ~nk_done;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      outer_q   <= '0;
      dirty     <= 1'b0;
      cum_q     <= 16'd0;
      sack_q    <= '0;
      send_cum  <= 16'd0;
      send_sack <= '0;
      send_nack <= 1'b0;
      hdr       <= '0;
      nk_v      <= 1'b0;
      nk_code   <= 8'd0;
      nk_psn    <= 16'd0;
      nk_own    <= 1'b0;
      nk_outer  <= '0;
      state     <= S_IDLE;
    end else begin
      if (s_outer_valid)
        outer_q <= s_outer;

      if (ack_valid) begin
        cum_q  <= ack_cum_psn;
        sack_q <= ack_sack[SACK_W-1:0];
      end

      // NACK slot: taken by a new NACK, freed when its frame is accepted
      if (nk_take) begin
        nk_v     <= 1'b1;
        nk_code  <= nack_code;
        nk_psn   <= nack_psn;
        nk_own   <= nack_own_outer;
        nk_outer <= nack_outer;
      end else if (nk_done) begin
        nk_v     <= 1'b0;
      end

      // dirty: set on a new ACK; cleared when an ACK is captured into the
      // send registers (a NACK frame carries the same state but leaves it set:
      // the ACK still follows, which keeps the ACK stream unchanged by NACKs)
      if (ack_valid)
        dirty <= 1'b1;
      else if (state == S_IDLE && !nk_v && dirty && enable)
        dirty <= 1'b0;

      unique case (state)
        S_IDLE: begin
          if (enable && (nk_v || dirty)) begin
            send_cum  <= cum_q;
            send_sack <= sack_q;
            send_nack <= nk_v;          // a pending NACK first
            hdr       <= hdr_next;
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
  assign _unused = &{1'b0, ack_sack[PSN_WIN-1:SACK_W], hdr[8*14-1:8*12]};

`ifdef FORMAL
  // NACK slot, arbitration and AXI4-Stream properties; see the file.
  `include "uet_tx_framer_props.svh"
`endif

endmodule
