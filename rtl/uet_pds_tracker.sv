// =============================================================================
// uet_pds_tracker.sv — PSN sliding-window scoreboard for RUD.
//
// A PSN_WIN (256) bit window anchored at base_psn. Bit j means "packet with
// PSN = base_psn + j has committed to host memory". On each committed write
// (commit_valid, commit_psn) the matching bit is set and base_psn is advanced
// across the contiguous run of leading 1s, so base_psn always equals the next
// still-missing PSN (the cumulative-ACK point). Each update pulses ack_valid
// with the new cumulative PSN and the (shifted) selective-ACK bitmap for the
// TX framer.
//
// base_psn (and an empty window) is (re)loaded from base_psn_init on soft_reset.
// A commit whose PSN is outside the window (duplicate / too far ahead) is
// ignored. Research/DV model.
// =============================================================================
`include "uet_pkg.sv"

module uet_pds_tracker
  import uet_pkg::*;
(
    input  logic              clk,
    input  logic              rst_n,

    input  logic              soft_reset,
    input  logic [15:0]       base_psn_init,

    input  logic              commit_valid,
    input  logic [15:0]       commit_psn,

    output logic              ack_valid,
    output logic [15:0]       ack_cum_psn,     // next expected PSN (= base_psn)
    output logic [PSN_WIN-1:0] ack_sack,       // bit j = base_psn+j received
    output logic [15:0]       base_psn
);

  logic [PSN_WIN-1:0] bitmap;

  // index of commit within the window
  logic [15:0]        idx16;
  logic               in_window;
  logic [PSN_WIN-1:0] onehot, bitmap_set;
  logic [8:0]         adv;

  assign idx16     = commit_psn - base_psn;
  assign in_window = commit_valid & (idx16 < PSN_WIN[15:0]);
  assign onehot    = in_window ? (PSN_WIN'(1) << idx16[7:0]) : '0;
  assign bitmap_set = bitmap | onehot;

  // count the contiguous run of 1s starting at bit 0
  always_comb begin
    adv = 9'd0;
    for (int i = 0; i < PSN_WIN; i++)
      if (bitmap_set[i] && (adv == i[8:0]))
        adv = adv + 9'd1;
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      base_psn    <= 16'd0;
      bitmap      <= '0;
      ack_valid   <= 1'b0;
      ack_cum_psn <= 16'd0;
      ack_sack    <= '0;
    end else if (soft_reset) begin
      base_psn    <= base_psn_init;
      bitmap      <= '0;
      ack_valid   <= 1'b0;
      ack_cum_psn <= base_psn_init;
      ack_sack    <= '0;
    end else begin
      ack_valid <= 1'b0;
      if (commit_valid) begin
        base_psn    <= base_psn + {7'd0, adv};
        bitmap      <= bitmap_set >> adv;
        ack_valid   <= 1'b1;
        ack_cum_psn <= base_psn + {7'd0, adv};
        ack_sack    <= bitmap_set >> adv;
      end
    end
  end

endmodule
