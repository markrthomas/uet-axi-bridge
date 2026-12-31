// =============================================================================
// uet_pds_tracker.sv — PSN sliding-window scoreboard for RUD.
//
// A WIN-bit (PSN_WIN = 256 in the bridge) window anchored at base_psn. Bit j means "packet with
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
#(
    // Window width. The bridge uses PSN_WIN (256); the logic is fully
    // parametric so dv/formal can prove it on a smaller instance. Power of 2.
    parameter int unsigned WIN = PSN_WIN
) (
    input  logic              clk,
    input  logic              rst_n,

    input  logic              soft_reset,
    input  logic [15:0]       base_psn_init,

    input  logic              commit_valid,
    input  logic [15:0]       commit_psn,

    output logic              ack_valid,
    output logic [15:0]       ack_cum_psn,     // next expected PSN (= base_psn)
    output logic [WIN-1:0]    ack_sack,       // bit j = base_psn+j received
    output logic [15:0]       base_psn,
    // a commit ahead of the window (PSN - base_psn in [WIN, 2^15)): written,
    // not recorded, so it gets a NACK; one behind (a duplicate, PSN - base_psn
    // >= 2^15) is only re-ACKed. Registered, with that commit's ACK.
    output logic              oow_valid,
    output logic [15:0]       oow_psn
);

  localparam int unsigned IW = $clog2(WIN);   // window index width
  localparam int unsigned AW = IW + 1;        // advance: 0..WIN

  logic [WIN-1:0] bitmap;

  // index of commit within the window
  logic [15:0]        idx16;
  logic               in_window;
  logic [WIN-1:0]     onehot, bitmap_set;
  logic [AW-1:0]      adv;

  assign idx16     = commit_psn - base_psn;
  // (spelled without a parameter-sized cast so Yosys' frontend reads it too)
  assign in_window = commit_valid & (idx16 < 16'(WIN));
  logic ahead;
  assign ahead     = commit_valid & ~in_window & ~idx16[15];
  assign onehot    = in_window ? ({{(WIN-1){1'b0}}, 1'b1} << idx16[IW-1:0]) : '0;
  assign bitmap_set = bitmap | onehot;

  // count the contiguous run of 1s starting at bit 0
  always_comb begin
    adv = '0;
    for (int i = 0; i < WIN; i++)
      if (bitmap_set[i] && (adv == i[AW-1:0]))
        adv = adv + 1'b1;
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      base_psn    <= 16'd0;
      bitmap      <= '0;
      ack_valid   <= 1'b0;
      ack_cum_psn <= 16'd0;
      ack_sack    <= '0;
      oow_valid   <= 1'b0;
      oow_psn     <= 16'd0;
    end else if (soft_reset) begin
      base_psn    <= base_psn_init;
      bitmap      <= '0;
      ack_valid   <= 1'b0;
      ack_cum_psn <= base_psn_init;
      ack_sack    <= '0;
      oow_valid   <= 1'b0;
    end else begin
      ack_valid <= 1'b0;
      oow_valid <= ahead;
      if (ahead) oow_psn <= commit_psn;
      if (commit_valid) begin
        base_psn    <= base_psn + 16'(adv);
        bitmap      <= bitmap_set >> adv;
        ack_valid   <= 1'b1;
        ack_cum_psn <= base_psn + 16'(adv);
        ack_sack    <= bitmap_set >> adv;
      end
    end
  end

`ifdef FORMAL
  // Internal-state invariants for dv/formal/fv_uet_pds_tracker.sv: the ACK
  // outputs are always a registered image of the live window.
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) if (f_past_valid) begin
    assert (ack_cum_psn == base_psn);
    assert (ack_sack == bitmap);
    assert (!bitmap[0]);          // base_psn is always a still-missing PSN
  end
`endif

endmodule
