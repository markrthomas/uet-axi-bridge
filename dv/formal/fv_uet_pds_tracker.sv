// =============================================================================
// fv_uet_pds_tracker.sv — formal harness for the RUD PSN scoreboard.
//
// Commits, soft resets and base_psn_init are completely free. A symbolic,
// fixed PSN `f_psn` (anyconst) is tracked by a tiny independent model:
// "f_psn has committed and is still inside the window". Because f_psn is
// arbitrary, proving the checks for it proves them for every PSN:
//
//   * SACK exactness   — while f_psn is in the window, its SACK bit is set iff
//                        it has committed (no phantom / lost bits);
//   * no skipped PSN   — the cumulative ACK never moves past a PSN that has not
//                        committed (the RUD "don't ACK what you don't have");
//   * progress         — committing the PSN at base_psn always advances it;
//   * out-of-window    — duplicates / too-far-ahead commits change nothing;
//   * NACK (oow_valid) — exactly for a commit ahead of the window (distance
//                        in [WIN, 2^15)), one cycle later, with its PSN; never
//                        for a duplicate behind it or after a soft reset;
//   * ack_valid        — exactly one ACK update per accepted commit;
//   * soft reset       — reloads base_psn_init with an empty window;
//   * (in-RTL)         — ack_cum_psn == base_psn, ack_sack == live window,
//                        bit 0 of the window is always clear.
//
// Run by dv/formal/Makefile (BMC + k-induction + cover) on a WIN = FV_WIN
// instance of the same RTL. Research/DV model.
// =============================================================================
`default_nettype none
`include "uet_pkg.sv"

module fv_uet_pds_tracker #(
    // Window proved here. uet_pds_tracker is parametric in WIN; the bridge
    // instantiates WIN = uet_pkg::PSN_WIN (256), whose 256-bit barrel shift
    // and run-length chain are out of reach for z3 (32: ~20 s, 64: ~2 min).
    // Override with `make FV_WIN=<n>` (power of two).
    parameter integer FV_WIN = 32
) (
    input wire        clk,
    input wire        rst_n,
    input wire        soft_reset,
    input wire [15:0] base_psn_init,
    input wire        commit_valid,
    input wire [15:0] commit_psn
);
  localparam integer W  = FV_WIN;
  localparam integer IW = $clog2(FV_WIN);

  wire          ack_valid;
  wire [15:0]   ack_cum_psn, base_psn;
  wire [W-1:0]  ack_sack;
  wire          oow_valid;
  wire [15:0]   oow_psn;

  uet_pds_tracker #(.WIN(W)) dut (
      .clk(clk), .rst_n(rst_n), .soft_reset(soft_reset),
      .base_psn_init(base_psn_init), .commit_valid(commit_valid),
      .commit_psn(commit_psn), .ack_valid(ack_valid),
      .ack_cum_psn(ack_cum_psn), .ack_sack(ack_sack), .base_psn(base_psn),
      .oow_valid(oow_valid), .oow_psn(oow_psn));

  // ---- start in reset -------------------------------------------------------
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) if (!f_past_valid) assume (!rst_n);

  // ---- symbolic-PSN reference model -----------------------------------------
  (* anyconst *) reg [15:0] f_psn;

  wire        f_live  = rst_n && !soft_reset;              // normal operation
  wire [15:0] f_e     = f_psn - base_psn;                  // distance from base
  wire        f_in    = (f_e < 16'(W));                    // f_psn in window
  wire        f_c_in  = ((commit_psn - base_psn) < 16'(W));
  wire        f_hit   = f_live && commit_valid && commit_psn == f_psn && f_c_in;

  reg  f_got_raw;                                          // committed, not yet passed
  wire f_got = f_got_raw && f_in;                          // leaves when base passes it
  always @(posedge clk)
    if (!f_live) f_got_raw <= 1'b0;
    else         f_got_raw <= f_got | f_hit;

  // previous-cycle snapshot (explicit, see note in fv_uet_csr.sv)
  reg        p_ok, p_commit, p_soft, p_hit, p_got, p_in, p_c_in, p_at_base, p_ahead;
  reg [15:0] p_base, p_e, p_init, p_cpsn;
  wire [15:0] f_cd = commit_psn - base_psn;                // commit distance from base
  reg [W-1:0] p_sack;
  always @(posedge clk) begin
    p_ok      <= f_past_valid && rst_n;
    p_commit  <= commit_valid;
    p_soft    <= soft_reset;
    p_hit     <= f_hit;
    p_got     <= f_got;
    p_in      <= f_in;
    p_c_in    <= f_c_in;
    p_at_base <= commit_valid && commit_psn == base_psn;
    p_ahead   <= commit_valid && f_cd >= 16'(W) && !f_cd[15];
    p_cpsn    <= commit_psn;
    p_base    <= base_psn;
    p_e       <= f_e;
    p_init    <= base_psn_init;
    p_sack    <= ack_sack;
  end

  wire [15:0] f_adv = base_psn - p_base;                   // advance this cycle

  // ---- assertions -----------------------------------------------------------
  always @(*) if (f_past_valid) begin
    // SACK exactness for the symbolic PSN
    if (f_in) assert (ack_sack[f_e[IW-1:0]] == f_got);

    if (p_ok && rst_n) begin
      if (p_soft) begin
        assert (base_psn == p_init && ack_sack == '0 && !ack_valid && !oow_valid);
      end else begin
        assert (ack_valid == p_commit);                    // one ACK per commit
        assert (f_adv <= 16'(W));                          // bounded jump
        if (!p_commit) assert (f_adv == 16'd0);
        // never acknowledge past a PSN that has not committed
        if (p_in && !p_got && !p_hit) assert (f_adv <= p_e);
        // committing the oldest missing PSN always moves the ACK point
        if (p_at_base) assert (f_adv != 16'd0);
        // out-of-window commit (duplicate / too far ahead) is a no-op
        if (p_commit && !p_c_in) assert (f_adv == 16'd0 && ack_sack == p_sack);
        // NACK exactly for a commit ahead of the window, with its PSN
        assert (oow_valid == p_ahead);
        if (oow_valid) assert (oow_psn == p_cpsn);
      end
    end
  end

  // ---- reachability ---------------------------------------------------------
  always @(*) if (f_past_valid && p_ok && rst_n && !p_soft) begin
    cover (f_adv >= 16'd3);                                // OOO gap filled: jump 3+
    cover (ack_valid && ack_sack[2:1] == 2'b11);           // 2 PSNs held beyond a gap
    cover (f_got && f_e == 16'd5);                         // tracked PSN SACKed
    cover (p_commit && !p_c_in);                           // out-of-window commit
    cover (oow_valid && oow_psn[15] && !base_psn[15]);     // ahead-of-window NACK
    cover (p_commit && !p_c_in && !oow_valid);             // duplicate: no NACK
    cover (base_psn < p_base);                             // 16-bit PSN wrap
  end
endmodule
`default_nettype wire
