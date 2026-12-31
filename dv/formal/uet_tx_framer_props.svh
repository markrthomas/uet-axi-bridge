// =============================================================================
// uet_tx_framer_props.svh — formal properties for uet_tx_framer.
//
// `include`d inside the module under `ifdef FORMAL`. Environment (all inputs
// free): dv/formal/fv_uet_tx_framer.sv. Package names are written qualified.
//
// Checked (k-induction => unbounded):
//   AXI4-Stream — one full-TKEEP TLAST beat per frame; TVALID and TDATA held
//     until TREADY.
//   NACK slot — a NACK request (NACK_DIS low) is taken when no NACK is pending
//     (or the pending one leaves on TX this cycle), else dropped: nack_drop
//     exactly then. nack_sent exactly when a NACK frame is accepted. Every
//     taken NACK goes out exactly once: taken - sent is 0 or 1 at all times.
//     A NACK frame carries the taken request's code and PSN and answers the
//     outer header it named: its own, or the stored one as of the frame's
//     start (an ACK frame always the stored one).
//   ACKs — an ACK update is never lost: while one has not been sent, an ACK
//     frame follows; an ACK frame carries the newest update taken before it
//     started; a NACK frame carries the same cumulative PSN / SACK.
//   Arbitration — a pending NACK starts before a pending ACK.
// =============================================================================

  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;

  wire        f_hs      = m_axis_tx_tvalid && m_axis_tx_tready;
  wire        f_is_nack = m_axis_tx_tdata[8*42+4 +: 4] == uet_pkg::PDS_TYPE_NACK;
  wire        f_req     = nack_valid && !nack_dis;

  // ---- shadow of the NACK slot ----------------------------------------------
  reg         f_nk;                      // a NACK is pending (taken, not yet sent)
  reg [7:0]   f_code;
  reg [15:0]  f_psn;
  reg [335:0] f_hdr;                     // its own outer header (if it named it)
  reg         f_own;
  reg [335:0] f_stored;                  // the newest s_outer
  wire        f_nsent   = f_hs && f_is_nack;
  wire        f_take    = f_req && (!f_nk || f_nsent);
  always @(posedge clk) begin
    if (!rst_n) begin
      f_nk <= 1'b0; f_stored <= '0;
    end else begin
      if (s_outer_valid) f_stored <= s_outer;
      if (f_take) begin
        f_nk   <= 1'b1;
        f_code <= nack_code;
        f_psn  <= nack_psn;
        f_own  <= nack_own_outer;
        f_hdr  <= nack_outer;
      end else if (f_nsent) f_nk <= 1'b0;
    end
  end

  // ---- shadow of the ACK state -----------------------------------------------
  reg         f_ack;                     // an ACK update not yet carried by an ACK frame
  reg [15:0]  f_cum;                     // newest update
  reg [127:0] f_sack;
  always @(posedge clk) begin
    if (!rst_n) begin
      f_ack <= 1'b0; f_cum <= 16'd0; f_sack <= '0;
    end else begin
      if (ack_valid) begin f_cum <= ack_cum_psn; f_sack <= ack_sack[127:0]; end
      if (ack_valid) f_ack <= 1'b1;
      else if (state == S_IDLE && enable && !nk_v && dirty) f_ack <= 1'b0;   // an ACK starts
    end
  end

  // ---- frame fields -----------------------------------------------------------
  wire [7:0]  f_tcode = m_axis_tx_tdata[8*43 +: 8];
  wire [15:0] f_tpsn  = {m_axis_tx_tdata[8*46 +: 8], m_axis_tx_tdata[8*47 +: 8]};
  wire [15:0] f_tcum  = {m_axis_tx_tdata[8*44 +: 8], m_axis_tx_tdata[8*45 +: 8]};
  // answered header: dst MAC = its src MAC (bytes 6..11), dst IP = its src IP
  // (26..29), IP id / flags copied (18..21)
  function automatic f_answers(input [511:0] d, input [335:0] h);
    f_answers = d[0 +: 48] == h[8*6 +: 48] && d[8*30 +: 32] == h[8*26 +: 32] &&
                d[8*18 +: 32] == h[8*18 +: 32];
  endfunction

  // ---- assertions --------------------------------------------------------------
  always @(*) if (f_past_valid && rst_n) begin
    assert (m_axis_tx_tkeep == '1 && m_axis_tx_tlast == m_axis_tx_tvalid);
    assert (nack_sent == f_nsent);
    assert (nack_drop == (f_req && f_nk && !f_nsent));
    assert (nk_v == f_nk);
    if (m_axis_tx_tvalid && f_is_nack) begin
      assert (f_nk);
      assert (f_tcode == f_code && f_tpsn == f_psn);
    end
    if (m_axis_tx_tvalid && !f_is_nack)
      assert (m_axis_tx_tdata[8*42+4 +: 4] == uet_pkg::PDS_TYPE_ACK && f_tcode == 8'd0 && f_tpsn == 16'd0);
    // a pending ACK update is kept until an ACK frame takes it
    if (f_ack) assert (dirty);
    // internal: the slot copy the frame uses is the shadow's
    if (nk_v) assert (nk_code == f_code && nk_psn == f_psn && nk_own == f_own &&
                      (nk_own ? nk_outer : 336'd0) == (f_own ? f_hdr : 336'd0));
    assert (outer_q == f_stored && cum_q == f_cum && sack_q == f_sack);
    if (state == S_SEND) assert (send_nack == (m_axis_tx_tvalid && f_is_nack));
    if (state == S_SEND) assert (hdr == f_shdr);
  end

  // ---- previous-cycle snapshot (explicit, as in fv_uet_csr.sv) ----------------
  reg         p_ok, p_tvalid, p_stall, p_nk_v, p_own;
  reg [511:0] p_tdata;
  reg [335:0] p_hdr, p_stored;
  reg [15:0]  p_cum;
  reg [127:0] p_sack;
  always @(posedge clk) begin
    p_ok     <= f_past_valid && rst_n;
    p_tvalid <= m_axis_tx_tvalid;
    p_stall  <= m_axis_tx_tvalid && !m_axis_tx_tready;
    p_tdata  <= m_axis_tx_tdata;
    p_nk_v   <= nk_v;
    p_own    <= f_own;
    p_hdr    <= f_hdr;
    p_stored <= f_stored;
    p_cum    <= f_cum;
    p_sack   <= f_sack;
  end
  wire f_start = m_axis_tx_tvalid && !p_tvalid;     // a frame's first cycle

  // the header a frame answers, fixed when it starts: a NACK that named its own
  // outer header answers that one, every other frame the stored one
  reg [335:0] f_shdr;
  wire        f_go = rst_n && state == S_IDLE && enable && (nk_v || dirty);   // a frame starts next
  always @(posedge clk) if (f_go) f_shdr <= (nk_v && f_own) ? f_hdr : f_stored;

  always @(*) if (f_past_valid && rst_n && p_ok) begin
    // AXI4-Stream: held, unchanged, until accepted
    if (p_stall) assert (m_axis_tx_tvalid && m_axis_tx_tdata == p_tdata);
    // an ACK frame starts from the newest update taken before it
    if (f_start && !f_is_nack) assert (f_tcum == p_cum && m_axis_tx_tdata[8*48 +: 128] == p_sack);
    if (f_start && f_is_nack)  assert (f_tcum == p_cum);
    // the header it answers, as of its start, for the whole frame
    if (m_axis_tx_tvalid) assert (f_answers(m_axis_tx_tdata, f_shdr));
    // a pending NACK goes before a pending ACK
    if (f_start && p_nk_v) assert (f_is_nack);
  end

  // ---- reachability ------------------------------------------------------------
  always @(*) if (f_past_valid && rst_n) begin
    cover (f_nsent && f_take);                         // slot freed and refilled in one clock
    cover (nack_drop);                                 // slot taken: dropped
    cover (f_hs && !f_is_nack && f_nk);                // an ACK while a NACK waits (it started first)
    cover (f_nsent && f_hdr[0 +: 8] != f_stored[0 +: 8]);  // NACK to its own sender
  end
