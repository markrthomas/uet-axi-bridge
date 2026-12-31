// =============================================================================
// uet_axi_dma_wr_props.svh — formal properties for uet_axi_dma_wr.
//
// `include`d inside the module under `ifdef FORMAL` (Verilator / Icarus never
// define it), so the checks can relate interface bookkeeping to internal state
// — Yosys 0.33 has no hierarchical references. The environment (AXI4 slave,
// payload AXI4-Stream source, descriptor rules) is constrained by
// dv/formal/fv_uet_axi_dma_wr.sv, which sets MAX_OUT (FV_OUT, 2).
//
// Checked (k-induction => unbounded):
//   AXI4 write master — AW / W held stable until accepted; AWSIZE = 64 B,
//     AWBURST = INCR, AWLEN <= 63; no burst crosses a 4 KB boundary. One burst
//     open at a time: it starts with AWVALID (its first W beat may come in
//     the same cycle, and W may run ahead of AWREADY — AXI4 lets write data
//     lead its address); exactly AWLEN+1 W beats, WLAST on the last; one AW
//     per burst; the next burst starts only once both its AW and its WLAST are
//     in; at most MAX_OUT bursts in flight (AW accepted, B not yet); bursts of
//     a packet address-contiguous from the descriptor address; every beat
//     strobes >= 1 byte (bar the zero-filled beats of an abort); BREADY only
//     while a B is owed (a done burst's).
//   Packet (issue side) — desc_ready exactly while no descriptor is in the
//     issue side; exactly ceil((addr%64 + len)/64) W beats and ceil(len/64)
//     payload beats before its final burst's completion entry; never pulls
//     payload beyond ceil(len/64).
//   Frame end (end token) — the engine keeps the parser's end of this packet's
//     frame; the issue side lets the packet go only once it has it.
//   Completion — the RTL's completion queue equals a shadow queue built from
//     spec-level facts: one entry per burst, when the burst is done (AW and
//     WLAST) for a non-final burst (beats left, no abort), and for the final
//     burst once it is done (all beats written, or aborted) and the frame has
//     ended, carrying the packet's PSN and whether it aborted; B pops it in
//     order; a commit is exactly a popped final, non-aborted entry (one clock
//     later) carrying its PSN, or a zero-length packet once nothing is in
//     flight and its frame has ended. So every non-aborted packet commits
//     exactly once, after its last B, in descriptor order, and no aborted
//     packet commits.
//   Abort (frame_abort, a truncated frame) — no commit for it; no new burst
//     after it; the engine never waits on payload after it (zero-strobe W
//     beats stand in), pulls no payload after it, and the W/AW stability rules
//     still hold.
//   Data (`FV_DMA_DATA`, own job, payload values free) — for an arbitrary
//     byte position j of the beat-aligned span, WSTRB lane j is set iff
//     addr <= alignbase+j < addr+len; for an arbitrary lane k, a strobed W
//     byte is exactly payload byte 64g + k - addr%64 (current or previous
//     payload beat), so every payload byte i lands at addr + i.
// Package names are written qualified: this file is spliced in after
// yosys_compat.py has rewritten the module.
// =============================================================================

`ifndef FV_DMA_MAXLEN
  // longest descriptor the environment offers (fv_uet_axi_dma_wr.sv assumes
  // it); 9000 covers a jumbo frame. Burst / 4 KB logic doesn't depend on it.
  `define FV_DMA_MAXLEN 9000
`endif

  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;

  // ---- interface bookkeeping -------------------------------------------------
  wire f_aw_hs   = m_axi_awvalid && m_axi_awready;
  wire f_w_hs    = m_axi_wvalid  && m_axi_wready;
  wire f_b_hs    = m_axi_bvalid  && m_axi_bready;
  wire f_pl_hs   = s_pl_tvalid   && s_pl_tready;
  wire f_desc_hs = s_desc_valid  && desc_ready;
  wire f_wlast   = f_w_hs && m_axi_wlast;

  reg        f_pkt;            // descriptor in the issue side
  reg        f_tv, f_ta;       // its frame has ended (earlier cycle), short
  wire       f_ab = f_tv && f_ta;
  reg [31:0] f_zf;             // zero-filled W beats this packet
  reg        f_open;           // a burst open (started, not yet done)
  reg        f_awa, f_wla;     // its AW / its WLAST accepted
  reg [7:0]  f_wcnt;           // its W beats accepted
  reg [7:0]  f_blen;           // its AWLEN
  reg        f_fdone;          // the packet's final burst is done
  reg [3:0]  f_out;            // bursts in flight: AW accepted, B not yet
  reg [3:0]  f_bowe;           // done bursts (AW + WLAST) whose B is not yet
  reg [31:0] f_wbeats;         // W beats this packet
  reg [31:0] f_plbeats;        // payload beats consumed this packet
  reg [63:0] f_next;           // expected 64B-aligned start of the next burst
  reg [63:0] f_d_addr;
  reg [31:0] f_d_len;
  reg [15:0] f_d_psn;

  wire [31:0] f_tot = ({26'd0, f_d_addr[5:0]} + f_d_len + 32'd63) >> 6;
  wire [31:0] f_plt = (f_d_len + 32'd63) >> 6;

  // a burst starts this cycle (its AW and / or first W beat shows up)
  wire       f_new    = !f_open && (m_axi_awvalid || m_axi_wvalid);
  wire [7:0] f_cur_len = f_open ? f_blen : m_axi_awlen;
  wire [7:0] f_cur_cnt = f_open ? f_wcnt : 8'd0;
  // the open (or starting) burst is done this cycle: AW and WLAST both in
  wire       f_bc  = (f_open || f_new) && (f_awa || f_aw_hs) && (f_wla || f_wlast);
  wire [31:0] f_wb_next = f_wbeats + {31'd0, f_w_hs};
  wire       f_bfinal = f_bc && (f_wb_next >= f_tot || f_ab);

  // the packet leaves the issue side: final entry queued (final burst done,
  // frame ended), aborted with no burst open, or a zero-length packet's commit
  wire f_fin_now = f_pkt && f_fdone && f_tv;
  wire f_leave   = f_fin_now
                || (f_pkt && f_ab && !f_open && !f_fdone && f_d_len != 32'd0)
                || (state == S_DONE);

  always @(posedge clk) begin
    if (!rst_n) begin
      f_pkt <= 1'b0; f_tv <= 1'b0; f_ta <= 1'b0; f_zf <= 32'd0;
      f_open <= 1'b0; f_awa <= 1'b0; f_wla <= 1'b0; f_wcnt <= 8'd0; f_blen <= 8'd0;
      f_fdone <= 1'b0; f_out <= 4'd0; f_bowe <= 4'd0;
      f_wbeats <= 32'd0; f_plbeats <= 32'd0;
    end else begin
      if (f_desc_hs) begin
        f_pkt     <= 1'b1;
        f_d_addr  <= s_desc.addr;
        f_d_len   <= s_desc.length;
        f_d_psn   <= s_desc.psn;
        f_next    <= {s_desc.addr[63:6], 6'd0};
        f_wbeats  <= 32'd0;
        f_plbeats <= 32'd0;
        f_zf      <= 32'd0;
        f_fdone   <= 1'b0;
      end
      if (frame_end) begin
        f_tv <= 1'b1; f_ta <= frame_abort;
      end else if (f_leave) begin
        f_tv <= 1'b0; f_ta <= 1'b0;
      end
      if (f_leave) f_pkt <= 1'b0;
      if (f_w_hs && zfill) f_zf <= f_zf + 32'd1;
      if (f_bfinal) f_fdone <= 1'b1;
      f_out  <= f_out  + {3'd0, f_aw_hs} - {3'd0, f_b_hs};
      f_bowe <= f_bowe + {3'd0, f_bc}    - {3'd0, f_b_hs};
      if (f_new) begin
        f_blen <= m_axi_awlen;
        f_next <= f_next + {49'd0, ({1'b0, m_axi_awlen} + 9'd1), 6'd0};
      end
      if (f_bc) begin
        f_open <= 1'b0; f_awa <= 1'b0; f_wla <= 1'b0; f_wcnt <= 8'd0;
      end else if (f_open || f_new) begin
        f_open <= 1'b1;
        if (f_aw_hs) f_awa <= 1'b1;
        if (f_wlast) f_wla <= 1'b1;
        f_wcnt <= f_cur_cnt + {7'd0, f_w_hs};
      end
      if (f_w_hs) f_wbeats <= f_wbeats + 32'd1;
      if (f_pl_hs) f_plbeats <= f_plbeats + 32'd1;
    end
  end

  // ---- shadow completion queue (spec-level entries) --------------------------
  // A burst's entry: {final, aborted, psn}. Non-final: when it is done, while
  // the packet still has beats to write and has not aborted. Final: once the
  // final burst is done and the frame has ended. Same shape as the RTL queue
  // (head at [EW-1:0], zeros above the count), so the two must be equal word
  // for word.
  localparam int F_QW = MAX_OUT * EW;
  reg  [F_QW-1:0] f_cq;
  reg  [3:0]      f_cn;                  // entries
  reg             f_cdue;                // a final, non-aborted entry popped
  reg  [15:0]     f_cpsn;
  wire            f_nf_now   = f_bc && !f_bfinal;
  wire            f_push     = f_nf_now || f_fin_now;
  wire [EW-1:0]   f_entry    = {f_fin_now, f_fin_now && f_ta, f_d_psn};
  reg  [F_QW-1:0] f_cq_n;
  reg  [3:0]      f_cn_n;
  always @(*) begin
    f_cq_n = f_cq;
    f_cn_n = f_cn;
    if (f_b_hs) begin
      f_cq_n = f_cq >> EW;
      f_cn_n = f_cn - 4'd1;
    end
    if (f_push) begin
      for (int i = 0; i < MAX_OUT; i++)
        if (i[3:0] == f_cn_n) f_cq_n[i*EW +: EW] = f_entry;
      f_cn_n = f_cn_n + 4'd1;
    end
  end
  always @(posedge clk) begin
    if (!rst_n) begin
      f_cq <= '0; f_cn <= 4'd0; f_cdue <= 1'b0; f_cpsn <= 16'd0;
    end else begin
      f_cq   <= f_cq_n;
      f_cn   <= f_cn_n;
      f_cdue <= f_b_hs && f_cq[EW-1] && !f_cq[EW-2];
      f_cpsn <= f_cq[15:0];
    end
  end

`ifdef FV_DMA_DATA
  // ---- data job (payload values free) ----------------------------------------
  // Spec, per byte lane: W beat g lane k goes to alignbase + 64g + k (bursts
  // are address-contiguous from the descriptor address — proved by the
  // control job), so if strobed it must carry payload byte
  //   i = 64g + k - addr%64,
  // i.e. lane (k - addr%64) mod 64 of payload beat g (k >= addr%64) or of
  // payload beat g-1 (k < addr%64). f_prev shadows the last payload beat
  // consumed; the RTL's carry register must always equal it. k and j are
  // arbitrary, so this covers every lane and every byte of the span.
  (* anyconst *) reg [5:0]  f_k;    // W byte lane
  (* anyconst *) reg [31:0] f_j;    // byte position in the beat-aligned span
  reg [511:0] f_prev;               // last payload beat consumed (0 at start)
  always @(posedge clk)
    if (!rst_n || f_desc_hs)               f_prev <= '0;
    else if (f_w_hs && g < pl_beats)       f_prev <= s_pl_tdata;

  wire [5:0] f_src = f_k - lane_start;    // payload lane, mod 64
  wire [7:0] f_exp = (f_k >= lane_start) ? s_pl_tdata[{f_src, 3'd0} +: 8]
                                         : f_prev[{f_src, 3'd0} +: 8];
  wire f_j_in = ({26'd0, lane_start} <= f_j) && (f_j < {26'd0, lane_start} + len_q);

`endif

  // ---- environment that depends on the packet in hand (see the harness) -----
  always @(*) if (f_past_valid && rst_n) begin
    // the slave sends B only for a done burst
    if (m_axi_bvalid) assume (f_bowe != 4'd0);
    // the parser's frame end: once per packet, in its descriptor cycle or later
    if (frame_end) assume ((f_desc_hs || f_pkt) && !f_tv);
    // a whole end after every payload beat (the last one at the latest)
    if (frame_end && !frame_abort)
      assume (f_desc_hs ? (s_desc.length == 32'd0)
                        : (f_plbeats + {31'd0, f_pl_hs} == f_plt));
    // a short end comes with a payload beat being taken
    if (frame_abort) assume (f_pl_hs);
    // payload only for the packet in the issue side, within its length, and
    // none once its frame has ended
    if (s_pl_tvalid) assume (f_pkt && !f_tv && f_plbeats < f_plt);
  end

  // ---- assertions ------------------------------------------------------------
  always @(*) if (f_past_valid && rst_n) begin
    // fixed encodings, 4 KB rule; AWLEN never above 63, in any state (the
    // AWLEN[7:6] coverage waivers rest on this)
    assert (m_axi_awsize == uet_pkg::AXSIZE_64B && m_axi_awburst == uet_pkg::AXBURST_INCR);
    assert (m_axi_awlen <= 8'd63 && aw_len_q <= 8'd63);
    if (m_axi_awvalid) begin
      assert ({1'b0, m_axi_awaddr[11:6]} + {1'b0, m_axi_awlen[5:0]} <= 7'd63);
      assert (!f_awa && f_pkt);                         // one AW per burst
      assert (m_axi_awlen == f_cur_len);
    end
    if (f_new) begin                                    // a burst starts
      assert (m_axi_awvalid);                           // with its AW
      assert (f_out < MAX_OUT[3:0]);                    // a free slot
      assert ({m_axi_awaddr[63:6], 6'd0} == f_next);    // contiguous bursts
      if (f_wbeats == 32'd0) assert (m_axi_awaddr == f_d_addr);
      assert (!f_ab && !f_fdone);                       // none after abort / the final
    end
    assert (f_out <= MAX_OUT[3:0]);                     // at most MAX_OUT in flight
    if (m_axi_bready) assert (f_bowe != 4'd0);          // only for an owed B
    // W channel
    if (m_axi_wvalid) begin
      assert (f_pkt && !f_wla);                         // inside a burst
      assert (m_axi_wlast == (f_cur_cnt == f_cur_len));
      // every beat writes >= 1 byte, except the zero-filled beats of an abort
      if (!zfill) assert (m_axi_wstrb != '0);
    end
    // packet accounting (issue side)
    assert (desc_ready == !f_pkt);
    assert (busy == (f_pkt || f_out != 4'd0 || commit_q));
    if (s_pl_tready) assert (f_pkt && f_plbeats < f_plt);
    // abort
    if (f_ab && state == S_W && burst_rem != 7'd0) assert (m_axi_wvalid);   // never waits on payload
    if (zfill) assert (m_axi_wstrb == '0 && m_axi_wvalid);
    if (s_pl_tready) assert (!f_ab);
    // completion: the RTL queue is the spec queue; commits are its final,
    // non-aborted pops (or a zero-length packet with nothing in flight)
    assert (cq == f_cq && {{(4-OUT_W){1'b0}}, ccnt} == f_cn);
    assert (commit_q == f_cdue);
    if (commit_q) assert (commit_psn == f_cpsn);
    assert (commit_valid == (f_cdue || (state == S_DONE && !f_ab)));
    if (state == S_DONE) begin
      assert (!commit_q && f_out == 4'd0 && f_cn == 4'd0 && f_tv);   // in order
      assert (f_d_len == 32'd0 && commit_psn == f_d_psn);
    end
    // a final entry closes its packet: every beat written (or aborted)
    if (f_fin_now) assert (f_ab || (f_wbeats == f_tot && f_plbeats == f_plt));
    if (f_bfinal) assert (f_wb_next == f_tot || f_ab);
    // the packet goes only with its frame end
    if (f_leave) assert (f_tv);
`ifdef FV_DMA_DATA
    // exact strobes: lane j of the span is written iff addr <= base+j < addr+len
    if (m_axi_wvalid && {21'd0, g} == (f_j >> 6) && f_j < {15'd0, total_beats, 6'd0})
      assert (m_axi_wstrb[f_j[5:0]] == f_j_in);
    // byte placement: every strobed lane carries its payload byte
    if (m_axi_wvalid && m_axi_wstrb[f_k])
      assert (m_axi_wdata[{f_k, 3'd0} +: 8] == f_exp);
`endif
  end

  always @(posedge clk) if (f_past_valid && rst_n && $past(rst_n)) begin
    if ($past(m_axi_awvalid && !m_axi_awready))
      assert (m_axi_awvalid && m_axi_awaddr == $past(m_axi_awaddr)
              && m_axi_awlen == $past(m_axi_awlen));
    if ($past(m_axi_wvalid && !m_axi_wready))
      assert (m_axi_wvalid && m_axi_wdata == $past(m_axi_wdata)
              && m_axi_wstrb == $past(m_axi_wstrb) && m_axi_wlast == $past(m_axi_wlast));
  end

  // ---- internal invariants (make the above k-inductive) ----------------------
  always @(*) if (f_past_valid && rst_n) begin
    assert (state <= S_DONE);
    assert (f_pkt == (state != S_IDLE));
    assert (tok_v == f_tv && tok_a == f_ta);         // the end token
    if (f_tv) assert (f_pkt);
    if (f_ta) assert (f_tv);
    if (f_tv && !f_ta) assert (f_plbeats == f_plt);  // whole: all payload in
    assert ({{(4-OUT_W){1'b0}}, ocnt} == f_out);
    // the open burst
    assert (f_open == (state == S_W));
    assert (f_awa == (state == S_W && !aw_pend));
    assert (f_wla == (state == S_W && burst_rem == 7'd0));
    if (state == S_W) assert (!(f_awa && f_wla));     // else it would be done
    if (state == S_W && aw_pend) assert (f_out < MAX_OUT[3:0]);   // its slot is free
    assert ((state == S_FIN) == (f_pkt && f_fdone));
    // in flight = the open burst past its AW + the done bursts
    assert (f_out == f_bowe + {3'd0, f_awa});
    // entries = done bursts, bar the final burst waiting in S_FIN
    assert (f_bowe == f_cn + {3'd0, state == S_FIN});
    assert (f_cn <= MAX_OUT[3:0]);
    if (commit_q) assert (state != S_DONE);
    if (state != S_IDLE) begin
      assert (len_q <= `FV_DMA_MAXLEN && addr_q[63:62] == 2'b00);  // from the env
      assert (addr_q == f_d_addr && len_q == f_d_len && psn_q == f_d_psn);
      assert (lane_start == addr_q[5:0] && alignbase == {addr_q[63:6], 6'd0});
      // counter widths: the 11-bit beat counters equal the 32-bit reference
      // counts (f_tot / f_plt from the full descriptor length), so they never
      // truncate for any length the contract allows (<= MAX_PAYLOAD = 65475:
      // at most 1025 beats). The control job runs at FV_DMA_MAXLEN = 65475.
      assert ({21'd0, total_beats} == f_tot && {21'd0, pl_beats} == f_plt);
      assert (f_wbeats == {21'd0, g} && g <= total_beats);
      assert (total_beats <= 11'd1025 && pl_beats <= 11'd1024);
      assert (f_plbeats + f_zf == ((g < pl_beats) ? g : pl_beats));
      if (f_zf != 32'd0) assert (f_ab);
      // f_next already points past an open burst
      assert (f_next == alignbase + {47'd0, (state == S_W) ? g + {4'd0, burst_rem} : g, 6'd0});
`ifdef FV_DMA_DATA
      assert (plp == f_prev);          // carry register = last payload beat
      assert (!f_ta);                  // the data job's environment never aborts
`endif
    end
    if (state == S_AW || state == S_W || state == S_FIN)
      assert (len_q != 32'd0);                         // len 0 goes to S_Z
    if (state == S_AW) assert (g < total_beats && !f_fdone);
    if (state == S_W) begin
      assert (burst_rem <= 7'd64);
      assert ({24'd0, f_wcnt} + {25'd0, burst_rem} == {24'd0, f_blen} + 32'd1);
      assert (aw_len_q == f_blen && aw_len_q <= 8'd63);
      assert ({1'b0, aw_addr_q[11:6]} + {1'b0, aw_len_q[5:0]} <= 7'd63);
      assert ({aw_addr_q[63:6], 6'd0} == alignbase + {47'd0, g - {3'd0, f_wcnt}, 6'd0});
      if (g == {3'd0, f_wcnt}) assert (aw_addr_q == addr_q);
      assert ({21'd0, g} + {25'd0, burst_rem} <= {21'd0, total_beats});
      assert (!f_fdone);
    end
    if (state == S_FIN) assert (g == total_beats || f_ab);
    if (state == S_Z || state == S_DONE) assert (f_d_len == 32'd0 && !f_ta);
    // burst-size counters (7 bits): a burst is at most 64 beats (4 KB / 64 B)
    // and at least one, in every state, idle included
    assert (burst_rem <= 7'd64);
    assert (beats_to_4k != 7'd0 && beats_to_4k <= 7'd64);
    assert (beats_left <= 7'd64);
    assert (burst_beats <= 7'd64);
  end

  // ---- reachability ----------------------------------------------------------
  reg [1:0] f_nbursts;
  always @(posedge clk)
    if (!rst_n || f_desc_hs) f_nbursts <= 2'd0;
    else if (f_aw_hs && f_nbursts != 2'd3) f_nbursts <= f_nbursts + 2'd1;

  always @(*) if (f_past_valid && rst_n) begin
    cover (commit_valid && commit_q);                            // a packet commits
    cover (f_fin_now && f_nbursts == 2'd2 && !f_ab);             // 4 KB split
    cover (f_fin_now && f_d_addr[5:0] != 6'd0 && f_wbeats == f_plt + 32'd1 && !f_ab); // flush beat
    cover (commit_valid && state == S_DONE);                     // zero-length
    cover (m_axi_wvalid && !m_axi_wready && f_cur_cnt != 8'd0);  // mid-burst stall
    cover (f_fin_now && f_ab && f_zf >= 32'd2);                  // abort zero-fills
    cover (state == S_AW && f_ab);                               // abort before a burst
    cover (f_out == MAX_OUT[3:0] && state == S_AW);              // all slots busy
    cover (commit_q && f_pkt && f_d_psn != commit_psn);          // commit while the next packet issues
    cover (state == S_FIN && !f_tv);                             // final burst waits for the frame end
    cover (state == S_Z && f_out != 4'd0);                       // zero-length behind bursts
    cover (f_w_hs && !f_awa && !f_aw_hs && f_cur_cnt != 8'd0);   // W runs ahead of its AW
    cover (f_new && f_aw_hs && f_w_hs);                          // AW + first W in one cycle
    cover (f_aw_hs && f_wla);                                    // AW after the burst's WLAST
    cover (f_bc && f_open && f_fdone == 1'b0 && f_nbursts != 2'd0 && f_new == 1'b0); // burst done
  end
