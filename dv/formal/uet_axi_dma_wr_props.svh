// =============================================================================
// uet_axi_dma_wr_props.svh — formal properties for uet_axi_dma_wr.
//
// `include`d inside the module under `ifdef FORMAL` (Verilator / Icarus never
// define it), so the checks can relate interface bookkeeping to internal state
// — Yosys 0.33 has no hierarchical references. The environment (AXI4 slave,
// payload AXI4-Stream source, descriptor rules) is constrained by
// dv/formal/fv_uet_axi_dma_wr.sv.
//
// Checked (k-induction => unbounded):
//   AXI4 write master — AW / W held stable until accepted; AWSIZE = 64 B,
//     AWBURST = INCR, AWLEN <= 63; no burst crosses a 4 KB boundary; at most one
//     burst in flight (next AW only after the previous B); W only inside a
//     burst, exactly AWLEN+1 beats, WLAST on the last; every beat strobes >= 1
//     byte (bar the zero-filled beats of an abort); bursts are
//     address-contiguous starting at the descriptor address.
//   Packet — busy exactly while a descriptor is in progress; at most one
//     commit per descriptor, only after the last B, carrying its PSN, after
//     exactly ceil((addr%64 + len)/64) W beats and ceil(len/64) payload beats;
//     never pulls payload beyond ceil(len/64).
//   Abort (pl_abort, a truncated frame) — no commit once it is seen; no new
//     AW after it; the DMA never waits on payload after it (zero-strobe W
//     beats stand in), pulls no payload after it, and the W/AW stability
//     rules above still hold across it.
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
  wire f_desc_hs = s_desc_valid  && !busy;

  reg        f_pkt;            // descriptor accepted, packet not finished
  reg        f_ab;             // pl_abort seen (in an earlier cycle) this packet
  reg        p_awvalid;
  reg [31:0] f_zf;             // zero-filled W beats this packet
  reg        f_aw_open;        // AW accepted, WLAST not yet
  reg        f_b_owed;         // WLAST sent, B not yet
  reg [7:0]  f_wcnt;           // W beats in the open burst
  reg [7:0]  f_awlen_q;        // its AWLEN
  reg [31:0] f_wbeats;         // W beats this packet
  reg [31:0] f_plbeats;        // payload beats consumed this packet
  reg [63:0] f_next;           // expected 64B-aligned start of the next burst
  reg [63:0] f_d_addr;
  reg [31:0] f_d_len;
  reg [15:0] f_d_psn;

  always @(posedge clk) p_awvalid <= rst_n && m_axi_awvalid;
  always @(posedge clk) begin
    if (!rst_n) begin
      f_pkt <= 1'b0; f_aw_open <= 1'b0; f_b_owed <= 1'b0; f_ab <= 1'b0; f_zf <= 32'd0;
      f_wcnt <= 8'd0; f_wbeats <= 32'd0; f_plbeats <= 32'd0;
    end else begin
      if (f_desc_hs) begin
        f_pkt     <= 1'b1;
        f_d_addr  <= s_desc.addr;
        f_d_len   <= s_desc.length;
        f_d_psn   <= s_desc.psn;
        f_next    <= {s_desc.addr[63:6], 6'd0};
        f_wbeats  <= 32'd0;
        f_plbeats <= 32'd0;
        f_ab      <= 1'b0;
        f_zf      <= 32'd0;
      end
      if (state == S_DONE) f_pkt <= 1'b0;             // committed or aborted
      if (pl_abort && f_pkt) f_ab <= 1'b1;
      if (f_w_hs && zfill)   f_zf <= f_zf + 32'd1;
      if (f_aw_hs) begin
        f_aw_open <= 1'b1;
        f_awlen_q <= m_axi_awlen;
        f_wcnt    <= 8'd0;
        f_next    <= f_next + {49'd0, ({1'b0, m_axi_awlen} + 9'd1), 6'd0};
      end
      if (f_w_hs) begin
        f_wcnt   <= f_wcnt + 8'd1;
        f_wbeats <= f_wbeats + 32'd1;
        if (m_axi_wlast) begin f_aw_open <= 1'b0; f_b_owed <= 1'b1; end
      end
      if (f_pl_hs) f_plbeats <= f_plbeats + 32'd1;
      if (f_b_hs)  f_b_owed  <= 1'b0;
    end
  end

  wire [31:0] f_tot = ({26'd0, f_d_addr[5:0]} + f_d_len + 32'd63) >> 6;
  wire [31:0] f_plt = (f_d_len + 32'd63) >> 6;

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

  // ---- assertions ------------------------------------------------------------
  always @(*) if (f_past_valid && rst_n) begin
    // fixed encodings, 4 KB rule
    assert (m_axi_awsize == uet_pkg::AXSIZE_64B && m_axi_awburst == uet_pkg::AXBURST_INCR);
    if (m_axi_awvalid) begin
      assert (m_axi_awlen <= 8'd63);
      assert ({1'b0, m_axi_awaddr[11:6]} + {1'b0, m_axi_awlen[5:0]} <= 7'd63);
      assert (!f_aw_open && !f_b_owed && f_pkt);       // single outstanding
      assert ({m_axi_awaddr[63:6], 6'd0} == f_next);   // contiguous bursts
      if (f_wbeats == 32'd0) assert (m_axi_awaddr == f_d_addr);
    end
    // W channel
    if (m_axi_wvalid) begin
      assert (f_aw_open);
      assert (m_axi_wlast == (f_wcnt == f_awlen_q));
      // every beat writes >= 1 byte, except the zero-filled beats of an abort
      if (!zfill) assert (m_axi_wstrb != '0);
    end
    // packet accounting
    assert (busy == f_pkt);
    if (s_pl_tready) assert (f_pkt && f_plbeats < f_plt);
    // abort
    if (commit_valid) assert (!f_ab && !pl_abort);   // aborted: never committed
    if (m_axi_awvalid && !p_awvalid) assert (!f_ab); // no new burst after it
    if (f_ab && state == S_W) assert (m_axi_wvalid); // never waits on payload
    if (zfill) assert (m_axi_wstrb == '0 && m_axi_wvalid);
    if (s_pl_tready) assert (!f_ab && !pl_abort);
    if (commit_valid) begin
      assert (f_pkt && !f_aw_open && !f_b_owed);
      assert (commit_psn == f_d_psn);
      assert (f_wbeats  == ((f_d_len == 32'd0) ? 32'd0 : f_tot));
      assert (f_plbeats == f_plt);
    end
`ifdef FV_DMA_DATA
    // exact strobes: lane j of the span is written iff addr <= base+j < addr+len
    if (m_axi_wvalid && g == (f_j >> 6) && f_j < {total_beats[25:0], 6'd0})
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
    assert (f_ab == abort_q);                        // same event, same cycle
    if (state != S_IDLE) begin
      assert (len_q <= `FV_DMA_MAXLEN && addr_q[63:62] == 2'b00);  // from the env
      assert (addr_q == f_d_addr && len_q == f_d_len && psn_q == f_d_psn);
      assert (lane_start == addr_q[5:0] && alignbase == {addr_q[63:6], 6'd0});
      assert (total_beats == f_tot && pl_beats == f_plt);
      assert (f_wbeats == g && g <= total_beats);
      // counter widths: the high bits never set, so the beat registers are
      // wider than any legal transfer needs. A legal length is <= 65475 B
      // (16-bit IPv4 total length - 60), so total_beats/pl_beats/g <= 1025 and
      // fit in 11 bits; beats_rem (= total_beats - g, read only while
      // g <= total_beats) too. Proves the matching coverage waivers and retires
      // the "total_beats wraps near 4 GiB" edge: it cannot, for a legal input.
      assert (total_beats[31:11] == 21'd0);
      assert (pl_beats[31:11]    == 21'd0);
      assert (g[31:11]           == 21'd0);
      assert (beats_rem[31:11]   == 21'd0);
      assert (f_plbeats + f_zf == ((g < pl_beats) ? g : pl_beats));
      if (f_zf != 32'd0) assert (abort_q);
      // f_next already points past an open burst
      assert (f_next == alignbase + {26'd0, (state == S_W) ? g + {24'd0, burst_rem} : g, 6'd0});
`ifdef FV_DMA_DATA
      assert (plp == f_prev);          // carry register = last payload beat
      assert (!abort_q);               // the data job's environment never aborts
`endif
    end
    assert (f_aw_open == (state == S_W));
    assert (f_b_owed  == (state == S_B));
    if (state == S_AW || state == S_W || state == S_B)
      assert (len_q != 32'd0);                         // len 0 goes straight to DONE
    if (state == S_AW) assert (g < total_beats);
    if (state == S_W) begin
      assert (burst_rem != 8'd0 && burst_rem <= 8'd64);
      assert ({24'd0, f_wcnt} + {24'd0, burst_rem} == {24'd0, f_awlen_q} + 32'd1);
      assert (g + {24'd0, burst_rem} <= total_beats);
    end
    if (state == S_DONE) assert (f_d_len == 32'd0 || g == total_beats || abort_q);
    if (state == S_B && g >= total_beats) assert (g == total_beats);
    // burst-size counters: a burst is at most 64 beats (4 KB / 64 B), so bit 7
    // never sets (these hold in every state, idle included). Proves the four
    // bit-7 toggle waivers for burst_rem / burst_beats / beats_to_4k / beats_left.
    assert (burst_rem[7]   == 1'b0);
    assert (beats_to_4k[7] == 1'b0);
    assert (beats_left[7]  == 1'b0);
    assert (burst_beats[7] == 1'b0);
  end

  // ---- reachability ----------------------------------------------------------
  reg [1:0] f_nbursts;
  always @(posedge clk)
    if (!rst_n || f_desc_hs) f_nbursts <= 2'd0;
    else if (f_aw_hs && f_nbursts != 2'd3) f_nbursts <= f_nbursts + 2'd1;

  always @(*) if (f_past_valid && rst_n) begin
    cover (commit_valid && f_d_len != 32'd0);                    // a packet completes
    cover (commit_valid && f_nbursts == 2'd2);                   // 4 KB split
    cover (commit_valid && f_d_addr[5:0] != 6'd0 && f_wbeats == f_plt + 32'd1); // flush beat
    cover (commit_valid && f_d_len == 32'd0);                    // zero-length
    cover (m_axi_wvalid && !m_axi_wready && f_wcnt != 8'd0);     // mid-burst stall
    cover (state == S_DONE && abort_q && zfill == 1'b0 && f_zf >= 32'd2); // abort zero-fills
    cover (state == S_DONE && abort_q && g < total_beats);       // later bursts skipped
  end
