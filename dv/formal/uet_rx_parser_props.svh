// =============================================================================
// uet_rx_parser_props.svh — formal properties for uet_rx_parser.
//
// `include`d inside the module under `ifdef FORMAL` (Verilator / Icarus never
// define it), so checks can relate interface bookkeeping to internal state —
// Yosys 0.33 has no hierarchical references. Environment: fv_uet_rx_parser.sv.
// Package names are written qualified: this file is spliced in after
// yosys_compat.py has rewritten the module.
//
// Spec checked (k-induction => unbounded):
//   Accept / status — the status pulses and the descriptor fire only on the
//     beat-1 handshake of a packet of >= 2 beats; rkey_err / bounds_err /
//     rx_pkt_inc are mutually exclusive; rx_pkt_inc == m_desc_valid ==
//     format ok (incl. IPv4 total length == 60 + ses.length) & R_Key match &
//     offset + length <= MR_LEN, the bound taken in full (65-bit)
//     arithmetic; descriptor = {MR_BASE + offset, length, PSN,
//     MSG_ID} decoded byte-wise from the big-endian header.
//   Payload stream — AXI4-Stream rules (held stable until accepted); only for
//     an accepted packet with length > 0; exactly ceil(length/64) beats, TLAST
//     only on the last, TKEEP all ones except the last beat (length mod 64).
//   Packet framing — every packet is consumed through its TLAST; a runt
//     (TLAST on beat 0) raises nothing.
//   Frame end (to the DMA) — frame_end fires exactly once per accepted packet
//     (descriptor), in the first cycle in which its frame has been consumed
//     through TLAST and its payload is out (or the frame ended short and the
//     last beat it can fill is out); never otherwise. The header beat (the
//     descriptor) waits for desc_ready. frame_psn is the PSN of the packet
//     frame_end ends (for the truncation NACK).
//   Truncated frames — frame_abort (= trunc_err) fires exactly with the
//     frame_end of an accepted frame with length > 0 whose real size (TKEEP on
//     its TLAST beat) is below 74 + length. So for any frame the parser is
//     only idle again once the payload is out or aborted.
//   With FV_RX_WELLFORMED (the MAC delivers each frame whole): every kept
//   byte of output beat j lane k (k arbitrary) is packet byte 74 + 64j + k.
// =============================================================================

`ifndef FV_RX_MAXLEN
  `define FV_RX_MAXLEN 9000
`endif

  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;

  // ---- interface bookkeeping -------------------------------------------------
  wire f_in_hs  = s_axis_rx_tvalid && s_axis_rx_tready;
  wire f_out_hs = m_pl_tvalid && m_pl_tready;

  reg  [15:0]  f_in_n;          // input beats of this packet already consumed
  reg  [511:0] f_b0;            // its beat 0
  reg          f_acc;           // this packet was accepted (len > 0)
  reg  [31:0]  f_len;           // its SES length
  reg          f_pl_open;       // accepted payload not yet fully emitted
  reg  [15:0]  f_out_n;         // payload beats emitted for it
  reg  [32:0]  f_fbytes;        // real bytes of this frame so far
  reg          f_shortp;        // accepted frame ended short, abort not yet given

  // bytes an input beat carries (TKEEP counts on the TLAST beat only)
  function automatic [6:0] f_kc(input [63:0] k);
    integer i;
    f_kc = 7'd0;
    for (i = 0; i < 64; i = i + 1) f_kc = f_kc + {6'd0, k[i]};
  endfunction
  wire [6:0]  f_bb      = s_axis_rx_tlast ? f_kc(s_axis_rx_tkeep) : 7'd64;
  wire [32:0] f_fb_now  = ((f_in_n == 16'd0) ? 33'd0 : f_fbytes) + {26'd0, f_bb};

  // spec decode of the header: packet byte k (< 128) from {beat 1, beat 0}
  wire [1023:0] f_pk = {s_axis_rx_tdata, f_b0};       // valid on the beat-1 cycle
  function automatic [7:0] f_byte(input [1023:0] pk, input integer k);
    f_byte = pk[8*k +: 8];
  endfunction
  wire [15:0] f_ethertype = {f_byte(f_pk, 12), f_byte(f_pk, 13)};
  wire [15:0] f_iplen     = {f_byte(f_pk, 16), f_byte(f_pk, 17)};
  wire [7:0]  f_proto     = f_byte(f_pk, 23);
  wire [15:0] f_dport     = {f_byte(f_pk, 36), f_byte(f_pk, 37)};
  wire [7:0]  f_pdsctl    = f_byte(f_pk, 42);
  wire [15:0] f_psn       = {f_byte(f_pk, 44), f_byte(f_pk, 45)};
  wire [7:0]  f_opc       = f_byte(f_pk, 50);
  wire [15:0] f_msgid     = {f_byte(f_pk, 52), f_byte(f_pk, 53)};
  wire [31:0] f_rkey      = {f_byte(f_pk, 54), f_byte(f_pk, 55), f_byte(f_pk, 56), f_byte(f_pk, 57)};
  wire [63:0] f_off       = {f_byte(f_pk, 58), f_byte(f_pk, 59), f_byte(f_pk, 60), f_byte(f_pk, 61),
                             f_byte(f_pk, 62), f_byte(f_pk, 63), f_byte(f_pk, 64), f_byte(f_pk, 65)};
  wire [31:0] f_hlen      = {f_byte(f_pk, 66), f_byte(f_pk, 67), f_byte(f_pk, 68), f_byte(f_pk, 69)};

  // IPv4 total length must equal 60 + ses.length (no wrap: 33-bit compare)
  wire f_fmt  = f_ethertype == 16'h0800 && f_proto == 8'h11 && f_dport == 16'h12B9 &&
                f_pdsctl == 8'h12 && f_opc == 8'h01 &&
                {17'd0, f_iplen} == {1'b0, f_hlen} + 33'd60;
  wire f_rkok = f_rkey == cfg_mr_rkey;
  wire f_bdok = ({1'b0, f_off} + {33'd0, f_hlen}) <= {33'd0, cfg_mr_len};   // no wrap
  wire f_beat1 = f_in_hs && f_in_n == 16'd1;

  wire [31:0] f_nbeats  = (f_len + 32'd63) >> 6;                      // payload beats
  wire [6:0]  f_lastkb  = (f_len[5:0] == 6'd0) ? 7'd64 : {1'b0, f_len[5:0]};
  // index of the TLAST input beat of a well-formed packet of 74 + len bytes
  wire [31:0] f_lastin_live = (f_hlen + 32'd73) >> 6;
  wire [31:0] f_lastin      = (f_len  + 32'd73) >> 6;

  always @(posedge clk) begin
    if (!rst_n) begin
      f_in_n <= 16'd0; f_acc <= 1'b0; f_pl_open <= 1'b0; f_out_n <= 16'd0;
      f_fbytes <= 33'd0; f_shortp <= 1'b0;
    end else begin
      if (f_in_hs) begin
        if (f_in_n == 16'd0) f_b0 <= s_axis_rx_tdata;
        f_fbytes <= f_fb_now;
        // an accepted packet's frame ends short of 74 + length bytes
        if (s_axis_rx_tlast &&
            ((f_beat1 && f_fmt && f_rkok && f_bdok && f_hlen != 32'd0 &&
              f_fb_now < {1'b0, f_hlen} + 33'd74) ||
             (f_in_n >= 16'd2 && f_acc && f_pl_open && f_fb_now < {1'b0, f_len} + 33'd74)))
          f_shortp <= 1'b1;
        f_in_n <= s_axis_rx_tlast ? 16'd0 : ((f_in_n == 16'hFFFF) ? f_in_n : f_in_n + 16'd1);
        if (f_beat1) begin
          f_len <= f_hlen;
          f_acc <= f_fmt && f_rkok && f_bdok && f_hlen != 32'd0;
          if (f_fmt && f_rkok && f_bdok && f_hlen != 32'd0) begin
            f_pl_open <= 1'b1;
            f_out_n   <= 16'd0;
          end
        end
        if (s_axis_rx_tlast) f_acc <= 1'b0;      // packet over: no more input
      end
      if (f_out_hs) begin
        f_out_n <= f_out_n + 16'd1;
        if (m_pl_tlast) f_pl_open <= 1'b0;
      end
      if (trunc_err) begin                    // aborted: nothing more is owed
        f_pl_open <= 1'b0;
        f_shortp  <= 1'b0;
      end
    end
  end

  // ---- frame end shadow ------------------------------------------------------
  // f_owe: an accepted packet's frame end is still owed; f_ind: its frame has
  // been consumed through TLAST (earlier cycle). The end is due once both the
  // input is done and the payload is (all out, or the short frame's last beat).
  reg  f_owe, f_ind;
  reg  [15:0] f_apsn;                    // PSN of the accepted packet in hand
  always @(posedge clk) if (m_desc_valid) f_apsn <= f_psn;
  wire f_owe_now = f_owe || m_desc_valid;
  wire f_ind_now = f_ind || (f_in_hs && s_axis_rx_tlast);
  // (on the header beat: done only for length 0 — no payload, no output yet)
  wire f_pld_now = f_beat1 ? (f_hlen == 32'd0)
                           : (!f_pl_open || (f_out_hs && m_pl_tlast) || trunc_err);
  // the packet's length and real size, as of this cycle
  wire [31:0] f_len_now = f_beat1 ? f_hlen : f_len;
  wire [32:0] f_size    = (f_in_hs && s_axis_rx_tlast) ? f_fb_now : f_fbytes;
  always @(posedge clk) begin
    if (!rst_n) begin
      f_owe <= 1'b0; f_ind <= 1'b0;
    end else if (frame_end) begin
      f_owe <= 1'b0; f_ind <= 1'b0;
    end else begin
      f_owe <= f_owe_now;
      f_ind <= f_owe_now && f_ind_now;
    end
  end

  // ---- payload bytes: arbitrary output lane f_k ------------------------------
  // Output beat j lane k must carry packet byte 74 + 64j + k, i.e. lane
  // (k + 10) mod 64 of input beat j+1 (k < 54) or of input beat j+2 (k >= 54).
  // f_prev shadows the last input beat consumed.
  (* anyconst *) reg [5:0] f_k;
  reg [511:0] f_prev;
  always @(posedge clk) if (rst_n && f_in_hs) f_prev <= s_axis_rx_tdata;
  wire [5:0] f_src = f_k + 6'd10;                      // input lane, mod 64
  wire [7:0] f_exp = (f_k < 6'd54) ? f_prev[{f_src, 3'd0} +: 8]
                                   : s_axis_rx_tdata[{f_src, 3'd0} +: 8];

  // ---- environment: lengths (and, optionally, well-formed packets) ----------
  // These need the parser's view of the packet, so they live here.
  always @(*) if (f_past_valid && rst_n && f_beat1 && f_fmt && f_rkok && f_bdok)
    assume (f_hlen <= `FV_RX_MAXLEN);
`ifdef FV_RX_WELLFORMED
  // The MAC delivers each frame whole: 14 + IPv4 total length bytes. For an
  // accepted packet that is 74 + ses.length (the parser checks the two lengths
  // agree), so TLAST comes on beat (73 + length) / 64 and its TKEEP marks the
  // last ((73 + length) mod 64) + 1 bytes. Job uet_rx_parser_any drops this.
  wire [6:0] f_lastkeep_live = {1'b0, f_hlen[5:0] + 6'd9} + 7'd1;   // (73+len)%64+1
  wire [6:0] f_lastkeep      = {1'b0, f_len[5:0]  + 6'd9} + 7'd1;
  always @(*) if (f_past_valid && rst_n && s_axis_rx_tvalid) begin
    if (f_in_n == 16'd1 && f_fmt && f_rkok && f_bdok && f_hlen != 32'd0) begin
      assume (s_axis_rx_tlast == (f_lastin_live == 32'd1));
      if (s_axis_rx_tlast) assume (f_kc(s_axis_rx_tkeep) == f_lastkeep_live);
    end
    if (f_in_n >= 16'd2 && f_acc) begin
      assume (s_axis_rx_tlast == ({16'd0, f_in_n} == f_lastin));
      if (s_axis_rx_tlast) assume (f_kc(s_axis_rx_tkeep) == f_lastkeep);
    end
  end
`endif
  // AXI4-Stream: a TLAST beat is packed from lane 0 and carries >= 1 byte
  always @(*) if (f_past_valid && rst_n && s_axis_rx_tvalid && s_axis_rx_tlast)
    assume (s_axis_rx_tkeep != 64'd0 && (s_axis_rx_tkeep & (s_axis_rx_tkeep + 64'd1)) == 64'd0);

  // ---- assertions --------------------------------------------------------------
  always @(*) if (f_past_valid && rst_n) begin
    // status / descriptor only on a beat-1 handshake
    if (rx_pkt_inc || rkey_err || bounds_err || m_desc_valid) assert (f_beat1);
    assert ({2'd0, rx_pkt_inc} + {2'd0, rkey_err} + {2'd0, bounds_err} <= 3'd1);
    assert (m_desc_valid == rx_pkt_inc);
    if (f_beat1) begin
      assert (rx_pkt_inc == (f_fmt && f_rkok && f_bdok));
      assert (rkey_err   == (f_fmt && !f_rkok));
      assert (bounds_err == (f_fmt && f_rkok && !f_bdok));
    end
    if (m_desc_valid) begin
      assert (m_desc.addr == cfg_mr_base + f_off);
      assert (m_desc.length == f_hlen && m_desc.psn == f_psn && m_desc.msg_id == f_msgid);
    end
    // payload stream framing
    if (m_pl_tvalid) begin
      assert (f_pl_open);
      assert ({16'd0, f_out_n} < f_nbeats);
      assert (m_pl_tlast == ({16'd0, f_out_n} == f_nbeats - 32'd1));
      assert (m_pl_tkeep == (m_pl_tlast ? ~({64{1'b1}} << f_lastkb) : {64{1'b1}}));
    end
`ifdef FV_RX_WELLFORMED
    // payload bytes (well-formed packets: the lanes TKEEP marks are payload)
    if (m_pl_tvalid && m_pl_tkeep[f_k])
      assert (m_pl_tdata[{f_k, 3'd0} +: 8] == f_exp && (state == S_PAY || f_k < 6'd54));
`endif
    // the payload is out (or aborted) before the parser takes the next packet
    if (state == S_IDLE) assert (!f_pl_open && !f_shortp);
    // truncated frames: abort exactly for a short accepted frame
    if (trunc_err) assert (f_shortp || (f_in_hs && s_axis_rx_tlast && f_in_n >= 16'd2 && f_acc &&
                                        f_pl_open && f_fb_now < {1'b0, f_len} + 33'd74));
    // frame end: once per accepted packet, exactly when it is due
    if (m_desc_valid) assert (!f_owe);
    assert (frame_end == (f_owe_now && f_ind_now && f_pld_now));
    assert (frame_abort == trunc_err);
    if (frame_end) assert (frame_psn == (m_desc_valid ? f_psn : f_apsn));
    // (a frame that ran past its length — its tail dropped in S_DROP — is
    // never short; its byte count may run on without bound there)
    if (frame_end && state != S_DROP)
      assert (frame_abort == (f_len_now != 32'd0 && f_size < {1'b0, f_len_now} + 33'd74));
    if (state == S_DROP) assert (!frame_abort);
    // the header beat (descriptor) only while the DMA can take it
    if (f_beat1) assert (desc_ready);
  end

  always @(posedge clk) if (f_past_valid && rst_n && $past(rst_n)) begin
    if ($past(m_pl_tvalid && !m_pl_tready))
      assert (m_pl_tvalid && m_pl_tdata == $past(m_pl_tdata) &&
              m_pl_tkeep == $past(m_pl_tkeep) && m_pl_tlast == $past(m_pl_tlast));
  end

  // ---- internal invariants (make the above k-inductive) ----------------------
  always @(*) if (f_past_valid && rst_n) begin
    assert (state <= S_DROP);
    assert ((state == S_IDLE || state == S_FLUSH) == (f_in_n == 16'd0));
    // frame end owed: from the descriptor to the end, which leaves S_PAY /
    // S_FLUSH / S_DROP (accepted) or comes with the header beat (len 0 + TLAST)
    assert (f_owe == ((state == S_PAY || state == S_FLUSH || state == S_DROP) && acc_q));
    if (state == S_PAY) assert (acc_q);
    if (f_owe) assert (d0[8*44 +: 16] == {f_apsn[7:0], f_apsn[15:8]});   // its PSN bytes, held
    if (state == S_FLUSH) assert (acc_q && f_ind);
    if (state == S_PAY || state == S_DROP) assert (!f_ind);
    if (state == S_DROP && acc_q) assert (!f_pl_open);
    assert (f_pl_open == (state == S_PAY || state == S_FLUSH));
    assert (f_shortp == (state == S_FLUSH && short_q));
    if (state != S_IDLE && state != S_FLUSH) assert (fbytes == f_fbytes);
    if (state == S_PAY || state == S_FLUSH) assert (len_q == f_len);
    if (state == S_FLUSH) begin
      // the frame ended on input beat out_n + 1; short_q says if it was short
      assert (f_fbytes >  {11'd0, f_out_n + 16'd1, 6'd0} &&
              f_fbytes <= {11'd0, f_out_n + 16'd2, 6'd0});
      assert (short_q == (f_fbytes < {1'b0, f_len} + 33'd74));
    end
    if (state == S_PAY) assert (f_fbytes == {11'd0, f_in_n, 6'd0} &&
                                f_fbytes < {1'b0, f_len} + 33'd138 &&
                                {16'd0, f_out_n} + 32'd1 == {16'd0, f_in_n} - 32'd1);
    assert ((state == S_HDR) == (f_in_n == 16'd1));
    if (state == S_HDR) assert (f_fbytes == 33'd64);  // one full beat so far
    if (state != S_IDLE && state != S_FLUSH) assert (d0 == f_b0);
    if (state == S_PAY || state == S_FLUSH) begin
      assert (f_pl_open && f_acc == (state == S_PAY));
      assert (rem == f_len - {f_out_n[9:0], 6'd0} && rem != 32'd0);
      assert ({16'd0, f_out_n} < f_nbeats);           // payload still owed
      assert (f_len <= `FV_RX_MAXLEN);
    end
`ifdef FV_RX_WELLFORMED
    if (state == S_PAY) assert ({16'd0, f_in_n} <= f_lastin);
    if (state == S_FLUSH) assert ({16'd0, f_out_n} + 32'd1 == f_nbeats && !short_q);
    if (state == S_PAY || state == S_FLUSH) assert (dprev == f_prev);   // carry register
`endif
  end

  // ---- reachability ----------------------------------------------------------
  always @(*) if (f_past_valid && rst_n) begin
    cover (f_out_hs && m_pl_tlast && f_len == 32'd1);                 // 1-byte payload
    cover (f_out_hs && m_pl_tlast && f_len == 32'd54 && f_out_n == 0); // fits beat 1
    cover (f_out_hs && m_pl_tlast && f_out_n == 16'd2);                // 3-beat payload
    cover (m_pl_tvalid && !m_pl_tready && state == S_PAY);             // back-pressure
    cover (rkey_err);
    cover (bounds_err);
    cover (f_in_hs && s_axis_rx_tlast && f_in_n == 16'd0);             // runt
    cover (f_in_hs && s_axis_rx_tlast && state == S_DROP);             // dropped tail
`ifndef FV_RX_WELLFORMED
    cover (trunc_err && state == S_FLUSH);                             // short, via flush
    cover (trunc_err && state == S_PAY);                               // short in last beat
    cover (frame_end && state == S_DROP);                              // end after a longer frame's tail
    cover (frame_end && f_beat1);                                      // zero-length, header-only
    cover (s_axis_rx_tvalid && f_in_n == 16'd1 && !desc_ready);        // header waits for the DMA
`endif
  end
