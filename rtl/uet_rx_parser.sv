// =============================================================================
// uet_rx_parser.sv — UET RX header parser, validator, payload realigner.
//
// Consumes the 512-bit AXI4-Stream from the MAC. Beat 0 + the low bytes of
// beat 1 hold the 74-byte prologue (outer 42B + PDS 8B + SES 24B, see
// docs/register_map.md). At beat 1 the parser extracts and validates the
// headers and, on success, emits a one-cycle write descriptor
// {addr, length, psn, msg_id} together with the captured outer header (for the
// TX ACK), then realigns and streams the payload so that payload byte 0 lands
// on byte lane 0 of the m_pl_* AXI4-Stream.
//
// The payload starts at byte PROLOGUE_LEN (74) = 1 beat + 10 bytes, a constant
// offset, so realignment is a fixed 2-beat barrel shift (plan "Step 2").
// Backpressure on m_pl_tready propagates to s_axis_rx_tready. A new frame's
// first beat is taken at once; its header beat waits until the DMA can take
// the descriptor (desc_ready), so the parser overlaps a frame's header with
// the DMA finishing the previous packet. Each accepted frame ends with one
// frame_end pulse (frame_abort if it was short); the parser never holds up
// the stream for an abort.
//
// Research/DV model, NOT a compliant UET implementation.
// =============================================================================
`include "uet_pkg.sv"

module uet_rx_parser
  import uet_pkg::*;
(
    input  logic              clk,
    input  logic              rst_n,

    input  logic              enable,
    // the DMA takes a descriptor this cycle (its issue side is idle); the
    // header beat waits for it, so a frame can start while the DMA finishes
    // the previous packet
    input  logic              desc_ready,
    input  logic [63:0]       cfg_mr_base,
    input  logic [31:0]       cfg_mr_len,
    input  logic [31:0]       cfg_mr_rkey,

    // ---- RX AXI4-Stream slave ----------------------------------------------
    input  logic [DATA_W-1:0] s_axis_rx_tdata,
    input  logic [KEEP_W-1:0] s_axis_rx_tkeep,
    input  logic              s_axis_rx_tvalid,
    output logic              s_axis_rx_tready,
    input  logic              s_axis_rx_tlast,

    // ---- write descriptor + ACK template out (1-cycle strobe m_desc_valid) --
    output wr_desc_t          m_desc,
    output logic [8*OUTER_LEN-1:0] m_outer,   // bytes 0..41 of the packet
    output logic              m_desc_valid,

    // ---- realigned payload AXI4-Stream master -------------------------------
    output logic [DATA_W-1:0] m_pl_tdata,
    output logic [KEEP_W-1:0] m_pl_tkeep,
    output logic              m_pl_tvalid,
    input  logic              m_pl_tready,
    output logic              m_pl_tlast,

    // ---- status pulses ------------------------------------------------------
    output logic              rx_pkt_inc,
    output logic              rkey_err,
    output logic              bounds_err,
    output logic              trunc_err,      // pulse: accepted frame ended short
    output logic              busy,

    // ---- end of an accepted frame (one pulse per descriptor) -----------------
    // frame_abort with it: the frame ended short of its header's length (the
    // DMA zero-fills what it still owes and skips the commit)
    output logic              frame_end,
    output logic              frame_abort,
    // PSN of the frame frame_end closes (its descriptor's PSN)
    output logic [15:0]       frame_psn
);

  // payload sub-beat offset: bytes of beat 1 that precede the payload
  localparam int unsigned PL_SHIFT = PROLOGUE_LEN - BYTES_PER_BEAT; // 10

  // ---- big-endian field extractors -----------------------------------------
  localparam int unsigned WIN_W = 560;        // {beat1[47:0], beat0}

  // (Verilog-2005 function forms so the Yosys frontend used by `make formal`
  // reads them, too)
  function automatic [15:0] be16(input [WIN_W-1:0] w, input integer off);
    be16 = {w[8*off +: 8], w[8*(off+1) +: 8]};
  endfunction
  function automatic [31:0] be32(input [WIN_W-1:0] w, input integer off);
    be32 = {w[8*off +: 8], w[8*(off+1) +: 8], w[8*(off+2) +: 8], w[8*(off+3) +: 8]};
  endfunction
  function automatic [63:0] be64(input [WIN_W-1:0] w, input integer off);
    be64 = {w[8*off +: 8], w[8*(off+1) +: 8], w[8*(off+2) +: 8], w[8*(off+3) +: 8],
            w[8*(off+4) +: 8], w[8*(off+5) +: 8], w[8*(off+6) +: 8], w[8*(off+7) +: 8]};
  endfunction

  // number of TKEEP lanes set (an AXI4-Stream beat is packed from lane 0)
  function automatic [6:0] keepcount(input [KEEP_W-1:0] k);
    keepcount = 7'd0;
    for (int i = 0; i < KEEP_W; i++) keepcount = keepcount + {6'd0, k[i]};
  endfunction

  // lanes 0..n-1 set (n = 0..64)
  function automatic [KEEP_W-1:0] keepmask(input [6:0] n);
    for (int i = 0; i < KEEP_W; i++) keepmask[i] = (i[6:0] < n);
  endfunction

  // ---- FSM ------------------------------------------------------------------
  typedef enum logic [2:0] { S_IDLE, S_HDR, S_PAY, S_FLUSH, S_DROP } state_e;
  state_e state;

  logic [DATA_W-1:0] d0;        // captured beat 0 (header + outer)
  logic [DATA_W-1:0] dprev;     // previous payload beat (for realign)
  logic [31:0]       rem;       // payload bytes still to emit

  // ---- truncated-frame detection --------------------------------------------
  // The descriptor goes to the DMA at beat 1, before the frame's end is seen.
  // Count the frame's real bytes (TKEEP on the TLAST beat); if an accepted
  // frame ends before 74 + length bytes, emit what there is, then end the frame
  // with frame_abort (the DMA skips the commit: no ACK) and pulse trunc_err.
  logic [32:0]       fbytes;    // frame bytes received so far
  logic [31:0]       len_q;     // ses.length of the accepted packet
  logic              short_q;   // its frame ended short (set at TLAST)
  logic              acc_q;     // the frame in progress was accepted

  logic rx_hs;
  assign rx_hs = s_axis_rx_tvalid & s_axis_rx_tready;

  assign busy     = (state != S_IDLE);

  logic [6:0]  beat_bytes;      // bytes this input beat carries
  logic [32:0] fbytes_now;      // frame bytes including this beat
  logic        short_hdr, short_pay;
  assign beat_bytes = s_axis_rx_tlast ? keepcount(s_axis_rx_tkeep) : 7'd64;
  assign fbytes_now = fbytes + {26'd0, beat_bytes};

  // ---- header window + decode (valid in S_HDR, beat 1 live on the bus) ------
  logic [WIN_W-1:0] win;
  assign win = {s_axis_rx_tdata[47:0], d0};

  logic [15:0] ethertype, ip_totlen, udp_dport, h_psn, h_msgid;
  logic [7:0]  ip_proto, pds_ctl, ses_opc;
  logic [31:0] h_rkey, h_len;
  logic [63:0] h_offset;

  assign ethertype = be16(win, OFF_ETHERTYPE);
  assign ip_totlen = be16(win, OFF_IP_TOTLEN);
  assign ip_proto  = win[8*OFF_IP_PROTO +: 8];
  assign udp_dport = be16(win, OFF_UDP_DPORT);
  assign pds_ctl   = win[8*OFF_PDS_CTL +: 8];
  assign ses_opc   = win[8*OFF_SES_OPC +: 8];
  assign h_psn     = be16(win, OFF_PDS_PSN);
  assign h_msgid   = be16(win, OFF_SES_MSGID);
  assign h_rkey    = be32(win, OFF_SES_RKEY);
  assign h_offset  = be64(win, OFF_SES_OFFS);
  assign h_len     = be32(win, OFF_SES_LEN);

  logic        format_ok, len_ok, rkey_ok, bounds_ok, accept;
  logic [64:0] bounds_end;      // 65 bits: offset + length must not wrap
  logic [63:0] target_addr;

  // The descriptor goes to the DMA at beat 1, before the frame's real size is
  // known, so the two length claims must agree (33-bit sum: a huge ses.length
  // cannot wrap into a match). A frame the MAC truncates below its own IPv4
  // length is not caught here; see docs/PLAN.md, open points.
  assign len_ok    = ({17'd0, ip_totlen} == ({1'b0, h_len} + {17'd0, IP_TOTLEN_OVERHEAD}));

  assign format_ok = (ethertype == ETHERTYPE_IPV4)
                   & len_ok
                   & (ip_proto  == IP_PROTO_UDP)
                   & (udp_dport == UET_UDP_PORT)
                   & (pds_ctl[7:4] == PDS_TYPE_RUD_REQ)
                   & (pds_ctl[3:0] == PDS_NEXTHDR_SES)
                   & (ses_opc   == UET_OP_RDMA_WRITE);
  assign rkey_ok     = (h_rkey == cfg_mr_rkey);
  assign bounds_end  = {1'b0, h_offset} + {33'd0, h_len};
  assign bounds_ok   = (bounds_end <= {33'd0, cfg_mr_len});
  assign target_addr = cfg_mr_base + h_offset;
  assign accept      = format_ok & rkey_ok & bounds_ok;
  // frame too short for its header (decided on its TLAST beat), 33-bit sums
  assign short_hdr   = fbytes_now < ({1'b0, h_len} + 33'd74);
  assign short_pay   = fbytes_now < ({1'b0, len_q} + 33'd74);

  // beat-1 acceptance strobe
  logic hdr_beat;
  assign hdr_beat   = (state == S_HDR) & rx_hs;
  assign rx_pkt_inc = hdr_beat & accept;
  assign rkey_err   = hdr_beat & format_ok & ~rkey_ok;
  assign bounds_err = hdr_beat & format_ok & rkey_ok & ~bounds_ok;

  assign m_desc_valid = rx_pkt_inc;
  assign m_desc.addr   = target_addr;
  assign m_desc.length = h_len;
  assign m_desc.psn    = h_psn;
  assign m_desc.msg_id = h_msgid;
  assign m_outer       = d0[8*OUTER_LEN-1:0];

  // ---- payload output -------------------------------------------------------
  // Realigned beat = { current[8*PL_SHIFT-1:0], dprev[DATA_W-1:8*PL_SHIFT] }.
  logic [DATA_W-1:0] pay_pay;   // from current+previous beat (S_PAY)
  logic [DATA_W-1:0] pay_flush; // residual from dprev only (S_FLUSH)
  assign pay_pay   = {s_axis_rx_tdata[8*PL_SHIFT-1:0], dprev[DATA_W-1:8*PL_SHIFT]};
  assign pay_flush = {{(8*PL_SHIFT){1'b0}},            dprev[DATA_W-1:8*PL_SHIFT]};

  logic [6:0] this_bytes;
  assign this_bytes = (rem >= 32'd64) ? 7'd64 : rem[6:0];

  always_comb begin
    m_pl_tvalid = 1'b0;
    m_pl_tdata  = pay_pay;
    m_pl_tkeep  = keepmask(this_bytes);
    m_pl_tlast  = (rem <= 32'd64);
    unique case (state)
      S_PAY: begin
        m_pl_tvalid = s_axis_rx_tvalid;   // one output beat per input beat
        m_pl_tdata  = pay_pay;
      end
      S_FLUSH: begin
        m_pl_tvalid = 1'b1;
        m_pl_tdata  = pay_flush;
      end
      default: ;
    endcase
  end

  logic pl_fire;
  assign pl_fire = m_pl_tvalid & m_pl_tready;

  // ---- end of an accepted frame --------------------------------------------
  //   header beat with TLAST, zero length       -> ends whole
  //   last payload beat with TLAST              -> ends whole or short
  //   flush beat                                -> ends whole or short (short_q)
  //   TLAST while dropping an accepted frame's tail -> ends whole
  // (a non-zero-length frame whose header beat has TLAST goes to S_FLUSH)
  logic end_hdr, end_pay, end_flush, end_drop;
  assign end_hdr   = hdr_beat & accept & (h_len == 32'd0) & s_axis_rx_tlast;
  assign end_pay   = (state == S_PAY) & pl_fire & (rem <= 32'd64) & s_axis_rx_tlast;
  assign end_flush = (state == S_FLUSH) & pl_fire;
  assign end_drop  = (state == S_DROP) & rx_hs & s_axis_rx_tlast & acc_q;
  assign frame_end   = end_hdr | end_pay | end_flush | end_drop;
  assign frame_abort = (end_pay & short_pay) | (end_flush & short_q);
  assign trunc_err   = frame_abort;
  // (bytes 44..45 lie in beat 0, which d0 holds until the next frame's first
  // beat, so the header decode still has it at the frame's end)
  assign frame_psn   = h_psn;

  // ---- tready ---------------------------------------------------------------
  always_comb begin
    unique case (state)
      S_IDLE:  s_axis_rx_tready = enable;
      S_HDR:   s_axis_rx_tready = desc_ready;   // the descriptor goes out now
      S_PAY:   s_axis_rx_tready = m_pl_tready;  // consume one input per output
      S_DROP:  s_axis_rx_tready = 1'b1;
      default: s_axis_rx_tready = 1'b0;         // S_FLUSH: no input
    endcase
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      state  <= S_IDLE;
      d0     <= '0;
      dprev  <= '0;
      rem    <= '0;
      fbytes  <= '0;
      len_q   <= '0;
      short_q <= 1'b0;
      acc_q   <= 1'b0;
    end else begin
      if (rx_hs) fbytes <= (state == S_IDLE) ? {26'd0, beat_bytes} : fbytes_now;
      unique case (state)
        S_IDLE: begin
          if (rx_hs) begin
            d0 <= s_axis_rx_tdata;
            state <= s_axis_rx_tlast ? S_IDLE : S_HDR;   // runt -> drop
          end
        end

        S_HDR: begin
          if (rx_hs) begin
            dprev  <= s_axis_rx_tdata;      // beat 1 is first payload carrier
            rem    <= h_len;
            len_q  <= h_len;
            short_q <= s_axis_rx_tlast & short_hdr;
            acc_q   <= accept;
            if (!accept) begin
              state <= s_axis_rx_tlast ? S_IDLE : S_DROP;
            end else if (h_len == 32'd0) begin
              state <= s_axis_rx_tlast ? S_IDLE : S_DROP;
            end else if (s_axis_rx_tlast) begin
              state <= S_FLUSH;             // payload wholly within beat 1
            end else begin
              state <= S_PAY;
            end
          end
        end

        S_PAY: begin
          if (pl_fire) begin
            dprev <= s_axis_rx_tdata;
            rem   <= rem - {25'd0, this_bytes};
            if (rem <= 32'd64) begin
              // last payload beat emitted this cycle
              state <= !s_axis_rx_tlast ? S_DROP : S_IDLE;
            end else if (s_axis_rx_tlast) begin
              state   <= S_FLUSH;           // input ended, residual in dprev
              short_q <= short_pay;
            end
          end
        end

        S_FLUSH: begin
          if (pl_fire)
            state <= S_IDLE;
        end

        S_DROP: begin
          if (rx_hs && s_axis_rx_tlast)
            state <= S_IDLE;
        end

        default: state <= S_IDLE;
      endcase
    end
  end

  // ---- silence unused header/keep bits --------------------------------------
  logic _unused;
  assign _unused = &{1'b0, win, s_axis_rx_tkeep, dprev};

`ifdef FORMAL
  // DMA contract (uet_axi_dma_wr): every descriptor's length <= MAX_PAYLOAD.
  // Follows from len_ok (16-bit IPv4 total length == 60 + length). Proved with
  // the length unconstrained in job uet_rx_parser_len.
  always @(*) if (rst_n && m_desc_valid) assert (m_desc.length <= MAX_PAYLOAD);
`ifdef FV_RX_LENONLY
  // the bound is tight: a descriptor of exactly MAX_PAYLOAD is reachable
  always @(*) if (rst_n) cover (m_desc_valid && m_desc.length == MAX_PAYLOAD);
`else
  // framing, accept / status, descriptor and payload properties; see the file
  `include "uet_rx_parser_props.svh"
`endif
`endif

endmodule
