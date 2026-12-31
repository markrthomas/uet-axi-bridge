// =============================================================================
// uet_axi_dma_wr.sv — AXI4-MM write engine (AW/W/B), pipelined: up to MAX_OUT
// bursts in flight, AW and W of a burst together, packets back to back.
//
// Takes a write descriptor {addr, length, psn} and a byte-0-aligned payload
// AXI4-Stream and writes payload byte i to memory address addr+i over a 512-bit
// AXI4 INCR master (awsize = 64 B). Handles:
//   * unaligned addr: byte-lane placement via a per-packet constant left shift
//     of `addr[5:0]` bytes, with wstrb masking the lead/tail lanes;
//   * 4 KB boundary rule: the burst is split so no INCR burst crosses a 4 KB
//     boundary;
//   * a tail "flush" beat when the lane shift pushes payload past the last
//     byte-0-aligned beat.
// On the final B response it pulses commit_{valid,psn} for the PSN scoreboard.
//
// Pipelining:
//   * A burst starts (S_AW) once fewer than MAX_OUT bursts await their B: in
//     that cycle AWVALID rises and the burst's first W beat is presented with
//     it. AW and W then handshake independently (S_W; AWVALID held until
//     accepted, W beats as payload and WREADY allow), so W may complete before
//     AW (AXI4 permits it; the slave must accept write data before its
//     address). The next burst starts once both are done.
//   * Each burst leaves a completion entry {final burst of its packet,
//     aborted, psn}; B responses (in order: one AXI ID) pop them, and a final,
//     non-aborted entry commits its PSN, so commits keep descriptor order,
//     each after its packet's last B. BREADY is high only while an entry is
//     queued, so a B can't overtake its entry.
//   * Packets back to back: desc_ready (issue side idle) lets the parser's
//     header beat through, so the next frame's header overlaps the end of
//     this packet. The parser reports each accepted frame's end
//     (frame_end, frame_abort); the engine keeps that one end token until its
//     packet is done.
//   * The final burst's entry waits (S_FIN) for the frame's end token: a
//     truncated frame can deliver every payload beat (the last one short) and
//     only turn out short at its RX TLAST, after the engine wrote it.
//   * A zero-length packet has no burst: it waits for the bursts in flight to
//     complete and for its end token, then commits (keeps commit order).
//   busy = anything in flight (CSR STATUS.ACTIVE). MAX_OUT = 1 keeps one burst
//   in flight (next AW only after the previous B).
//
// Abort (a truncated frame; the end token says so): payload beats that will
// never come are sent as zero-strobe, zero-data W beats, so the burst in
// progress completes legally (a beat already presented keeps its strobes), and
// it carries the packet's final, aborted entry. Before the next burst starts,
// no further burst is issued, so there is no final entry. Either way no
// commit: no ACK, so the sender retransmits. Bytes already written stay.
//
// Contract: s_desc.length <= MAX_PAYLOAD (65475 B, uet_pkg). The parser only
// emits such descriptors (its IPv4 total-length check; proved in
// dv/formal, uet_rx_parser_len), and the beat / burst counters are sized for
// it: 11-bit beat counters (<= 1025 beats), 7-bit burst counters (<= 64).
// s_desc.length[31:16] is ignored. frame_end comes once per descriptor, no
// earlier than the cycle the descriptor is taken, and never for a packet the
// engine is not working on (the parser can't end the next frame before this
// packet's payload is consumed or, for a zero-length packet, before its
// descriptor is taken).
//
// Research/DV model, NOT a compliant AXI implementation.
// =============================================================================
`include "uet_pkg.sv"

module uet_axi_dma_wr
  import uet_pkg::*;
#(
    parameter int MAX_OUT = 8           // bursts in flight (AW sent, B not yet)
) (
    input  logic              clk,
    input  logic              rst_n,

    // ---- descriptor in (1-cycle strobe, taken while desc_ready) ------------
    input  wr_desc_t          s_desc,
    input  logic              s_desc_valid,
    output logic              desc_ready,       // issue side idle
    output logic              busy,             // issue side or a B outstanding

    // ---- byte-0-aligned payload AXI4-Stream slave --------------------------
    input  logic [DATA_W-1:0] s_pl_tdata,
    input  logic [KEEP_W-1:0] s_pl_tkeep,
    input  logic              s_pl_tvalid,
    output logic              s_pl_tready,
    input  logic              s_pl_tlast,
    // the parser ended this packet's frame (pulse), short of its length if
    // frame_abort; no payload follows an abort
    input  logic              frame_end,
    input  logic              frame_abort,

    // ---- AXI4-MM write master ----------------------------------------------
    output logic [ADDR_W-1:0] m_axi_awaddr,
    output logic [7:0]        m_axi_awlen,
    output logic [2:0]        m_axi_awsize,
    output logic [1:0]        m_axi_awburst,
    output logic              m_axi_awvalid,
    input  logic              m_axi_awready,
    output logic [DATA_W-1:0] m_axi_wdata,
    output logic [KEEP_W-1:0] m_axi_wstrb,
    output logic              m_axi_wlast,
    output logic              m_axi_wvalid,
    input  logic              m_axi_wready,
    input  logic [1:0]        m_axi_bresp,
    input  logic              m_axi_bvalid,
    output logic              m_axi_bready,

    // ---- completion ---------------------------------------------------------
    output logic              commit_valid,
    output logic [15:0]       commit_psn
);

  // lanes lo..hi set (Verilog-2005 function form: read by Yosys for formal)
  function automatic [KEEP_W-1:0] lanemask(input [5:0] lo, input [5:0] hi);
    for (int i = 0; i < KEEP_W; i++)
      lanemask[i] = (i[5:0] >= lo) && (i[5:0] <= hi);
  endfunction

  // S_AW:  start the next burst (AW + its first W) once a slot is free
  // S_W:   burst open: AW pending and/or W beats left
  // S_FIN: final burst done, waiting for the frame's end token
  // S_Z:   zero-length packet waiting for the bursts in flight + its token
  typedef enum logic [2:0] { S_IDLE, S_AW, S_W, S_FIN, S_Z, S_DONE } state_e;
  state_e state;

  logic [ADDR_W-1:0] addr_q, alignbase;
  logic [15:0]       len_q;                 // <= MAX_PAYLOAD (65475)
  logic [15:0]       psn_q;
  logic [5:0]        lane_start;
  logic [10:0]       total_beats, pl_beats, g;   // <= 1025 beats
  logic [6:0]        burst_rem;             // W beats left in the open burst (<= 64)
  logic              aw_pend;               // open burst's AW not yet accepted
  logic [ADDR_W-1:0] aw_addr_q;             // its AWADDR / AWLEN, latched at the
  logic [7:0]        aw_len_q;              // start (W beats move g meanwhile)

  logic [DATA_W-1:0] plp;                   // previous payload beat (pl[g-1])

  // ---- end token (this packet's frame end), abort -----------------------------
  logic tok_v, tok_a, tok_pop;
  logic ab, zfill;
  assign ab    = tok_v & tok_a;
  // zero-fill: the open burst's beats still waiting for payload, once aborted
  assign zfill = (state == S_W) & ab & (g < pl_beats) & (burst_rem != 7'd0);

  // ---- outstanding bursts and the in-order completion queue -----------------
  localparam int                OUT_W   = $clog2(MAX_OUT + 1);
  localparam logic [OUT_W-1:0]  OUT_MAX = MAX_OUT[OUT_W-1:0];
  localparam int                EW      = 18;     // {final, aborted, psn}
  logic [OUT_W-1:0]      ocnt;       // AW accepted, B not yet
  logic [OUT_W-1:0]      ccnt;       // completion entries
  logic [MAX_OUT*EW-1:0] cq;         // completion FIFO, head at [EW-1:0]
  logic                  commit_q;   // final B popped: commit next cycle
  logic [15:0]           commit_psn_q;

  assign desc_ready    = (state == S_IDLE);
  assign busy          = (state != S_IDLE) | (ocnt != '0) | commit_q;
  assign m_axi_awsize  = AXSIZE_64B;
  assign m_axi_awburst = AXBURST_INCR;

  // ---- per-beat (g) geometry (combinational) --------------------------------
  // 17 bits hold every value: end_pos <= 63 + 65475, g_byte <= 64 * 1025
  logic [16:0] end_pos;                     // lane_start + len (shifted span)
  logic [16:0] g_byte;                      // 64 * g
  logic [16:0] hi_raw;
  logic [5:0]  lo_i, hi_i;               // first / last strobed lane of beat g
  logic [DATA_W-1:0] beat_data, pl_cur;

  assign end_pos = {11'd0, lane_start} + {1'b0, len_q};
  assign g_byte  = {g, 6'b0};
  assign hi_raw  = end_pos - 17'd1 - g_byte;

  always_comb begin
    lo_i = (g == 11'd0) ? lane_start : 6'd0;
    hi_i = (hi_raw >= 17'd63) ? 6'd63 : hi_raw[5:0];
  end

  assign pl_cur    = (g < pl_beats) ? s_pl_tdata : '0;
  // left-shift current payload beat by lane_start bytes; OR in the carry-over
  // high bytes of the previous beat. (shift by 512 => 0, covers lane_start==0.)
  // (bit shift amounts are byte counts * 8, written as concatenations so no
  // multiplier is inferred: shift-by-512 when lane_start == 0 gives 0)
  assign beat_data = (pl_cur << {lane_start, 3'b000})
                   | (plp    >> {7'd64 - {1'b0, lane_start}, 3'b000});

  // ---- burst (AW) sizing (combinational) ------------------------------------
  logic [63:0] burst_start_addr;
  logic [5:0]  off4k6;
  logic [10:0] beats_rem;
  logic [6:0]  beats_to_4k, beats_left, burst_beats;   // each <= 64

  assign burst_start_addr = alignbase + {47'd0, g_byte};
  assign off4k6      = burst_start_addr[11:6];          // 64-aligned 4K offset
  assign beats_to_4k = 7'd64 - {1'b0, off4k6};          // (4096-off4k)/64
  assign beats_rem   = total_beats - g;
  assign beats_left  = (beats_rem > 11'd64) ? 7'd64 : beats_rem[6:0];
  assign burst_beats = (beats_to_4k < beats_left) ? beats_to_4k : beats_left;

  // ---- AW / W / B drive -----------------------------------------------------
  // a burst starts this cycle: a free slot, not aborted
  logic start, in_w;
  assign start = (state == S_AW) & (ocnt != OUT_MAX) & ~ab;
  // W beats are offered in the start cycle and while the open burst has some left
  assign in_w  = start | ((state == S_W) & (burst_rem != 7'd0));

  logic [ADDR_W-1:0] aw_addr_new;
  logic [7:0]        aw_len_new;
  assign aw_addr_new = (g == 11'd0) ? addr_q : burst_start_addr;
  assign aw_len_new  = {1'b0, burst_beats} - 8'd1;

  always_comb begin
    // computed at the start; held from the latch while AWVALID waits
    m_axi_awaddr  = start ? aw_addr_new : aw_addr_q;
    m_axi_awlen   = start ? aw_len_new  : aw_len_q;
    m_axi_awvalid = start | ((state == S_W) & aw_pend);

    // zero-fill beats carry no strobes and no data: the payload bus is not
    // held while TVALID is low, so W must not follow it (AXI W stability)
    m_axi_wdata   = zfill ? '0 : beat_data;
    m_axi_wstrb   = zfill ? '0 : lanemask(lo_i, hi_i);
    m_axi_wlast   = start ? (burst_beats == 7'd1) : (burst_rem == 7'd1);
    m_axi_wvalid  = in_w & ((g < pl_beats) ? (s_pl_tvalid | ab) : 1'b1);
    s_pl_tready   = in_w & (g < pl_beats) & m_axi_wready & ~ab;

    m_axi_bready  = (ccnt != '0);

    // a final B (registered), or a zero-length packet once nothing is in
    // flight: never both in one cycle (S_Z leaves only with ccnt == 0 and no
    // commit pending)
    commit_valid  = commit_q | ((state == S_DONE) & ~ab);
    commit_psn    = commit_q ? commit_psn_q : psn_q;
  end

  logic w_fire, aw_fire, b_fire, w_last, aw_done, bdone, pkt_end;
  logic [10:0] g_next;
  assign w_fire  = m_axi_wvalid & m_axi_wready;
  assign aw_fire = m_axi_awvalid & m_axi_awready;
  assign b_fire  = m_axi_bvalid & m_axi_bready;
  assign w_last  = w_fire & m_axi_wlast;
  assign g_next  = g + {10'd0, w_fire};
  // the open burst completes this cycle: its AW and its last W both done
  assign aw_done = aw_fire | ((state == S_W) & ~aw_pend);
  assign bdone   = aw_done & (w_last | ((state == S_W) & (burst_rem == 7'd0)));
  // ... and it is the packet's final burst
  assign pkt_end = ab | (g_next >= total_beats);

  // completion entries: a non-final burst's when it completes, the final
  // burst's when its frame has ended (S_FIN, end token present)
  logic          fin_push, c_push;
  logic [EW-1:0] c_head, c_new;
  assign fin_push = (state == S_FIN) & tok_v;
  assign c_push   = (bdone & ~pkt_end & (state == S_AW || state == S_W)) | fin_push;
  assign c_head   = cq[EW-1:0];
  assign c_new    = {fin_push, fin_push & tok_a, psn_q};

  // the end token goes with its packet: final entry queued, abort before a
  // burst started, or a zero-length packet's commit
  assign tok_pop  = fin_push | ((state == S_AW) & ab) | (state == S_DONE);

  logic [MAX_OUT*EW-1:0] cq_n;
  logic [OUT_W-1:0]      ccnt_n;
  always_comb begin
    cq_n   = cq;
    ccnt_n = ccnt;
    if (b_fire) begin
      cq_n   = cq >> EW;
      ccnt_n = ccnt - 1'b1;
    end
    if (c_push) begin
      for (int i = 0; i < MAX_OUT; i++)
        if (i[OUT_W-1:0] == ccnt_n) cq_n[i*EW +: EW] = c_new;
      ccnt_n = ccnt_n + 1'b1;
    end
  end

  // descriptor beat counts, 17-bit sums (no wrap for len <= 65535)
  logic [16:0] tot_sum, plb_sum;
  assign tot_sum = {11'd0, s_desc.addr[5:0]} + {1'b0, s_desc.length[15:0]} + 17'd63;
  assign plb_sum = {1'b0, s_desc.length[15:0]} + 17'd63;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      state        <= S_IDLE;
      addr_q       <= '0;
      alignbase    <= '0;
      len_q        <= '0;
      psn_q        <= '0;
      lane_start   <= '0;
      total_beats  <= '0;
      pl_beats     <= '0;
      g            <= '0;
      burst_rem    <= '0;
      aw_pend      <= 1'b0;
      aw_addr_q    <= '0;
      aw_len_q     <= '0;
      plp          <= '0;
      tok_v        <= 1'b0;
      tok_a        <= 1'b0;
      ocnt         <= '0;
      ccnt         <= '0;
      cq           <= '0;
      commit_q     <= 1'b0;
      commit_psn_q <= '0;
    end else begin
      // end token: one per packet, set by the parser, cleared with its packet
      if (frame_end) begin
        tok_v <= 1'b1;
        tok_a <= frame_abort;
      end else if (tok_pop) begin
        tok_v <= 1'b0;
        tok_a <= 1'b0;
      end
      // completion side: runs alongside the issue side
      cq   <= cq_n;
      ccnt <= ccnt_n;
      if (aw_fire && !b_fire)      ocnt <= ocnt + 1'b1;
      else if (b_fire && !aw_fire) ocnt <= ocnt - 1'b1;
      commit_q     <= b_fire & c_head[EW-1] & ~c_head[EW-2];
      commit_psn_q <= c_head[15:0];

      if (w_fire) begin
        if (g < pl_beats && !ab) plp <= s_pl_tdata;
        g <= g_next;
      end

      unique case (state)
        S_IDLE: begin
          if (s_desc_valid) begin
            addr_q      <= s_desc.addr;
            alignbase   <= {s_desc.addr[ADDR_W-1:6], 6'b0};
            len_q       <= s_desc.length[15:0];
            psn_q       <= s_desc.psn;
            lane_start  <= s_desc.addr[5:0];
            total_beats <= tot_sum[16:6];       // ceil((lane + len) / 64)
            pl_beats    <= plb_sum[16:6];       // ceil(len / 64)
            g           <= '0;
            plp         <= '0;
            state       <= (s_desc.length[15:0] == 16'd0) ? S_Z : S_AW;
          end
        end

        S_AW: begin
          if (start) begin
            burst_rem <= burst_beats - {6'd0, w_fire};
            aw_pend   <= ~aw_fire;
            aw_addr_q <= aw_addr_new;
            aw_len_q  <= aw_len_new;
            if (bdone) state <= pkt_end ? S_FIN : S_AW;   // one-beat burst, both done
            else       state <= S_W;
          end else if (ab) begin
            state <= S_IDLE;     // aborted before this burst: issue no more
          end
        end

        S_W: begin
          if (w_fire)  burst_rem <= burst_rem - 7'd1;
          if (aw_fire) aw_pend   <= 1'b0;
          if (bdone)   state     <= pkt_end ? S_FIN : S_AW;
        end

        S_FIN: begin
          if (fin_push) state <= S_IDLE;
        end

        S_Z: begin
          if (ocnt == '0 && ccnt == '0 && !commit_q && tok_v)
            state <= S_DONE;
        end

        S_DONE: state <= S_IDLE;

        default: state <= S_IDLE;
      endcase
    end
  end

  // ---- silence unused inputs (length is authoritative, not tkeep/tlast) -----
  logic _unused;
  // length[31:16] is zero by contract (length <= MAX_PAYLOAD)
  assign _unused = &{1'b0, s_pl_tkeep, s_pl_tlast, m_axi_bresp, s_desc.msg_id,
                     s_desc.length[31:16], tot_sum[5:0], plb_sum[5:0]};

`ifdef FORMAL
  // AXI4 write-master, packet and data-placement properties; see the file.
  `include "uet_axi_dma_wr_props.svh"
`endif

endmodule
