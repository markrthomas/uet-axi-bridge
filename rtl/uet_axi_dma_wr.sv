// =============================================================================
// uet_axi_dma_wr.sv — AXI4-MM write engine (AW/W/B), up to MAX_OUT bursts in
// flight.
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
// Outstanding bursts (MAX_OUT, >= 1): the issue side (AW / W) does not wait
// for B. After a burst's last W beat it goes straight to the packet's next
// burst, or back to idle for the next descriptor, as long as fewer than
// MAX_OUT bursts are awaiting their B. Each burst leaves a completion entry
// {final burst of its packet, aborted, psn}; B responses
// (in order: one AXI ID) pop them, and a final, non-aborted entry commits its
// PSN. So commits stay in descriptor order, each after its packet's last B.
// A non-final burst's entry goes in at its last W beat. The final burst's
// entry waits (S_FIN) until the parser closes the frame (frame_open low) or
// aborts it: a truncated frame can deliver every payload beat (the last one
// short) and only turns out short at its RX TLAST, after the DMA has written
// it. BREADY stays low while the queue is empty, so the final B can't
// overtake its entry.
// A zero-length packet has no burst: it waits for the bursts in flight to
// complete, then commits. issue_busy = the issue side holds a descriptor
// (the parser admits the next packet when it drops); busy = anything in
// flight, issue side or completion (CSR STATUS.ACTIVE). MAX_OUT = 1 is the
// classic single-outstanding engine (next AW only after the previous B).
//
// Contract: s_desc.length <= MAX_PAYLOAD (65475 B, uet_pkg). The parser only
// emits such descriptors (its IPv4 total-length check; proved in
// dv/formal, uet_rx_parser_len), and the beat / burst counters are sized for
// it: 11-bit beat counters (<= 1025 beats), 7-bit burst counters (<= 64).
// s_desc.length[31:16] is ignored.
//
// Research/DV model, NOT a compliant AXI implementation.
// =============================================================================
`include "uet_pkg.sv"

module uet_axi_dma_wr
  import uet_pkg::*;
#(
    parameter int MAX_OUT = 4           // bursts in flight (AW sent, B not yet)
) (
    input  logic              clk,
    input  logic              rst_n,

    // ---- descriptor in (1-cycle strobe) ------------------------------------
    input  wr_desc_t          s_desc,
    input  logic              s_desc_valid,     // accepted when !issue_busy
    output logic              issue_busy,       // descriptor in the issue side
    output logic              busy,             // issue side or a B outstanding

    // ---- byte-0-aligned payload AXI4-Stream slave --------------------------
    input  logic [DATA_W-1:0] s_pl_tdata,
    input  logic [KEEP_W-1:0] s_pl_tkeep,
    input  logic              s_pl_tvalid,
    output logic              s_pl_tready,
    input  logic              s_pl_tlast,
    // level from the parser once a frame turned out shorter than its header
    // said; held until the issue side is idle. No payload follows it.
    input  logic              pl_abort,
    // the parser is still inside the current frame (its busy); see S_FIN
    input  logic              frame_open,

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

  // S_FIN: final burst written, waiting for the frame to close or abort
  // S_Z:   zero-length packet waiting for the bursts in flight to complete
  typedef enum logic [2:0] { S_IDLE, S_AW, S_W, S_FIN, S_Z, S_DONE } state_e;
  state_e state;

  logic [ADDR_W-1:0] addr_q, alignbase;
  logic [15:0]       len_q;                 // <= MAX_PAYLOAD (65475)
  logic [15:0]       psn_q;
  logic [5:0]        lane_start;
  logic [10:0]       total_beats, pl_beats, g;   // <= 1025 beats
  logic [6:0]        burst_rem;             // beats left in current burst (<= 64)

  logic [DATA_W-1:0] plp;                   // previous payload beat (pl[g-1])

  // ---- abort (truncated frame) ------------------------------------------------
  // Payload beats that will never come are sent as zero-strobe W beats, so the
  // burst in progress completes legally (a beat already presented keeps its
  // strobes: zero-fill applies only to beats waiting for payload, which are not
  // presented). After the next B no further burst is issued and the commit is
  // skipped: no ACK, so the sender retransmits. Bytes already written stay.
  // (With bursts outstanding: the burst in progress completes zero-filled and
  // carries the packet's final, aborted completion entry; an abort before the
  // next burst's AW issues no burst at all, so no final entry, no commit.)
  logic abort_q, ab, zfill;
  assign ab    = abort_q | pl_abort;
  assign zfill = (state == S_W) & ab & (g < pl_beats);

  // ---- outstanding bursts and the in-order completion queue -----------------
  localparam int                OUT_W   = $clog2(MAX_OUT + 1);
  localparam logic [OUT_W-1:0]  OUT_MAX = MAX_OUT[OUT_W-1:0];
  localparam int                EW      = 18;     // {final, aborted, psn}
  logic [OUT_W-1:0]      ocnt;       // AW accepted, B not yet
  logic [OUT_W-1:0]      ccnt;       // completion entries (bursts past WLAST)
  logic [MAX_OUT*EW-1:0] cq;         // completion FIFO, head at [EW-1:0]
  logic                  aw_hold;    // AWVALID raised and not yet accepted
  logic                  commit_q;   // final B popped: commit next cycle
  logic [15:0]           commit_psn_q;

  assign issue_busy  = (state != S_IDLE);
  assign busy        = issue_busy | (ocnt != '0) | commit_q;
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
  always_comb begin
    m_axi_awaddr  = (g == 11'd0) ? addr_q : burst_start_addr;
    m_axi_awlen   = {1'b0, burst_beats} - 8'd1;
    // a free slot, and no abort before the AW went up (once up it is held)
    m_axi_awvalid = (state == S_AW) & (aw_hold | ((ocnt != OUT_MAX) & ~ab));

    // zero-fill beats carry no strobes and no data: the payload bus is not
    // held while TVALID is low, so W must not follow it (AXI W stability)
    m_axi_wdata   = zfill ? '0 : beat_data;
    m_axi_wstrb   = zfill ? '0 : lanemask(lo_i, hi_i);
    m_axi_wlast   = (burst_rem == 7'd1);
    m_axi_wvalid  = (state == S_W) & ((g < pl_beats) ? (s_pl_tvalid | ab) : 1'b1);
    s_pl_tready   = (state == S_W) & (g < pl_beats) & m_axi_wready & ~ab;

    m_axi_bready  = (ccnt != '0);

    // a final B (registered), or a zero-length packet once nothing is in
    // flight: never both in one cycle (S_Z leaves only with ccnt == 0 and no
    // commit pending)
    commit_valid  = commit_q | ((state == S_DONE) & ~ab);
    commit_psn    = commit_q ? commit_psn_q : psn_q;
  end

  logic w_fire, aw_fire, b_fire, last_w, pkt_end, fin_push, c_push;
  assign w_fire  = m_axi_wvalid & m_axi_wready;
  assign aw_fire = m_axi_awvalid & m_axi_awready;
  assign b_fire  = m_axi_bvalid & m_axi_bready;
  assign last_w  = w_fire & (burst_rem == 7'd1);
  // at a burst's last W beat: is it the packet's final burst?
  assign pkt_end = ab | ({1'b0, g} + 12'd1 >= {1'b0, total_beats});
  // the final burst's entry, once the frame is known whole or aborted
  assign fin_push = (state == S_FIN) & (ab | ~frame_open);
  assign c_push   = (last_w & ~pkt_end) | fin_push;

  logic [EW-1:0]         c_head, c_new;
  logic [MAX_OUT*EW-1:0] cq_n;
  logic [OUT_W-1:0]      ccnt_n;
  assign c_head = cq[EW-1:0];
  assign c_new  = {fin_push, fin_push & ab, psn_q};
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
      state       <= S_IDLE;
      addr_q      <= '0;
      alignbase   <= '0;
      len_q       <= '0;
      psn_q       <= '0;
      lane_start  <= '0;
      total_beats <= '0;
      pl_beats    <= '0;
      g           <= '0;
      burst_rem   <= '0;
      plp         <= '0;
      abort_q     <= 1'b0;
      aw_hold     <= 1'b0;
      ocnt        <= '0;
      ccnt        <= '0;
      cq          <= '0;
      commit_q    <= 1'b0;
      commit_psn_q <= '0;
    end else begin
      if (state != S_IDLE && pl_abort) abort_q <= 1'b1;
      // completion side: runs alongside the issue side
      cq   <= cq_n;
      ccnt <= ccnt_n;
      if (aw_fire && !b_fire)      ocnt <= ocnt + 1'b1;
      else if (b_fire && !aw_fire) ocnt <= ocnt - 1'b1;
      commit_q     <= b_fire & c_head[EW-1] & ~c_head[EW-2];
      commit_psn_q <= c_head[15:0];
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
            abort_q     <= 1'b0;
            state       <= (s_desc.length[15:0] == 16'd0) ? S_Z : S_AW;
          end
        end

        S_AW: begin
          if (aw_fire) begin
            burst_rem <= burst_beats;
            aw_hold   <= 1'b0;
            state     <= S_W;
          end else if (m_axi_awvalid) begin
            aw_hold   <= 1'b1;
          end else if (ab) begin
            state     <= S_IDLE;   // aborted before this burst: issue no more
          end
        end

        S_W: begin
          if (w_fire) begin
            if (g < pl_beats && !ab)
              plp <= s_pl_tdata;
            g         <= g + 11'd1;
            burst_rem <= burst_rem - 7'd1;
            if (burst_rem == 7'd1)
              state <= pkt_end ? S_FIN : S_AW;
          end
        end

        S_FIN: begin
          if (fin_push) state <= S_IDLE;
        end

        S_Z: begin
          if (ocnt == '0 && ccnt == '0 && !commit_q)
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
