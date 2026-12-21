// =============================================================================
// uet_axi_dma_wr.sv — AXI4-MM write engine (AW/W/B), single-outstanding.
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
(
    input  logic              clk,
    input  logic              rst_n,

    // ---- descriptor in (1-cycle strobe) ------------------------------------
    input  wr_desc_t          s_desc,
    input  logic              s_desc_valid,
    output logic              busy,

    // ---- byte-0-aligned payload AXI4-Stream slave --------------------------
    input  logic [DATA_W-1:0] s_pl_tdata,
    input  logic [KEEP_W-1:0] s_pl_tkeep,
    input  logic              s_pl_tvalid,
    output logic              s_pl_tready,
    input  logic              s_pl_tlast,
    // level from the parser once a frame turned out shorter than its header
    // said; held until this engine is idle. No payload follows it.
    input  logic              pl_abort,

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

  typedef enum logic [2:0] { S_IDLE, S_AW, S_W, S_B, S_DONE } state_e;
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
  logic abort_q, ab, zfill;
  assign ab    = abort_q | pl_abort;
  assign zfill = (state == S_W) & ab & (g < pl_beats);

  assign busy        = (state != S_IDLE);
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
    m_axi_awvalid = (state == S_AW);

    // zero-fill beats carry no strobes and no data: the payload bus is not
    // held while TVALID is low, so W must not follow it (AXI W stability)
    m_axi_wdata   = zfill ? '0 : beat_data;
    m_axi_wstrb   = zfill ? '0 : lanemask(lo_i, hi_i);
    m_axi_wlast   = (burst_rem == 7'd1);
    m_axi_wvalid  = (state == S_W) & ((g < pl_beats) ? (s_pl_tvalid | ab) : 1'b1);
    s_pl_tready   = (state == S_W) & (g < pl_beats) & m_axi_wready & ~ab;

    m_axi_bready  = (state == S_B);

    commit_valid  = (state == S_DONE) & ~ab;
    commit_psn    = psn_q;
  end

  logic w_fire;
  assign w_fire = m_axi_wvalid & m_axi_wready;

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
    end else begin
      if (state != S_IDLE && pl_abort) abort_q <= 1'b1;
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
            state       <= (s_desc.length[15:0] == 16'd0) ? S_DONE : S_AW;
          end
        end

        S_AW: begin
          if (m_axi_awready) begin
            burst_rem <= burst_beats;
            state     <= S_W;
          end
        end

        S_W: begin
          if (w_fire) begin
            if (g < pl_beats && !ab)
              plp <= s_pl_tdata;
            g         <= g + 11'd1;
            burst_rem <= burst_rem - 7'd1;
            if (burst_rem == 7'd1)
              state <= S_B;
          end
        end

        S_B: begin
          if (m_axi_bvalid)
            state <= (ab || g >= total_beats) ? S_DONE : S_AW;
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
