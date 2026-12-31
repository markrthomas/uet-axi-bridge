// =============================================================================
// sim_main.cpp — Verilator C++ coverage harness for uet_axi_bridge.
//
// Not the primary correctness bench (that is the cocotb bench on Icarus); this
// harness exists to drive the RTL broadly under Verilator --coverage so
// `make coverage` can emit coverage.info (lcov). It hand-rolls the four
// interfaces as tiny per-cycle state machines serviced every clock:
//   * AXI4-Lite master  — CSR config + readback
//   * RX AXI4-Stream     — UET RUD RDMA-Write packet injector
//   * AXI4-MM slave      — byte-addressable host-memory model (+ optional wready
//                          throttle, to reach the DMA backpressure branches)
//   * TX AXI4-Stream sink
// It replays the directed scenarios the cocotb bench covers (sizes, unaligned
// offsets, 4 KB split, bad R_Key, out-of-bounds, zero-length, out-of-order
// delivery, soft reset), a short pseudo-random burst, then the corners the
// later RTL added: live-status CSRs, truncated frames (abort) under AW / W / B /
// TX / RX back-pressure, a high memory region with PSN wrap-around, junk frames,
// and a full 256-PSN window released by one gap fill. Then it writes the
// coverage database. A handful of inline sanity checks guard against the
// harness silently driving a dead DUT.
//
// Research/DV model, NOT a compliant UET or AXI implementation.
// =============================================================================
#include <verilated.h>
#include "Vuet_axi_bridge.h"
#if VM_TRACE
#include <verilated_fst_c.h>   // `make trace`: --trace-fst build (obj_dir_trace/)
#endif

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <vector>
#include <deque>
#include <string>

// ---- CSR offsets (mirror rtl/uet_pkg.sv) ------------------------------------
static const uint16_t CSR_CTRL = 0x00, CSR_STATUS = 0x04, CSR_MR_BASE_LO = 0x08,
                      CSR_MR_BASE_HI = 0x0C, CSR_MR_LEN = 0x10,
                      CSR_MR_RKEY = 0x14, CSR_BASE_PSN = 0x18,
                      CSR_RX_PKT_CNT = 0x1C, CSR_ID = 0x20, CSR_EXP_PSN = 0x24,
                      CSR_COMMIT_CNT = 0x28, CSR_NACK_CNT = 0x2C;
static const uint32_t CTRL_ENABLE = 1u << 0, CTRL_SOFT_RESET = 1u << 1,
                      CTRL_NACK_DIS = 1u << 2;
static const uint8_t  PDS_TYPE_ACK = 0x3, PDS_TYPE_NACK = 0x4;
static const uint8_t  NACK_RKEY = 1, NACK_BOUNDS = 2, NACK_TRUNC = 3, NACK_OOW = 4;
static const uint32_t STS_RKEY_ERR = 1u << 1, STS_BOUNDS_ERR = 1u << 2,
                      STS_TRUNC_ERR = 1u << 3;

static const uint64_t MR_BASE = 0x1'0000'0000ull;
static const uint32_t RKEY = 0xCAFED00Du;

// ===========================================================================
static VerilatedContext* ctx = nullptr;
static Vuet_axi_bridge* dut = nullptr;
#if VM_TRACE
// Trace time is in half-cycles (2 per tick) so both clock edges are visible;
// ctx time stays at one unit per cycle as before.
static VerilatedFstC* tfp = nullptr;
static uint64_t trace_t = 0;
#endif

// Byte-addressable golden/observed host memory written over AXI4-MM.
static std::map<uint64_t, uint8_t> mem;
static int burst_count = 0;
static int ack_count = 0;
static std::vector<uint16_t> ack_cums;
static int fail = 0;
static uint64_t cyc = 0;                 // clock cycles since start
static std::vector<uint64_t> ack_t;      // cycle of each ACK handshake
static int nack_count = 0;               // NACK frames, with their code / PSN
static std::vector<uint8_t>  nack_codes;
static std::vector<uint16_t> nack_psns;

static void check(bool ok, const char* what) {
  if (!ok) { fprintf(stderr, "CHECK FAILED: %s\n", what); fail = 1; }
}

// ---- 512-bit wide helpers ---------------------------------------------------
static void wide_set(VlWide<16>& w, const std::vector<uint8_t>& b, size_t off) {
  for (int i = 0; i < 16; i++) w[i] = 0;
  for (int k = 0; k < 64; k++) {
    size_t idx = off + k;
    if (idx < b.size()) w[k >> 2] |= (uint32_t)b[idx] << (8 * (k & 3));
  }
}
static uint8_t wide_byte(const VlWide<16>& w, int k) {
  return (w[k >> 2] >> (8 * (k & 3))) & 0xFF;
}

// ---- AXI4-MM slave FSM ------------------------------------------------------
struct MemSlave {
  // AXI4 slave with independent channels: every accepted AW is queued (the
  // DMA may keep several bursts in flight), W beats are buffered until their
  // AW is there (AXI4 lets write data come first) and fill the oldest queued
  // burst, and each burst's B is due a set latency after the burst completes
  // (its AW and last W both in), returned in order (one AXI ID).
  struct Burst { uint64_t aligned; uint32_t awlen; };
  struct WBeat { VlWide<16> data; uint64_t strb; bool last; };
  std::deque<Burst> awq;      // accepted AWs, W not finished
  std::deque<WBeat> wq;       // W beats not yet placed (data ahead of its AW)
  std::deque<uint64_t> bq;    // cycle each owed B may be presented
  uint32_t beat = 0;
  bool throttle = false;      // random wready
  bool stall_aw = false;      // random awready + B delay (reaches the DMA wait states)
  uint32_t lfsr = 0xACE1u;
  uint32_t nb = 0;
  int blat = -1;              // >= 0: fixed write-response latency (perf mode)
  bool record = true;         // keep written bytes in `mem` (off in perf mode)
  uint64_t wbeats = 0;        // W beats accepted
  uint64_t w_early = 0;       // W beats accepted before their AW
  size_t max_out = 0;         // most bursts seen in flight (AW accepted, B not)
  uint32_t step() { lfsr = (lfsr >> 1) ^ (-(lfsr & 1u) & 0xB400u); return lfsr; }
  size_t in_flight() const { return awq.size() + bq.size(); }

  void drive() {
    bool awr = true;
    if (stall_aw) awr = step() & 1;
    dut->m_axi_awready = awr;
    bool wr = true;
    if (throttle) wr = step() & 1;
    dut->m_axi_wready = wr;
    bool bv = !bq.empty() && bq.front() <= cyc;
    dut->m_axi_bvalid = bv;
    // the bridge ignores BRESP (documented); cycle it so the port toggles
    dut->m_axi_bresp = bv ? (nb & 3) : 0;   // OKAY/EXOKAY/SLVERR/DECERR
  }
  void sample() {
    if (dut->m_axi_bvalid && dut->m_axi_bready) { bq.pop_front(); nb++; }
    if (dut->m_axi_awvalid && dut->m_axi_awready) {
      uint64_t awaddr = dut->m_axi_awaddr;
      Burst b{awaddr - (awaddr % 64), (uint32_t)dut->m_axi_awlen};
      uint64_t first = b.aligned & ~0xFFFull;
      uint64_t last = (b.aligned + (uint64_t)b.awlen * 64) & ~0xFFFull;
      check(first == last, "AXI burst crosses a 4 KB boundary");
      awq.push_back(b); burst_count++;
    }
    if (dut->m_axi_wvalid && dut->m_axi_wready) {
      WBeat w;
      for (int i = 0; i < 16; i++) w.data[i] = dut->m_axi_wdata[i];
      w.strb = dut->m_axi_wstrb; w.last = dut->m_axi_wlast;
      if (awq.empty()) w_early++;
      wq.push_back(w); wbeats++;
    }
    while (!awq.empty() && !wq.empty()) {
      const Burst& b = awq.front();
      const WBeat& w = wq.front();
      if (record)
        for (int L = 0; L < 64; L++)
          if ((w.strb >> L) & 1) mem[b.aligned + 64 * beat + L] = wide_byte(w.data, L);
      check(w.last == (beat == b.awlen), "wlast on the burst's last beat only");
      bool done = (beat == b.awlen);
      wq.pop_front();
      if (done) {
        uint32_t d = blat >= 0 ? (uint32_t)blat : stall_aw ? (step() & 3) : 0;
        bq.push_back(cyc + 1 + d);
        awq.pop_front(); beat = 0;
      } else beat++;
    }
    check(wq.size() <= 64, "more than a burst of write data ahead of its AW");
    if (in_flight() > max_out) max_out = in_flight();
  }
};

// ---- TX sink ----------------------------------------------------------------
struct TxSink {
  bool throttle = false;
  bool hold = false;          // TREADY low
  uint32_t lfsr = 0x1D2Bu;
  void drive() {
    bool r = !hold;
    if (throttle) { lfsr = (lfsr >> 1) ^ (-(lfsr & 1u) & 0xB400u); r = lfsr & 1; }
    dut->m_axis_tx_tready = r;
  }
  void sample() {
    if (dut->m_axis_tx_tvalid && dut->m_axis_tx_tready) {
      uint8_t type = wide_byte(dut->m_axis_tx_tdata, 42) >> 4;
      uint16_t cum = (wide_byte(dut->m_axis_tx_tdata, 44) << 8) |
                     wide_byte(dut->m_axis_tx_tdata, 45);
      uint16_t npsn = (wide_byte(dut->m_axis_tx_tdata, 46) << 8) |
                      wide_byte(dut->m_axis_tx_tdata, 47);
      uint8_t code = wide_byte(dut->m_axis_tx_tdata, 43);
      if (type == PDS_TYPE_NACK) {
        check(code >= NACK_RKEY && code <= NACK_OOW, "NACK reason code 1..4");
        nack_count++; nack_codes.push_back(code); nack_psns.push_back(npsn);
      } else {
        check(type == PDS_TYPE_ACK && code == 0 && npsn == 0, "ACK frame: type 3, no NACK fields");
        ack_cums.push_back(cum); ack_count++; ack_t.push_back(cyc);
      }
    }
  }
};

// ---- RX stream injector -----------------------------------------------------
struct Beat { std::vector<uint8_t> bytes; size_t off; uint64_t keep; bool last; };
struct RxDriver {
  std::deque<Beat> q;
  bool active = false;
  bool gaps = false;          // random TVALID gaps
  uint32_t lfsr = 0x3A5Fu;
  bool hold = false;          // a presented beat stays presented until taken

  void push_packet(const std::vector<uint8_t>& pkt) {
    size_t n = pkt.size();
    for (size_t i = 0; i < n; i += 64) {
      Beat b; b.bytes = pkt; b.off = i; b.keep = 0;
      size_t chunk = (n - i < 64) ? (n - i) : 64;
      for (size_t j = 0; j < chunk; j++) b.keep |= (1ull << j);
      b.last = (i + 64) >= n;
      q.push_back(b);
    }
  }
  void drive() {
    if (gaps && !hold && !q.empty()) {
      lfsr = (lfsr >> 1) ^ (-(lfsr & 1u) & 0xB400u);
      if (lfsr & 1) { dut->s_axis_rx_tvalid = 0; dut->s_axis_rx_tlast = 0; active = false; return; }
    }
    if (!q.empty()) {
      hold = true;
      const Beat& b = q.front();
      wide_set(dut->s_axis_rx_tdata, b.bytes, b.off);
      dut->s_axis_rx_tkeep = b.keep;
      dut->s_axis_rx_tvalid = 1;
      dut->s_axis_rx_tlast = b.last ? 1 : 0;
      active = true;
    } else {
      dut->s_axis_rx_tvalid = 0;
      dut->s_axis_rx_tlast = 0;
      active = false;
    }
  }
  void sample() {
    if (!q.empty() && dut->s_axis_rx_tvalid && dut->s_axis_rx_tready) { q.pop_front(); hold = false; }
  }
  bool idle() const { return q.empty(); }
};

// ---- AXI4-Lite master FSM ---------------------------------------------------
// The CSR uses registered awready/wready/arready that pulse for one cycle, and
// the write/read only commits on the *next* edge while the master still holds
// the corresponding *valid high. So each phase keeps *valid asserted through the
// fire cycle (W_FIRE / R_FIRE) before deasserting and retiring bvalid / rvalid.
struct AxilMaster {
  enum { IDLE, W_HS, W_FIRE, W_B, W_BR, R_HS, R_FIRE, R_ACK } st = IDLE;
  uint16_t addr = 0; uint32_t wdata = 0, wstrb = 0xF;
  uint32_t rdata = 0; bool rdone = false;

  void start_write(uint16_t a, uint32_t d, uint32_t strb = 0xF) {
    addr = a; wdata = d; wstrb = strb; st = W_HS;
  }
  void start_read(uint16_t a) { addr = a; rdone = false; st = R_HS; }

  void drive() {
    bool aw = (st == W_HS || st == W_FIRE);
    dut->s_axil_awvalid = aw;
    dut->s_axil_wvalid = aw;
    dut->s_axil_awaddr = addr; dut->s_axil_wdata = wdata; dut->s_axil_wstrb = wstrb;
    dut->s_axil_bready = (st == W_BR);               // retire bvalid only here
    dut->s_axil_arvalid = (st == R_HS || st == R_FIRE);
    dut->s_axil_araddr = addr;
    dut->s_axil_rready = (st == R_HS || st == R_FIRE || st == R_ACK);
  }
  void sample() {
    switch (st) {
      case W_HS:                                     // ready pulsed; hold valid
        if (dut->s_axil_awready && dut->s_axil_wready) st = W_FIRE;
        break;
      case W_FIRE: st = W_B; break;                  // wr_fire commits, bvalid set
      case W_B:
        if (dut->s_axil_bvalid) st = W_BR;           // observe bvalid before retiring
        break;
      case W_BR: st = IDLE; break;                   // bready retires bvalid this edge
      case R_HS:
        if (dut->s_axil_arready) st = R_FIRE;        // arready pulsed; hold arvalid
        break;
      case R_FIRE:
        if (dut->s_axil_rvalid) { rdata = dut->s_axil_rdata; rdone = true; st = R_ACK; }
        break;
      case R_ACK:
        if (!dut->s_axil_rvalid) st = IDLE;          // rvalid retired (rready held)
        break;
      default: break;
    }
  }
  bool busy() const { return st != IDLE; }
};

static MemSlave memslv;
static TxSink tx;
static RxDriver rx;
static AxilMaster axil;

static void tick() {
  // 1. every driver/slave presents its outputs for this cycle
  memslv.drive(); tx.drive(); rx.drive(); axil.drive();
  dut->clk = 0; dut->eval();        // settle combinational with current DUT regs
#if VM_TRACE
  tfp->dump(trace_t++);
#endif
  // 2. sample the master-driven (combinational) handshakes + data *this* cycle,
  //    i.e. BEFORE the rising edge advances the DUT to the next beat.
  memslv.sample(); tx.sample(); rx.sample();
  // 3. rising edge: DUT sequential state commits the transfers just observed
  dut->clk = 1; dut->eval();
#if VM_TRACE
  tfp->dump(trace_t++);
#endif
  // 4. the CSR's slave outputs are registered, so sample them after the edge
  axil.sample();
  ctx->timeInc(1);
  cyc++;
}

// blocking helpers (service every interface while waiting)
static void axil_write(uint16_t a, uint32_t d, uint32_t strb = 0xF) {
  axil.start_write(a, d, strb);
  int g = 0;
  while (axil.busy() && g++ < 200) tick();
  check(!axil.busy(), "AXI-Lite write did not complete");
  tick();
}
static uint32_t axil_read(uint16_t a) {
  axil.start_read(a);
  int g = 0;
  while (axil.busy() && g++ < 200) tick();
  check(!axil.busy(), "AXI-Lite read did not complete");
  tick();
  return axil.rdata;
}
static void drain(int max_cycles) {   // run until RX empty + DUT idle
  for (int i = 0; i < max_cycles; i++) {
    tick();
    if (rx.idle()) {
      // give the DMA/scoreboard/framer time to settle after the last beat
      bool quiet = !dut->m_axi_awvalid && !dut->m_axi_wvalid &&
                   !dut->m_axi_bvalid && !dut->m_axis_tx_tvalid;
      if (quiet && i > 8) { for (int k = 0; k < 8; k++) tick(); return; }
    }
  }
}

// ---- UET RUD RDMA-Write packet builder (mirrors bfm.build_uet_write) --------
static std::vector<uint8_t> build_write(uint16_t psn, uint32_t rkey,
                                        uint64_t offset, int length,
                                        bool gen_payload = true,
                                        uint64_t eth_dst = 0, uint64_t eth_src = 0,
                                        uint32_t ip_src = 0, uint32_t ip_dst = 0,
                                        uint16_t udp_sport = 0, uint16_t msg_id = 0) {
  std::vector<uint8_t> p(74, 0);
  auto be = [&](size_t at, uint64_t v, int n) {
    for (int i = 0; i < n; i++) p[at + i] = (v >> (8 * (n - 1 - i))) & 0xFF;
  };
  be(0, eth_dst, 6); be(6, eth_src, 6); be(12, 0x0800, 2);   // Eth
  p[14] = 0x45; p[22] = 64; p[23] = 0x11;                    // IPv4 ver/ttl/proto
  be(16, 60u + (uint32_t)length, 2);                        // IPv4 total length
  be(26, ip_src, 4); be(30, ip_dst, 4);
  be(34, udp_sport, 2); be(36, 0x12B9, 2);                   // UDP ports (0x12B9 = 4793)
  p[42] = 0x12; p[43] = 0;                                   // PDS ctl/flags
  be(44, psn, 2);                                            // PSN
  p[50] = 0x01; p[51] = 0x03;                                // SES opcode/flags
  be(52, msg_id, 2);                                         // msg_id
  be(54, rkey, 4); be(58, offset, 8); be(66, (uint32_t)length, 4);
  if (gen_payload)
    for (int i = 0; i < length; i++) p.push_back((uint8_t)((i * 7 + psn) & 0xFF));
  return p;
}

// ===========================================================================
// Throughput study (+perf): payload bytes per clock at the bridge, swept over
// payload length x start lane x AXI write-response (B) latency. Each point
// streams N back-to-back in-order packets into a contiguous buffer, with RX
// TVALID, AWREADY, WREADY and TX TREADY always high, and times the ACKs
// (one per commit, i.e. after the packet's last B). Steady-state throughput =
// payload of packets 2..N / cycles between the first and last ACK.
// Ceilings reported with it: the RX link (one 64 B beat per cycle carrying a
// 74 B header + payload) and the DMA timing model in
// dv/verilator/perf_report.py. Writes perf.csv; numbers only, no pass/fail
// beyond "every packet committed" (the report checks the model).
static void csr_config(uint64_t base, uint32_t len, uint16_t psn0) {
  axil_write(CSR_MR_BASE_LO, (uint32_t)(base & 0xFFFFFFFF));
  axil_write(CSR_MR_BASE_HI, (uint32_t)(base >> 32));
  axil_write(CSR_MR_LEN, len);
  axil_write(CSR_MR_RKEY, RKEY);
  axil_write(CSR_BASE_PSN, psn0);
  axil_write(CSR_CTRL, CTRL_ENABLE | CTRL_SOFT_RESET);
  for (int i = 0; i < 4; i++) tick();
}

static int perf_argc = 0;
static char** perf_argv = nullptr;

static int run_perf() {
  const int lens[]  = {1, 64, 256, 1024, 4096, 9000, 65475};
  const int lanes[] = {0, 32};
  const int blats[] = {0, 4, 16, 64, 128};
  FILE* f = fopen("perf.csv", "w");
  // DMA_OUTSTANDING this binary was built with (make perf passes it twice:
  // -GDMA_OUTSTANDING=N and +outstanding=N), recorded for the report's model
  int nout = 0;
  for (int i = 1; i < perf_argc; i++)
    if (sscanf(perf_argv[i], "+outstanding=%d", &nout) == 1) break;
  fprintf(f, "outstanding,len,lane,blat,npkt,cycles,bytes,bytes_per_cycle,bursts_per_pkt,wbeats_per_pkt,max_in_flight\n");
  memslv.record = false;
  for (int len : lens) for (int lane : lanes) for (int blat : blats) {
    if (len == 1 && lane) continue;
    int n = 262144 / (len < 64 ? 64 : len);
    if (n < 12) n = 12;
    if (n > 200) n = 200;                     // PSN window is 256
    csr_config(MR_BASE, 0xFFFFF000u, 0);
    memslv.blat = blat;
    ack_count = 0; ack_t.clear(); ack_cums.clear();
    int b0 = burst_count; uint64_t w0 = memslv.wbeats;
    memslv.max_out = 0;
    uint64_t stride = ((uint64_t)len + 63) & ~63ull;
    for (int i = 0; i < n; i++)
      rx.push_packet(build_write((uint16_t)i, RKEY, lane + i * stride, len));
    for (uint64_t g = 0; ack_count < n && g < 50000000ull; g++) tick();
    drain(20000);
    if (ack_count != n || ack_cums.back() != (uint16_t)n) {
      fprintf(stderr, "perf: len %d lane %d blat %d: %d/%d ACKs\n", len, lane, blat, ack_count, n);
      fail = 1; continue;
    }
    uint64_t dc = ack_t[n - 1] - ack_t[0];
    double bpc = (double)(n - 1) * len / (double)dc;
    fprintf(f, "%d,%d,%d,%d,%d,%llu,%llu,%.4f,%.3f,%.3f,%zu\n", nout, len, lane, blat, n,
            (unsigned long long)dc, (unsigned long long)(n - 1) * len, bpc,
            (double)(burst_count - b0) / n, (double)(memslv.wbeats - w0) / n, memslv.max_out);
    printf("perf: len %5d lane %2d blat %3d  %7.2f B/cycle\n", len, lane, blat, bpc);
  }
  fclose(f);
  printf("perf: wrote perf.csv, result=%s\n", fail ? "FAIL" : "PASS");
  return fail;
}

int main(int argc, char** argv) {
  ctx = new VerilatedContext;
  ctx->commandArgs(argc, argv);
#if VM_TRACE
  ctx->traceEverOn(true);
#endif
  dut = new Vuet_axi_bridge{ctx};
#if VM_TRACE
  tfp = new VerilatedFstC;
  dut->trace(tfp, 99);
  tfp->open("trace.fst");
#endif

  // reset
  dut->clk = 0; dut->rst_n = 0;
  for (int i = 0; i < 8; i++) tick();
  dut->rst_n = 1;
  for (int i = 0; i < 2; i++) tick();

  bool perf = false;
  for (int i = 1; i < argc; i++) if (std::string(argv[i]) == "+perf") perf = true;
  if (perf) {
    perf_argc = argc; perf_argv = argv;
    int r = run_perf();
    dut->final();
    delete dut; delete ctx;
    return r;
  }

  // ---- CSR smoke: ID + defaults + RW readback + soft reset latch ------------
  check(axil_read(CSR_ID) == 0x55455401u, "ID register");
  check(axil_read(CSR_STATUS) == 0, "STATUS clear out of reset");
  axil_write(CSR_MR_BASE_LO, (uint32_t)(MR_BASE & 0xFFFFFFFF));
  axil_write(CSR_MR_BASE_HI, (uint32_t)(MR_BASE >> 32));
  axil_write(CSR_MR_LEN, 0x8000);
  axil_write(CSR_MR_RKEY, RKEY);
  axil_write(CSR_BASE_PSN, 0);
  axil_write(CSR_MR_RKEY, 0xFF, 0x1);                 // wstrb byte write
  check(axil_read(CSR_MR_RKEY) == ((RKEY & 0xFFFFFF00u) | 0xFF), "wstrb byte write");
  axil_write(CSR_MR_RKEY, RKEY);
  // exercise the full read mux + the unmapped/RO write default path
  for (uint16_t a : {CSR_CTRL, CSR_MR_BASE_LO, CSR_MR_BASE_HI, CSR_MR_LEN,
                     CSR_BASE_PSN, (uint16_t)0x100})
    (void)axil_read(a);
  axil_write(0x100, 0xDEADBEEFu);        // unmapped address: write ignored
  axil_write(CSR_RX_PKT_CNT, 0x1234u);   // read-only register: write ignored
  axil_write(CSR_CTRL, CTRL_ENABLE | CTRL_SOFT_RESET);  // enable + latch base_psn
  for (int i = 0; i < 4; i++) tick();

  // ---- directed writes: sizes + unaligned + 4 KB split ----------------------
  struct Case { uint16_t psn; uint64_t off; int len; };
  Case cases[] = {{1, 0x000, 64}, {2, 0x400, 256}, {3, 0x1000, 1000},
                  {4, 0x2000, 1}, {5, 0x2100, 63}, {6, 0x123, 200},
                  {7, 0x3F, 100}, {8, 0xFC0, 0x200} /* 4 KB split */};
  for (auto& c : cases) {
    rx.push_packet(build_write(c.psn, RKEY, c.off, c.len));
    drain(20000);
  }
  // spot-check two placements landed at the right address
  check(mem.count(MR_BASE + 0x000) && mem[MR_BASE + 0x000] == (uint8_t)((0 * 7 + 1) & 0xFF),
        "size-64 placement byte0");
  check(mem.count(MR_BASE + 0x123) == 1, "unaligned placement present");
  check(burst_count >= 9, "4 KB split produced extra burst");

  // ---- error paths: bad R_Key, out-of-bounds, zero-length -------------------
  uint32_t cnt_before = axil_read(CSR_RX_PKT_CNT);
  rx.push_packet(build_write(9, 0xBADBAD00, 0, 64));          // bad rkey
  drain(2000);
  rx.push_packet(build_write(10, RKEY, 0x7F00, 0x400));       // out of bounds
  drain(2000);
  check(axil_read(CSR_RX_PKT_CNT) == cnt_before, "error packets not counted");
  uint32_t sts = axil_read(CSR_STATUS);
  check((sts & STS_RKEY_ERR) && (sts & STS_BOUNDS_ERR), "sticky error flags set");
  axil_write(CSR_STATUS, STS_RKEY_ERR | STS_BOUNDS_ERR);     // W1C
  check((axil_read(CSR_STATUS) & (STS_RKEY_ERR | STS_BOUNDS_ERR)) == 0, "error flags cleared");

  rx.push_packet(build_write(11, RKEY, 0x30, 0, false));      // zero-length accept
  drain(2000);

  // ---- out-of-order delivery (PSN 23 -> 21 -> 24 -> 22, base_psn 21) ---------
  axil_write(CSR_BASE_PSN, 21);
  axil_write(CSR_CTRL, CTRL_ENABLE | CTRL_SOFT_RESET);
  for (int i = 0; i < 4; i++) tick();
  mem.clear();
  int before_acks = ack_count;
  uint16_t order[] = {23, 21, 24, 22};
  for (uint16_t psn : order) {
    rx.push_packet(build_write(psn, RKEY, (uint64_t)(psn - 21) * 1024, 1024,
                               true, 0x00112233'4455ull, 0x6677'8899AABBull,
                               0x0A000001, 0x0A000002, 0x1234));
    drain(20000);
  }
  check(ack_count - before_acks == 4, "four ACKs for four committed writes");

  // ---- short pseudo-random burst under wready throttle ----------------------
  memslv.throttle = true;
  uint32_t r = 0x12345679u;
  auto rnd = [&]() { r ^= r << 13; r ^= r >> 17; r ^= r << 5; return r; };
  for (int i = 0; i < 24; i++) {
    int len = 1 + (rnd() % 1500);
    uint64_t off = rnd() % (0x8000 - len);
    rx.push_packet(build_write(30 + i, RKEY, off, len));
    drain(40000);
  }
  memslv.throttle = false;

  // ---- CSR corners: no-strobe writes, live-status reads, full-range values --
  axil_write(CSR_CTRL, 0, 0xE);                        // byte 0 not strobed: ignored
  axil_write(CSR_STATUS, 0xF, 0xE);                    // W1C byte not strobed: ignored
  check(axil_read(CSR_EXP_PSN) == 25, "EXP_PSN after OOO (26-29 never sent)");
  check(axil_read(CSR_COMMIT_CNT) > 4, "COMMIT_CNT counts commits");
  for (uint16_t a : {CSR_MR_BASE_LO, CSR_MR_BASE_HI, CSR_MR_LEN, CSR_MR_RKEY, CSR_BASE_PSN}) {
    axil_write(a, 0xFFFFFFFFu);
    uint32_t m = (a == CSR_BASE_PSN) ? 0xFFFFu : 0xFFFFFFFFu;
    check((axil_read(a) & m) == m, "CSR all-ones readback");
    axil_write(a, 0);
  }
  // junk on the wire: all-ones / all-zeros frames (rejected by format, but every
  // header field the parser decodes toggles), a runt, a wrapping descriptor
  {
    std::vector<uint8_t> ones(130, 0xFF), zeros(130, 0x00), runt(40, 0xA5);
    rx.push_packet(ones); rx.push_packet(zeros); rx.push_packet(runt);
    drain(2000);
  }

  // ---- everything back-pressured, with truncated frames (abort path) --------
  // a truncated frame is retransmitted whole with the same PSN, as a UET
  // sender would after the missing ACK
  auto config = [&](uint64_t base, uint32_t len, uint16_t psn0) {
    axil_write(CSR_MR_BASE_LO, (uint32_t)(base & 0xFFFFFFFF));
    axil_write(CSR_MR_BASE_HI, (uint32_t)(base >> 32));
    axil_write(CSR_MR_LEN, len);
    axil_write(CSR_MR_RKEY, RKEY);
    axil_write(CSR_BASE_PSN, psn0);
    axil_write(CSR_CTRL, CTRL_ENABLE | CTRL_SOFT_RESET);
    for (int i = 0; i < 4; i++) tick();
  };
  config(MR_BASE, 0x8000, 100);
  rx.push_packet(build_write(0, RKEY, 0xFFFFFFFFFFFFFFC0ull, -1, false)); // wraps 2^64
  drain(2000);
  memslv.throttle = true; memslv.stall_aw = true; tx.throttle = true; rx.gaps = true;
  // a full 64-beat burst under W back-pressure (its first beat can stall in
  // the burst's start cycle)
  // (old PSNs 96..99: committed, out of the window, so no ACK change)
  for (int i = 0; i < 4; i++) {
    rx.push_packet(build_write(96 + i, RKEY, 0x1000 * (i + 1), 4096));
    drain(60000);
  }
  int acks0 = ack_count, ntrunc = 0;
  for (int i = 0; i < 16; i++) {
    int len = 65 + (rnd() % 1400);
    uint64_t off = rnd() % (0x8000 - len);
    std::vector<uint8_t> pkt = build_write(100 + i, RKEY, off, len);
    if (i % 3 == 1) {                                    // cut short, then resend
      std::vector<uint8_t> cut(pkt.begin(), pkt.begin() + 75 + (rnd() % (len - 1)));
      rx.push_packet(cut); ntrunc++;
    }
    rx.push_packet(pkt);
    drain(60000);
  }
  for (int k = 0; k < 200; k++) tick();   // a coalesced ACK may still be pending
  // TX is throttled, so the framer may coalesce ACKs: the last one is cumulative
  check(ack_count > acks0 && ack_cums.back() == 116, "final ACK cum PSN 116 (no ACK for cut frames)");
  check(axil_read(CSR_EXP_PSN) == 116, "EXP_PSN after back-pressured run");
  check(ntrunc > 0 && (axil_read(CSR_STATUS) & STS_TRUNC_ERR), "TRUNC_ERR set");
  axil_write(CSR_STATUS, STS_TRUNC_ERR);
  check((axil_read(CSR_STATUS) & STS_TRUNC_ERR) == 0, "TRUNC_ERR cleared (W1C)");

  // ---- high memory region + PSN wrap 0xFFF8 -> 0x0007, all-ones addressing ---
  const uint64_t HI_BASE = 0xFFFFFFFFFFFF0000ull;
  config(HI_BASE, 0x8000, 0xFFF8);
  for (int i = 0; i < 16; i++) {
    int len = 1 + (rnd() % 1500);
    uint64_t off = (i == 15) ? 0x8000 - len : rnd() % (0x8000 - len);
    bool o = i & 1;
    rx.push_packet(build_write((uint16_t)(0xFFF8 + i), RKEY, off, len, true,
                               o ? 0xFFFFFFFFFFFFull : 0, o ? 0xFFFFFFFFFFFFull : 0,
                               o ? 0xFFFFFFFFu : 0, o ? 0xFFFFFFFFu : 0,
                               o ? 0xFFFF : 0, o ? 0xFFFF : 0));
    drain(60000);
  }
  check(axil_read(CSR_EXP_PSN) == 8, "EXP_PSN wrapped past 0xFFFF");
  check(mem.count(HI_BASE + 0x7FFF) == 1, "write at the top of the high region");
  memslv.throttle = false; memslv.stall_aw = false; tx.throttle = false; rx.gaps = false;
  config(MR_BASE, 0x8000, 0);                           // address bits back down
  rx.push_packet(build_write(0, RKEY, 0x40, 300));
  drain(20000);

  // ---- whole-window release: PSN 1..255 held out of order, then PSN 0 ---------
  // advances base_psn by the full 256 window in one commit
  config(MR_BASE, 0x8000, 0x200);
  int acks1 = ack_count;
  for (int i = 1; i < 256; i++) rx.push_packet(build_write(0x200 + i, RKEY, 64 * i, 1));
  drain(400000);
  check(axil_read(CSR_EXP_PSN) == 0x200, "EXP_PSN held at the gap");
  rx.push_packet(build_write(0x200, RKEY, 0, 1));
  drain(20000);
  for (int k = 0; k < 200; k++) tick();
  check(axil_read(CSR_EXP_PSN) == 0x300, "gap fill released the whole 256 window");
  check(ack_count - acks1 == 256 && ack_cums.back() == 0x300, "256 ACKs, last cum 0x300");
  // ---- largest legal packet: IPv4 total length 0xFFFF -> 65475 B payload, at
  // lane 63 -> 1025 beats. Bounds the DMA beat counters (11 bits live).
  {
    const int MAXLEN = 65535 - 60;
    config(MR_BASE, 0x20000, 0x400);
    int acks2 = ack_count;
    size_t before = mem.size();
    rx.push_packet(build_write(0x400, RKEY, 63, MAXLEN));
    drain(200000);
    for (int k = 0; k < 200; k++) tick();
    check(ack_count - acks2 == 1 && ack_cums.back() == 0x401, "max-size packet committed + ACKed");
    check(mem.count(MR_BASE + 63) && mem.count(MR_BASE + 63 + MAXLEN - 1) &&
          mem[MR_BASE + 63 + MAXLEN - 1] == (uint8_t)(((MAXLEN - 1) * 7 + 0x400) & 0xFF),
          "max-size packet first/last byte placed");
    (void)before;
    rx.push_packet(build_write(0x401, RKEY, 0, MAXLEN + 1));  // IPv4 length can't encode it
    drain(200000);
    check(axil_read(CSR_EXP_PSN) == 0x401, "65476 B payload rejected (IPv4 length wraps)");
    // large packets at offsets >= 32 KB: beat counts 1022 / 626 / 513 (bits 0-9),
    // start address bit 15
    struct Big { uint64_t off; int len; } bigs[] = {{0x9000, 65400}, {0x10003, 40000}, {0x8040, 32768}};
    for (int i = 0; i < 3; i++) {
      rx.push_packet(build_write(0x401 + i, RKEY, bigs[i].off, bigs[i].len));
      drain(200000);
    }
    for (int k = 0; k < 200; k++) tick();
    check(axil_read(CSR_EXP_PSN) == 0x404, "large packets committed");
    check(mem.count(MR_BASE + 0x9000 + 65399) && mem.count(MR_BASE + 0x8040 + 32767),
          "large packets' last bytes placed");
  }
  // ---- several bursts in flight (DMA_OUTSTANDING): long B latency -----------
  // One-beat bursts (64 B packets) with a 64-clock B latency fill every slot;
  // PSNs 0xFFF8.. wrap so each PSN bit passes through every completion queue
  // entry (the deep ones hold 0xFFFC..0xFFFF, later 0x000x). Inside that: a frame cut at 70 B (inside the header, no
  // payload) while no slot is free (abort before the AW), a mid-payload cut
  // (zero-filled final burst, aborted entry), a frame with 130 B after its
  // payload (final entry waits for the frame to close), and a zero-length
  // packet behind bursts in flight (waits for them, keeps commit order).
  {
    config(MR_BASE, 0x20000, 0xFFF8);
    memslv.blat = 64;
    int acks3 = ack_count;
    uint16_t psn = 0xFFF8;
    // DMA_OUTSTANDING - 1 (7) one-beat packets, then a 64 B packet at lane 32
    // placed at 0xFE0: its first beat ends a 4 KB page (burst 1, the last
    // free slot) and its lane-shift
    // tail beat opens the next page (burst 2, needs no payload). Cut to 120 B,
    // the frame turns out short after burst 1, while burst 2 waits for a slot:
    // the abort lands before its AW, so burst 2 is never issued.
    const int SLOTS = 8;                      // the bridge's DMA_OUTSTANDING default
    for (int i = 0; i < SLOTS - 1; i++, psn++) rx.push_packet(build_write(psn, RKEY, 64 * i, 64));
    std::vector<uint8_t> edge_cut = build_write(psn, RKEY, 0x0FE0, 64);
    edge_cut.resize(120);
    rx.push_packet(edge_cut);                                  // abort before AW
    rx.push_packet(build_write(psn, RKEY, 0x0FE0, 64)); psn++; // resend whole
    std::vector<uint8_t> hdr_cut = build_write(psn, RKEY, 0x1100, 100);
    hdr_cut.resize(70);
    rx.push_packet(hdr_cut);                                   // cut inside the header
    rx.push_packet(build_write(psn, RKEY, 0x1100, 100)); psn++;
    for (int i = 0; i < 3; i++, psn++) rx.push_packet(build_write(psn, RKEY, 0x2000 + 64 * i, 64));
    uint16_t mid_psn = psn;
    std::vector<uint8_t> mid_cut = build_write(psn, RKEY, 0x3000, 300);
    mid_cut.resize(74 + 150);
    rx.push_packet(mid_cut);                                   // zero-filled, aborted
    rx.push_packet(build_write(psn, RKEY, 0x3000, 300)); psn++;
    std::vector<uint8_t> longf = build_write(psn, RKEY, 0x4000, 200); psn++;
    for (int i = 0; i < 130; i++) longf.push_back((uint8_t)(0xC0 + i));
    rx.push_packet(longf);                                     // frame open after payload
    for (int i = 0; i < 2; i++, psn++) rx.push_packet(build_write(psn, RKEY, 0x5000 + 64 * i, 64));
    rx.push_packet(build_write(psn, RKEY, 0x6000, 0)); psn++;  // zero-length behind them
    drain(40000);
    for (int k = 0; k < 400; k++) tick();
    memslv.blat = -1;
    check(memslv.max_out >= (size_t)SLOTS, "every DMA slot in flight at once");
    check(ack_count - acks3 == 9 + SLOTS && ack_cums.back() == psn, "in-order commits, no ACK for cut frames");
    check(axil_read(CSR_EXP_PSN) == psn, "EXP_PSN after the outstanding-burst run");
    check(mem.count(MR_BASE + 0x3000 + 299) && mem[MR_BASE + 0x3000 + 299] ==
          (uint8_t)((299 * 7 + mid_psn) & 0xFF), "resent packet after a zero-filled abort");
  }

  // ---- a release of exactly 255: PSNs 1..254 held, then 0 -------------------
  config(MR_BASE, 0x8000, 0x600);
  for (int i = 1; i < 255; i++) rx.push_packet(build_write(0x600 + i, RKEY, 64 * i, 1));
  drain(400000);
  rx.push_packet(build_write(0x600, RKEY, 0, 1));
  drain(20000);
  for (int k = 0; k < 200; k++) tick();
  check(axil_read(CSR_EXP_PSN) == 0x6FF, "gap fill released 255");
  // unaligned CSR addresses decode as unmapped: writes ignored, reads 0
  axil_write(0x017, 0xFFFFFFFFu);
  check(axil_read(0x016) == 0 && axil_read(0x015) == 0, "unaligned CSR read returns 0");
  check(axil_read(CSR_MR_RKEY) == RKEY, "unaligned write did not land in MR_RKEY");
  axil_write(0xFFC, 0x5A5A5A5Au);                       // top of the CSR space: ignored
  check(axil_read(0xFFC) == 0, "unmapped read returns 0");

  // ---- NACKs ----------------------------------------------------------------
  // R_Key / bounds rejects (own addressing, all-ones and all-zeros), PSN bits
  // both ways; ahead-of-window commits (OOW, PSN bits both ways); a tracker
  // NACK in the same clock as a reject (lost, counted); slot drops under a held
  // TX; NACK_DIS; and both 16-bit NACK counters wrapped through 0x10000.
  {
    auto nack_cnt = [&]() { return axil_read(CSR_NACK_CNT); };
    auto wait_tx = [&](int n) { for (int k = 0; k < n; k++) tick(); };
    config(MR_BASE, 0x8000, 0x10);
    int n0 = nack_count;
    for (int o = 0; o < 2; o++) {
      uint64_t mac = o ? 0xFFFFFFFFFFFFull : 0; uint32_t ip = o ? 0xFFFFFFFFu : 0;
      uint16_t port = o ? 0xFFFF : 0, psn = o ? 0xFFFF : 0x0000;
      rx.push_packet(build_write(psn, 0xBADu, 0, 64, true, mac, mac, ip, ip, port, port));
      drain(4000);
      check(nack_count == n0 + 2 * o + 1 && nack_codes.back() == NACK_RKEY &&
            nack_psns.back() == psn, "R_Key NACK with the packet's PSN");
      rx.push_packet(build_write(psn ^ 0x5A5A, RKEY, 0x7FC0, 128, true, mac, mac, ip, ip, port, port));
      drain(4000);
      check(nack_count == n0 + 2 * o + 2 && nack_codes.back() == NACK_BOUNDS &&
            nack_psns.back() == (uint16_t)(psn ^ 0x5A5A), "bounds NACK with the packet's PSN");
    }
    // ahead of the window: base 0x10 -> PSNs 0x110 and 0x7FFF; base 0x8000 -> 0xFFFF, 0x8100
    struct { uint16_t base, psn; } oow[] = {{0x10, 0x110}, {0x10, 0x7FFF}, {0x8000, 0xFFFF}, {0x8000, 0x8100}};
    for (auto& t : oow) {
      config(MR_BASE, 0x8000, t.base);
      int n1 = nack_count;
      rx.push_packet(build_write(t.psn, RKEY, 0x200, 64));
      drain(4000);
      check(nack_count == n1 + 1 && nack_codes.back() == NACK_OOW && nack_psns.back() == t.psn,
            "OOW NACK for a PSN ahead of the window");
      check(axil_read(CSR_EXP_PSN) == t.base, "OOW PSN not recorded");
    }
    // a reject in the same clock as an OOW commit's NACK: sweep the gap
    // between the two packets over the whole B-latency window, so one gap lines
    // the reject's header beat up with the tracker's NACK (it loses: nk_lost).
    // First with TX free; then with TX held and a NACK waiting in the slot,
    // where every NACK is dropped — the colliding pair as two drops in one
    // clock — so the drop count is exact.
    memslv.blat = 16;
    for (int held = 0; held < 2; held++) {
      config(MR_BASE, 0x8000, 0x10);
      if (held) {
        tx.hold = true;
        rx.push_packet(build_write(0x300, 0xBADu, 0, 64));   // takes the slot
        wait_tx(200);
      }
      for (int gap = 0; gap < 48; gap++) {
        rx.push_packet(build_write(0x200, RKEY, 0x400, 64));
        for (int k = 0; k < gap; k++) tick();
        rx.push_packet(build_write(0x300, 0xBADu, 0, 64));
        if (held) wait_tx(400); else drain(4000);
      }
      if (held) {
        check((nack_cnt() >> 16) == 2 * 48 && (nack_cnt() & 0xFFFF) == 0,
              "TX held: every NACK behind the waiting one dropped and counted");
        tx.hold = false;
        drain(4000);
      } else {
        check((nack_cnt() >> 16) >= 1, "collisions / adjacent NACKs dropped and counted");
      }
    }
    memslv.blat = -1;
    // NACK_DIS: no NACK, nothing counted
    config(MR_BASE, 0x8000, 0x10);
    axil_write(CSR_CTRL, CTRL_ENABLE | CTRL_NACK_DIS);
    check(axil_read(CSR_CTRL) == (CTRL_ENABLE | CTRL_NACK_DIS), "CTRL.NACK_DIS reads back");
    int n2 = nack_count;
    rx.push_packet(build_write(1, 0xBADu, 0, 64));
    drain(4000);
    check(nack_count == n2 && nack_cnt() == 0, "NACK_DIS: no NACK sent or dropped");
    axil_write(CSR_CTRL, CTRL_ENABLE);
    // both counters through 2^16: rejects with TX free (sent), then with TX
    // held (one waits, every other one is dropped)
    std::vector<uint8_t> bad = build_write(2, 0xBADu, 0, 0);   // 2-beat frame
    for (int i = 0; i < 65537; i++) { rx.push_packet(bad); if ((i & 255) == 255) drain(200000); }
    drain(200000);
    check((nack_cnt() & 0xFFFF) == 1, "NACK sent count wrapped through 0x10000");
    tx.hold = true;
    for (int i = 0; i < 65538; i++) { rx.push_packet(bad); if ((i & 255) == 255) wait_tx(2000); }
    wait_tx(4000);
    check((nack_cnt() >> 16) == 1, "NACK drop count wrapped through 0x10000");
    int n3 = nack_count;
    tx.hold = false;
    drain(4000);
    check(nack_count == n3 + 1 && (nack_cnt() & 0xFFFF) == 2, "the held NACK goes out on release");
  }

  check(ack_count > 0, "TX framer emitted ACKs");
  check(burst_count > 0, "AXI write bursts observed");

  dut->final();
#if VM_TRACE
  tfp->close();
  delete tfp;
#endif
  // write the coverage database for verilator_coverage
#if VM_COVERAGE
  ctx->coveragep()->write("coverage.dat");
#endif
  printf("sim_main: %d bursts, %d ACKs, %zu mem bytes, result=%s\n",
         burst_count, ack_count, mem.size(), fail ? "FAIL" : "PASS");
  delete dut; delete ctx;
  return fail;
}
