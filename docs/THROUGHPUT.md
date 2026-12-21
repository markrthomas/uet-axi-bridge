# Throughput study — what single-outstanding bursts cost

**Question.** The DMA write engine (`uet_axi_dma_wr`) keeps one AXI burst in
flight: it issues AW, streams the W beats, then waits for B before the next
AW. How much write bandwidth does that cost, and is a pipelined DMA (several
bursts outstanding) worth building?

**Answer.**
- **The DMA is the bottleneck at every point measured; the RX link never is.**
- **Large packets** (≥ 4 KB) reach 91–97 % of the RX-link ceiling when B
  returns within 4 clocks. That falls to 78 % at 16 clocks, ~50 % at 64 and
  ~33 % at 128.
- **Small packets** are poor even at zero B latency: 64 B payloads reach 50 %
  of the link ceiling at L = 0 and 4 % at L = 64.
- **Hiding the B latency for large packets** takes 2–4 outstanding bursts.
- **Small packets need many more outstanding bursts:** 64 B packets need ~23
  at L = 64, since each is its own one-beat burst. There, the realistic fix
  is a fabric that answers B quickly, not a deeper DMA alone.

## Method

`make perf` (Verilator harness `dv/verilator/sim_main.cpp +perf`, optimized
build, ~3 s) sweeps:

- payload length: 1, 64, 256, 1024, 4096, 9000, 65475 B (65475 is the largest
  legal payload, `MAX_PAYLOAD`);
- start lane: 0 and 32;
- B latency L: 0, 4, 16, 64, 128 clocks from a burst's last W beat to BVALID.

Each point streams 12–200 back-to-back, in-order packets into a contiguous
buffer, so 4 KB splits fall where a real buffer puts them. RX TVALID, AWREADY,
WREADY and TX TREADY are always high, so only the DMA's own behaviour and L
limit the rate. Throughput is payload bytes per clock between the first and
last ACK (one ACK per commit, i.e. after a packet's last B), which is steady
state. At the bridge's 512-bit width, 1 B/clk at 250 MHz is 2 Gb/s, and the
64 B/clk peak is 128 Gb/s.

**RX-link ceiling:** the MAC delivers one 64 B beat per clock carrying the 74 B
header plus payload, so payload/clk ≤ len / ⌈(74 + len) / 64⌉.

## The timing model

Every measured point (65 of 65) matches, within 0.15 %:

> **clocks per packet = W beats + bursts × (2 + L) + 3**

- **Per burst:** its W beats, one AW cycle and one B-handshake cycle, plus the
  full B latency L. Nothing overlaps while the DMA waits for B.
- **Per packet:** 3 clocks of descriptor / commit handoff.
- **Bursts:** a burst is at most 64 beats (4 KB / 64 B), so bursts per packet
  is the number of 4 KB pages the packet spans.

`dv/verilator/perf_report.py` checks the model against every point and fails
`make perf` if a point misses by more than 1 %. A timing change in the RTL
therefore has to update this model rather than drift. CI runs `make perf` in
the coverage job.

An independent measurement agrees to the cycle. The Verilator UVM env's
`uet_perf_test` (`+PERF_LEN`, `+PERF_LANE`, `+PERF_BLAT`) uses UVM agents
instead of the C++ bus models and computes the same model from the address
arithmetic. Results:
- 4096 B / L = 16: 48.19 B/clk;
- 65475 B / L = 0: 61.83;
- 1024 B lane 32 / L = 64: 9.95;
- 9000 B / L = 128: 16.05.

The default test (4096 B, L = 16) runs in `make uvm` and fails above 2 % off.

## Results (start lane 0)

Payload B/clk, with % of the RX-link ceiling in brackets:

| payload | RX ceiling | L=0 | L=4 | L=16 | L=64 | L=128 |
|---:|---:|---:|---:|---:|---:|---:|
| 1 B | 0.50 | 0.17 (33 %) | 0.10 (20 %) | 0.05 (9 %) | 0.01 (3 %) | 0.01 (2 %) |
| 64 B | 21.33 | 10.67 (50 %) | 6.40 (30 %) | 2.91 (14 %) | 0.91 (4 %) | 0.48 (2 %) |
| 256 B | 42.67 | 28.44 (67 %) | 19.69 (46 %) | 10.24 (24 %) | 3.51 (8 %) | 1.87 (4 %) |
| 1024 B | 56.89 | 48.76 (86 %) | 40.96 (72 %) | 27.68 (49 %) | 12.05 (21 %) | 6.87 (12 %) |
| 4096 B | 62.06 | 59.36 (96 %) | 56.11 (90 %) | 48.19 (78 %) | 30.80 (50 %) | 20.79 (34 %) |
| 9000 B | 63.38 | 59.86 (94 %) | 55.19 (87 %) | 44.73 (71 %) | 25.44 (40 %) | 16.15 (25 %) |
| 65475 B | 63.88 | 61.83 (97 %) | 58.30 (91 %) | 49.79 (78 %) | 31.43 (49 %) | 21.07 (33 %) |

**Unaligned starts.** A start lane of 32 costs up to one extra beat per
packet, plus an extra burst whenever the packet then crosses a 4 KB page.
- 4096 B at lane 32 spans two pages: at L = 64 it gets 20.48 instead of 30.80.
- 1024 B at lane 32 crosses a page every fourth packet (1.25 bursts per
  packet).

The full sweep is in `dv/verilator/perf.csv` after `make perf`
(`python3 dv/verilator/perf_report.py dv/verilator/perf.csv --md` prints every
point as a table).

## What a pipelined DMA would buy

**Large packets.** With k bursts outstanding and AW issued while the previous
burst's W beats stream, the per-burst cost drops from 64 + 2 + L to about
64 beats once k ≥ ⌈(64 + 2 + L) / 64⌉. The RX link then becomes the limit:
- 30.80 → up to 62.06 B/clk at 4 KB / L = 64 (2.0×);
- 21.07 → up to 63.88 at 64 KB / L = 128 (3.0×).

**Small packets.** These are one-beat bursts, so each outstanding slot covers
only the packet's ~3 RX beats. Outstanding bursts needed to run at the RX
ceiling:

| payload | RX beats / packet | L=16 | L=64 | L=128 |
|---:|---:|---:|---:|---:|
| 64 B | 3 | 7 | 23 | 45 |
| 256 B | 6 | 4 | 12 | 23 |
| 1024 B | 18 | 2 | 5 | 9 |
| 4096 B | 66 | 2 | 2 | 3 |
| 9000 B | 142 | 2 | 3 | 4 |
| 65475 B | 1025 | 2 | 3 | 4 |

The 3-clock per-packet handoff also has to overlap with the previous packet's
B wait. That means accepting the next descriptor before the current commit,
with commits retired in order as their B responses return.

These projections are upper bounds from the model, not measurements of a
design that exists.

## Recommendation

1. **If the target fabric returns B within ~4 clocks** (posted writes acked at
   the first interconnect stage), the current design already delivers
   ≥ 87 % of the link for ≥ 4 KB payloads. A pipelined DMA isn't worth its
   complexity for bulk RDMA writes there.
2. **If B latency is tens of clocks** (memory-controller or PCIe-side acks), a
   DMA with **4 outstanding bursts** recovers 2–3× for ≥ 1 KB payloads. It
   needs:
   - a small AW/W decoupling queue;
   - an in-order commit FIFO keyed by burst so the PSN commit still follows
     the packet's last B;
   - the abort path to drain the outstanding bursts before skipping the commit.

   Formal (AXI rules, one commit per packet), the UVM scoreboards and the
   coverage waivers would all need updating.
3. **Small-packet (≤ 256 B) line rate** needs both deep outstanding and
   descriptor pipelining. Treat it as a separate goal from (2).

Measure the target fabric's B latency first; the tables above then give the
expected gain directly.
