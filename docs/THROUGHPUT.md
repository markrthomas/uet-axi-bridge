# Throughput — the DMA with bursts in flight

**Background.** PR #18 measured the original write engine, which kept one AXI
burst in flight and waited for each B response before the next AW. The DMA,
not the RX link, limited throughput everywhere: ≥ 4 KB payloads got ~50 % of
the link at a 64-clock B latency.

**What changed.** `uet_axi_dma_wr` now keeps up to `MAX_OUT` bursts in flight
(`uet_axi_bridge` parameter `DMA_OUTSTANDING`, default **8**; it was 4 when
first built, and the 4-slot numbers are kept below for comparison). The issue side
(AW / W) moves straight on to the next burst, or the next packet, while
earlier bursts wait for their B. An in-order completion queue turns each
packet's final B into its commit.

**Result.**

| case | 1 in flight | 4 in flight |
|---|---|---|
| ≥ 4 KB payloads, B latency 0–128 clocks | 21–62 B/clk | **96–98 %** of the RX-link ceiling |
| 1 KB, L = 64 | 12.5 B/clk | **50.0 B/clk** (4.0×) |
| 4 KB, L = 64 | 31.5 B/clk | **60.2 B/clk** (1.9×) |
| 64 KB, L = 128 | 21.1 B/clk | **62.8 B/clk** (3.0×) |

- Latency is fully hidden for ≥ 4 KB payloads up to L = 128, and for 1 KB up
  to L ≈ 64.
- Small packets gain up to 4× but remain latency-bound at long latencies
  (64 B: 18 % of the link at L = 64). Each is a one-beat burst, so 4 slots
  cover only ~4 packets' worth of latency; see "Sizing" below.

**Raising the default to 8** (one 18-bit completion entry per slot, a 4-bit
in-flight counter) also hides the latency for mid-size packets:

| payload, B latency | 4 slots | 8 slots |
|---|---|---|
| 1024 B, L = 128 | 28.25 B/clk | **51.20 B/clk** (1.8×, 90 % of the link) |
| 256 B, L = 64 | 14.75 B/clk | **29.35 B/clk** (2.0×) |
| 64 B, L = 64 | 3.86 B/clk | **7.75 B/clk** (2.0×) |

At 8 slots, payloads ≥ 1 KB reach 90–98 % of the link up to L = 128, and
packets ≥ 4 KB are unchanged (already latency-free at 4).

## Method

`make perf` builds the Verilator harness (`dv/verilator/sim_main.cpp +perf`)
three times: `DMA_OUTSTANDING = 1`, `4` and `8` (`PERF_OUTS`). Each build sweeps:

- payload length: 1, 64, 256, 1024, 4096, 9000, 65475 B;
- start lane: 0 and 32;
- B latency L: 0, 4, 16, 64, 128 clocks from a burst's last W beat to BVALID.

Each point streams 12–200 back-to-back, in-order packets into a contiguous
buffer, so 4 KB splits fall where a real buffer puts them. RX TVALID, AWREADY,
WREADY and TX TREADY are always high. The memory model returns B responses in
order (one AXI ID), each exactly L clocks after its burst's last W beat, back
to back when due. Throughput is payload bytes per clock between the first and
last ACK, which is steady state. At 250 MHz, 1 B/clk = 2 Gb/s and the 64 B/clk
peak is 128 Gb/s.

**RX-link ceiling:** one 64 B beat per clock carrying the 74 B header plus
payload, so payload/clk ≤ len / ⌈(74 + len) / 64⌉.

## The timing model

`dv/verilator/perf_report.py` predicts every point with an executable
recurrence over the exact burst sequence the harness sends (64 B beats, ≤ 64
beats per burst, no 4 KB crossing). For burst k with `beats` W beats and AW
accepted at a[k]:

```
issue:  a[k] >= a[k-1] + beats[k-1] + 1        next burst of the same packet
        a[k] >= a[k-1] + beats[k-1] + 1 + 3    first burst of the next packet
slots:  a[k] >= B[k-N] + 1                     at most N bursts in flight
B:      B[k]  = max(a[k] + beats + 1 + L,      latency after the last W
                    a[k] + beats + 2 (final),  final entry waits one S_FIN clock
                    B[k-1] + 1)                in order, one per clock
```

All 195 points (N = 1, 4 and 8) match within 0.44 %. `make perf` fails if any
point leaves the model by more than 1 %, and CI runs it. A configuration the
model wasn't built for is caught: the N = 4 data checked as if N = 3 misses
21 points. At N = 1 the recurrence reduces to PR #18's closed form, minus the
two idle states the old engine spent between packets (`S_B` → `S_DONE` →
`S_IDLE`): a 64 B packet now takes 5 clocks instead of 6.

The Verilator UVM env's `uet_perf_test` measures independently, with UVM
agents and the same recurrence in SystemVerilog, for the `DMA_OUTSTANDING`
that `tb_top` builds (now 8). It runs in `make uvm` (4096 B, L = 16) and
fails above 2 % off. Spot checks at N = 8, each matching the model to the
reported digit: 1024 B / L = 128: 51.20; 256 B / L = 64: 29.71; 64 B /
L = 128: 4.47; 4096 B lane 32 / L = 128: 58.51. At N = 4 (before the default
changed):

| payload | lane | L | measured B/clk |
|---:|---:|---:|---:|
| 4096 | 0 | 16 | 60.24 |
| 4096 | 32 | 128 | 42.53 |
| 1024 | 0 | 64 | 50.05 |
| 64 | 0 | 64 | 4.04 |
| 65475 | 0 | 128 | 62.78 |
| 256 | 32 | 16 | 28.28 |

## Results (start lane 0)

Payload B/clk, 1 in flight → **4 in flight**, with % of the RX-link ceiling
for 4 in flight:

| payload | RX ceiling | L=0 | L=16 | L=64 | L=128 |
|---:|---:|---:|---:|---:|---:|
| 1 B | 0.50 | 0.20 → **0.20** (40 %) | 0.05 → **0.20** (40 %) | 0.01 → **0.06** (12 %) | 0.01 → **0.03** (6 %) |
| 64 B | 21.33 | 12.80 → **12.80** (60 %) | 3.37 → **12.80** (60 %) | 0.96 → **3.86** (18 %) | 0.49 → **1.98** (9 %) |
| 256 B | 42.67 | 32.00 → **32.00** (75 %) | 11.64 → **32.00** (75 %) | 3.66 → **14.75** (35 %) | 1.91 → **7.73** (18 %) |
| 1024 B | 56.89 | 51.20 → **51.20** (90 %) | 30.12 → **51.20** (90 %) | 12.49 → **49.97** (88 %) | 7.01 → **28.25** (50 %) |
| 4096 B | 62.06 | 60.24 → **60.24** (97 %) | 49.95 → **60.24** (97 %) | 31.51 → **60.24** (97 %) | 21.11 → **60.24** (97 %) |
| 9000 B | 63.38 | 60.26 → **61.15** (96 %) | 45.41 → **61.15** (96 %) | 25.66 → **61.15** (96 %) | 16.24 → **61.15** (96 %) |
| 65475 B | 63.88 | 61.89 → **62.78** (98 %) | 49.90 → **62.78** (98 %) | 31.48 → **62.78** (98 %) | 21.09 → **62.78** (98 %) |

**What still limits throughput:**
- **When latency is hidden:** the issue side's own overhead, about 1 AW clock
  per burst plus 3 clocks per packet.
- **Small packets:** that overhead is a large share. 64 B payloads reach at
  most 60 % of the link even at L = 0, since the frame is 3 RX beats but each
  packet costs 5 clocks.

**Unaligned starts** (lane 32) cost up to one extra beat per packet, plus an
extra burst whenever the packet then crosses a 4 KB page. For example, 4096 B
at lane 32 alternates a 64-beat and a 1-beat burst and gets 42.5 B/clk at
L = 128.

At 8 slots (lane 0), payload B/clk with % of the link ceiling:

| payload | L=16 | L=64 | L=128 |
|---:|---:|---:|---:|
| 1 B | 0.20 (40 %) | 0.12 (24 %) | 0.06 (13 %) |
| 64 B | 12.80 (60 %) | 7.75 (36 %) | 4.01 (19 %) |
| 256 B | 32.00 (75 %) | 29.35 (69 %) | 15.57 (36 %) |
| 1024 B | 51.20 (90 %) | 51.20 (90 %) | 51.20 (90 %) |
| ≥ 4096 B | 60.24–62.78 (96–98 %) | same | same |

The full sweep is in `dv/verilator/perf_<N>.csv` after `make perf`.
`python3 dv/verilator/perf_report.py dv/verilator/perf_*.csv --md` prints
every point.

## Sizing `DMA_OUTSTANDING`

A burst occupies a slot from its AW until its B, about `beats + L + 2` clocks.
To hide latency L, the slots must cover the time the issue side needs for the
bursts behind it:

| payload | to hide L=16 | L=64 | L=128 |
|---:|---:|---:|---:|
| 64 B | 7 | 23 | 45 |
| 256 B | 4 | 12 | 23 |
| 1024 B | 2 | 5 | 9 |
| ≥ 4096 B | 2 | 3 | 4 |

The default of 8 hides up to L = 128 for ≥ 1 KB payloads (4 did it only for
≥ 4 KB). Each slot costs one 18-bit completion-queue entry, plus a counter bit
per doubling. The formal proof runs at 2. The simulation benches run at the
default 8: the harness and the UVM random test fill all 8 slots. `make perf`
runs at 1, 4 and 8. Small-packet line rate at long latency would also need
the 3-clock per-packet handoff overlapped (descriptor pipelining) and far more
slots. It's a separate design point, not pursued.

## How the engine works (and stays correct)

- **Issue side** (`S_IDLE → S_AW → S_W → … → S_FIN → S_IDLE`):
  - AWVALID rises only with a free slot.
  - Once raised, the AW is held until accepted, even if the frame aborts.
  - After a burst's last W beat the engine goes to the packet's next burst, or
    to `S_FIN` after its final burst.
- **`S_FIN`:** the final burst's completion entry waits until the parser closes
  the frame (`frame_open` low) or aborts it.
  - A truncated frame can deliver every payload beat, the last one short, and
    only turn out short at its RX TLAST, after the DMA wrote it.
  - The old engine noticed while it waited for B; this one would otherwise
    have queued a commit already. The cocotb truncated-frame test caught that
    during development.
- **Completion queue:** one entry per burst, {final, aborted, PSN}. B responses
  pop it in order, and a final, non-aborted entry commits its PSN one clock
  later. BREADY is high only while the queue holds an entry, so the final B
  can't overtake its entry.
- **Abort:** the burst in progress completes zero-filled and carries the
  final, aborted entry. An abort before the next burst's AW issues no more
  bursts, so the packet never commits. No ACK goes out either way, so the
  sender retransmits.
- **Zero-length packets** (`S_Z`) wait until nothing is in flight, then commit,
  to keep commit order.
- **Status:** `issue_busy` gates the parser's next frame. `busy` (anything in
  flight) drives `STATUS.ACTIVE`, so software still sees the bridge busy until
  every write has completed.

Verified by:
- **Formal (`make formal`, `MAX_OUT = 2`):** AXI rules including the in-flight
  bound, per-packet beat accounting, and the completion queue equal to a
  spec-level shadow queue, so commits are exactly the in-order final,
  non-aborted B responses. Proved unbounded, all 11 covers reached
  (including all slots busy, an abort before an AW, the final entry waiting
  for its frame, a zero-length packet behind bursts in flight, and a commit
  while the next packet issues). Mutants caught: one burst too many in
  flight, a commit that ignores the abort flag, and the final entry queued at
  its last W beat.
- **Simulation:** the cocotb directed + random benches, both UVM environments,
  and the C++ harness at 100 % of coverable points.
- **Fill every slot:** the harness's outstanding-burst scenario (one-beat
  bursts with a 64-clock B latency, all 8 slots) and the UVM random test (B
  delay up to 48 clocks, reaches 8 on some seeds).
