# Throughput — the pipelined DMA

**Background.** PR #18 measured the original write engine: one AXI burst in
flight, so the B latency limited throughput everywhere. PR #19 let it keep up to
`MAX_OUT` bursts in flight (`uet_axi_bridge` parameter `DMA_OUTSTANDING`,
default 8 since PR #20), which hid the latency for large packets. Small packets
were still capped at 60–75 % of the RX link even with no latency at all, by a
fixed per-packet cost: an AW clock before each burst's first W beat, and a
3-clock handoff between packets (the parser waited for the DMA to go idle, then
spent the header beat).

**What changed (parser ↔ DMA pipelining).**
- **AW and first W together.** A burst starts with its AWVALID and its first
  W beat in the same clock. AW and W are then tracked independently: W may run
  ahead of AWREADY (AXI4 lets write data lead its address; a slave must accept
  it), and the next burst starts once both are in. AWADDR / AWLEN are latched at
  the start.
- **Descriptor handoff.** The parser takes the next frame's header beat as soon
  as the DMA's issue side is idle (`desc_ready`), so the header beat overlaps
  the previous packet's last W / end. The DMA is idle again two clocks after its
  last W beat.
- **End token.** The parser no longer holds the DMA back while a frame is open
  or aborting (`frame_open`, `pl_abort`, `S_ABORT` are gone). It pulses
  `frame_end` (with `frame_abort` if the frame ended short) once per accepted
  packet, and the DMA keeps it in a one-entry token: the final burst's
  completion entry waits for the token, an abort zero-fills the open burst, and
  the packet leaves the issue side only with its token.

**Result** (8 slots, start lane 0, payload B/clk and % of the RX-link ceiling):

| payload | L = 0 before → after | L = 16 before → after | L = 64 before → after |
|---|---|---|---|
| 64 B | 12.80 → **21.33** (100 %) | 12.80 → **21.33** (100 %) | 7.75 → **7.94** (37 %) |
| 256 B | 32.00 → **42.67** (100 %) | 32.00 → **42.67** (100 %) | 29.35 → **30.00** (70 %) |
| 1024 B | 51.20 → **56.89** (100 %) | 51.20 → **56.89** (100 %) | 51.20 → **56.89** (100 %) |
| 4096 B | 60.24 → **62.06** (100 %) | 60.24 → **62.06** (100 %) | 60.24 → **62.06** (100 %) |
| 65475 B | 62.78 → **63.82** (100 %) | 62.78 → **63.82** (100 %) | 62.78 → **63.82** (100 %) |

- Every payload size now runs at the RX-link ceiling while the slots cover
  the latency: 64 B packets up to L ≈ 16, 1 KB up to L = 64 (99 % at 128),
  ≥ 4 KB up to L = 128.
- At long latency small packets are still slot-bound (one-beat bursts, one B
  each): 64 B at L = 64 needs ~22 slots for line rate (see "Sizing").
- One-burst-at-a-time packets gain most: at N = 1, 64 B at L = 0 goes from
  12.80 to 21.33 B/clk.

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
beats per burst, no 4 KB crossing). Per packet, with its frame starting (first
RX beat) at f, P payload beats and W beats t[w]:

```
header beat:  h1   = max(f + 1, idle)             waits for the DMA's issue side
W beat w:     t[w] >= t[w-1] + 1                  one per clock
              t[w] >= h1 + 1 + w      (w < P)     payload beat w comes with RX beat w + 2
burst start:  t[first] >= B[k-N] + 1              a free slot (N in flight)
B:            B[k] = max(t[last] + 1 + L,         latency after the last W
                         t[last] + 2  (final),    final entry queued at S_FIN
                         B[k-1] + 1)              in order, one per clock
next frame:   f'   = t[P-1] + 1                   the clock after the last payload beat
DMA idle:     idle = t[last of packet] + 2        S_FIN, then S_IDLE
```

All 195 points (N = 1, 4 and 8) match within 0.32 %. `make perf` fails if any
point leaves the model by more than 1 %, and CI runs it. The model is not loose:
the pre-pipelining recurrence misses 167 of the 195 points on this RTL.

The Verilator UVM env's `uet_perf_test` measures independently, with UVM
agents and the same recurrence in SystemVerilog, for the `DMA_OUTSTANDING`
that `tb_top` builds (8). It runs in `make uvm` (4096 B, L = 16) and fails
above 2 % off. Its memory agent returns each B exactly L clocks after its
burst is done (AW and last W in), which differs slightly from the harness's
slave, so its numbers are its own. Spot checks at N = 8, each matching its
model to the reported digit:

| payload | lane | L | measured B/clk |
|---:|---:|---:|---:|
| 64 | 0 | 0 | 21.33 |
| 64 | 0 | 64 | 8.76 |
| 256 | 32 | 16 | 36.57 |
| 1024 | 0 | 128 | 56.57 |
| 4096 | 32 | 128 | 61.13 |
| 65475 | 0 | 64 | 63.82 |

## Results (start lane 0)

Payload B/clk, with % of the RX-link ceiling:

| payload | RX ceiling | N | L=0 | L=4 | L=16 | L=64 | L=128 |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 B | 0.50 | 1 | 0.33 (67 %) | 0.17 (33 %) | 0.06 (11 %) | 0.02 (3 %) | 0.01 (2 %) |
| | | 8 | 0.33 (67 %) | 0.33 (67 %) | 0.33 (67 %) | 0.12 (25 %) | 0.06 (13 %) |
| 64 B | 21.33 | 1 | 21.33 (100 %) | 10.67 (50 %) | 3.56 (17 %) | 0.97 (5 %) | 0.49 (2 %) |
| | | 8 | 21.33 (100 %) | 21.33 (100 %) | 21.33 (100 %) | 7.94 (37 %) | 4.05 (19 %) |
| 256 B | 42.67 | 1 | 42.67 (100 %) | 28.44 (67 %) | 12.19 (29 %) | 3.71 (9 %) | 1.92 (5 %) |
| | | 8 | 42.67 (100 %) | 42.67 (100 %) | 42.67 (100 %) | 30.00 (70 %) | 15.75 (37 %) |
| 1024 B | 56.89 | 1 | 56.89 (100 %) | 48.76 (86 %) | 31.03 (55 %) | 12.64 (22 %) | 7.06 (12 %) |
| | | 8 | 56.89 (100 %) | 56.89 (100 %) | 56.89 (100 %) | 56.89 (100 %) | 56.51 (99 %) |
| 4096 B | 62.06 | 1 | 62.06 (100 %) | 59.36 (96 %) | 50.57 (81 %) | 31.75 (51 %) | 21.22 (34 %) |
| | | 8 | 62.06 (100 %) | 62.06 (100 %) | 62.06 (100 %) | 62.06 (100 %) | 62.06 (100 %) |
| 9000 B | 63.38 | 8 | 62.94 (99 %) | 62.94 (99 %) | 62.94 (99 %) | 62.94 (99 %) | 62.94 (99 %) |
| 65475 B | 63.88 | 8 | 63.82 (100 %) | 63.82 (100 %) | 63.82 (100 %) | 63.82 (100 %) | 63.82 (100 %) |

**What still limits throughput:**
- **1 B payloads:** a 75 B frame is 2 RX beats, but the packet costs 3 clocks
  (header beat, then one W beat, then the DMA's idle clock before the next
  header beat), so 67 %.
- **The flush beat:** when `len mod 64 <= 54` (9000 B, 65475 B), the last
  payload beat lies wholly inside the frame's last RX beat and goes out as a
  flush beat after TLAST, one clock with no RX input per packet: 9000 B takes
  143 clocks for its 142 RX beats (99 %).
- **Long latency with small packets:** slots, not the issue side (see below).

**Unaligned starts** (lane 32) cost up to one extra beat per packet, plus an
extra burst whenever the packet then crosses a 4 KB page. At N = 8, L = 128:
4096 B at lane 32 gets 61.13 B/clk, 1024 B 44.64 B/clk.

The full sweep is in `dv/verilator/perf_<N>.csv` after `make perf`.
`python3 dv/verilator/perf_report.py dv/verilator/perf_*.csv --md` prints
every point.

## Sizing `DMA_OUTSTANDING`

A burst occupies a slot from its AW until its B, about `beats + L + 2` clocks.
To hide latency L, the slots must cover the bursts the issue side sends in that
time. Smallest N within 1 % of unlimited slots (from the model):

| payload | to hide L=16 | L=64 | L=128 |
|---:|---:|---:|---:|
| 64 B | 6 | 22 | 43 |
| 256 B | 4 | 12 | 22 |
| 1024 B | 2 | 5 | 8 |
| ≥ 4096 B | 2 | 2 | 3 |

The default of 8 hides up to L = 128 for ≥ 1 KB payloads and L = 16 for any
size. Each slot costs one 18-bit completion-queue entry, plus a counter bit per
doubling. The formal proof runs at 2. The simulation benches run at the default
8: the harness and the UVM random test fill all 8 slots. `make perf` runs at 1,
4 and 8.

## How the engine works (and stays correct)

- **Issue side** (`S_IDLE → S_AW → S_W → … → S_FIN → S_IDLE`):
  - A burst starts (`S_AW`) only with a free slot and no abort: AWVALID and the
    first W beat in the same clock, AWADDR / AWLEN latched.
  - `S_W` holds the burst until both its AW (`aw_pend` clear) and its last W
    beat are in. Once raised, the AW is held until accepted, even if the frame
    aborts.
  - Then the next burst, or `S_FIN` after the packet's final burst.
- **End token** (`tok_v`, `tok_a`): set by the parser's `frame_end` /
  `frame_abort` pulse, which can come in the descriptor cycle (a zero-length
  packet) or any time up to `S_FIN`; cleared when the packet leaves.
- **`S_FIN`:** the final burst's completion entry waits for the token.
  - A truncated frame can deliver every payload beat, the last one short, and
    only turn out short at its RX TLAST, after the DMA wrote it; the token
    says so before the entry is queued.
- **Completion queue:** one entry per burst, {final, aborted, PSN}. B responses
  pop it in order, and a final, non-aborted entry commits its PSN one clock
  later. BREADY is high only while the queue holds an entry, so the final B
  can't overtake its entry.
- **Abort:** the burst in progress completes zero-filled and the final entry
  carries the abort. An abort with no burst open issues no more bursts, so the
  packet never commits. No ACK goes out either way, so the sender retransmits.
- **Zero-length packets** (`S_Z`) wait until nothing is in flight and their
  token is there, then commit, to keep commit order.
- **Status:** `desc_ready` (issue side idle) gates the parser's header beat.
  `busy` (anything in flight) drives `STATUS.ACTIVE`, so software still sees
  the bridge busy until every write has completed.
- **Slave models must accept W before AW.** Every bench's memory slave (cocotb
  `AxiMemSlave`, the C++ harness, both UVM memory agents) buffers W beats until
  their AW is queued, and owes a B once a burst has both.

Verified by:
- **Formal (`make formal`, `MAX_OUT = 2`):** AXI rules with AW and W
  independent (W may lead AW, one AW per burst, exact WLAST, next burst only
  after both), the in-flight bound, per-packet beat accounting, AWLEN <= 63 in
  every state, and the completion queue equal to a spec-level shadow queue, so
  commits are exactly the in-order final, non-aborted B responses. The
  environment drives `frame_end` / `frame_abort` exactly as the parser
  produces them, and the parser proof shows it does: one end per accepted
  packet, in the first clock its input and payload are both done, abort exactly
  for a short frame. Proved unbounded, all covers reached (including W ahead of
  its AW, AW and first W in one clock, AW after its burst's WLAST, all slots
  busy, an abort before a burst, the final burst waiting for its frame end, a
  zero-length packet behind bursts, a commit while the next packet issues).
- **Simulation:** the cocotb directed + random benches, both UVM environments,
  and the C++ harness at 100 % of coverable points.
- **Fill every slot:** the harness's outstanding-burst scenario (one-beat
  bursts with a 64-clock B latency, all 8 slots) and the UVM random test (B
  delay up to 48 clocks, reaches 8 on some seeds).
