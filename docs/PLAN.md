# Build & verification plan — uet_axi_bridge

Minimal UET → AXI4-MM bridge. This is the living plan; it records what is built
and what remains. It expands the original handoff plan to match the workspace
DV standard (`../DV_STANDARDS.md`).

## 1. Objective & scope

Synthesizable SystemVerilog bridge: Ethernet MAC (512-bit AXI4-Stream) → host
memory (512-bit AXI4-MM master). v1 is deliberately minimal:

- **Protocol subset:** UET AI Base Profile, Reliable Unordered Delivery (RUD),
  RDMA-Write only.
- **Simplifications:** single Packet Delivery Context (PDC), single Memory
  Region (MR) via CSRs, no Transport Security Sublayer (TSS/AES-GCM), static
  entropy (no congestion spraying).
- **Out-of-order placement:** exploit RUD — write each packet's payload directly
  to `mr_base + ses.offset` over AXI4-MM, with no payload reorder buffer.

## 2. Interfaces

- **RX** `s_axis_rx_*`: 512-bit AXI4-Stream, one packet per beat boundary
  (packet starts on byte 0 of a beat).
- **TX** `m_axis_tx_*`: 512-bit AXI4-Stream (UET ACK frames).
- **Host memory** `m_axi_*`: 512-bit AXI4-MM write master. `awsize=3'b110`
  (64 B/beat), `awburst=2'b01` (INCR); respects the 4 KB boundary rule.
- **Control** `s_axil_*`: 32-bit AXI4-Lite slave.

Single clock `clk`, active-low synchronous reset `rst_n`.

## 3. Module plan & status

| # | Module | Role | Status |
|---|--------|------|--------|
| 1 | `uet_pkg.sv` | structs, offsets, opcodes, CSR offsets, constants | **done** |
| 1 | `uet_csr.sv` | AXI4-Lite CSR block | **done** |
| 2 | `uet_rx_parser.sv` | outer + UET PDS/SES parse, validation, write descriptor, payload realign + stream (backpressure) | **done** |
| 2 | — payload realignment | fixed 2-beat barrel shift onto byte-0 | **done** (in parser) |
| 3 | `uet_axi_dma_wr.sv` | AXI4-MM write engine: AW/W/B, lane shift, 4 KB split, `wstrb`, up to `DMA_OUTSTANDING` (8) bursts in flight, in-order commits | **done** |
| 4 | `uet_pds_tracker.sv` | PSN sliding-window scoreboard (parametric `WIN`, 256 in the bridge), cumulative ACK advance | **done** |
| 4 | `uet_tx_framer.sv` | build + send 64 B UET ACK frames (swap MAC/IP/UDP, SACK bitmap) | **done** |
| — | `uet_axi_bridge.sv` | top-level structural wrapper | **done** (all six modules wired) |

### Done — Step 1 (CSR) & Step 2 (parser)

- `docs/register_map.md`: CSR map + bit-accurate 74-byte prologue (outer 42 B +
  PDS 8 B + SES 24 B) with v1 simplifications spelled out.
- `uet_pkg.sv`: header byte offsets, expected constants, CSR offsets, the fixed
  AXI encodings and the `wr_desc_t` write descriptor.
- `uet_csr.sv`: AXI4-Lite slave (AW/W/B/AR/R), byte-strobe writes, W1C sticky
  error bits, RX packet counter, soft reset, `ID` register.
- `uet_rx_parser.sv`: captures beat 0, decodes the prologue at beat 1, validates
  (EtherType/proto/UDP port/PDS type/SES opcode = format; `rkey` vs `MR_RKEY`;
  `offset+len ≤ MR_LEN` bounds), emits a one-cycle write descriptor + the outer
  header (for the ACK), then realigns the payload (fixed 2-beat barrel shift so
  payload byte 0 lands on byte lane 0) and streams it with backpressure. A new
  packet is admitted only when the DMA's issue side is free (earlier packets'
  bursts may still await their B).

### Done — Step 3 (payload DMA)

`uet_axi_dma_wr` latches the descriptor and the byte-0-aligned payload stream and:

- computes `target_addr = {MR_BASE_HI, MR_BASE_LO} + ses.offset`;
- left-shifts the payload by `addr[5:0]` to land on the correct byte lanes and
  masks the lead/tail lanes with `wstrb`;
- splits the transfer so no INCR burst crosses a 4 KB boundary (one AW/W/B burst
  at a time);
- pulses `commit_{valid,psn}` on the final B so the scoreboard advances.

### Done — Step 4 (ACK path)

- `uet_pds_tracker`: `bitmap[255:0]` anchored at `base_psn`; on a committed write
  it sets bit `psn - base_psn` and advances `base_psn` across the contiguous run
  of leading 1s, pulsing `ack_valid` with the new cumulative PSN + SACK bitmap.
  `base_psn` (re)loads from `BASE_PSN` on soft reset.
- `uet_tx_framer`: stores the peer's outer header and, on each scoreboard update,
  emits one 64 B UET ACK (src<->dst MAC/IP/UDP-port swapped) carrying the
  cumulative ACK PSN and the low 16 B of the SACK bitmap. Requests coalesce.

## 4. Verification plan

OSS gate = cocotb on Icarus (cocotb 1.9.2), hand-rolled BFMs. Phases:

1. **CSR smoke** — write/read all registers, reset defaults, ID. ✅
2. **RX validation** — accept a well-formed packet (RX_PKT_CNT++), reject bad
   `rkey` (RKEY_ERR), reject out-of-bounds (BOUNDS_ERR), soft reset. ✅
3. **Single in-order RDMA-Write** — 1 B / 63 B / 64 B / 256 B / 1000 B payloads;
   exact placement checked against a cocotb AXI4-MM memory model, plus a
   well-formed ACK frame with swapped addressing. ✅
4. **Out-of-order delivery** — a 4 KB message as four 1 KB packets arriving
   PSN 3 → 1 → 4 → 2 (base_psn=1); zero-copy placement at the right offsets and
   cumulative-ACK sequence `1, 2, 2, 5` (clean advance after PSN 2). ✅
5. **Corner cases** — 4 KB-boundary split (≥2 bursts), unaligned offsets
   (wstrb lanes, neighbours untouched), invalid R_Key, out-of-bounds offset,
   AW/W-ready + RX backpressure. ✅

Implemented across `dv/cocotb/test_uet_bridge.py` (phases 1–2, 5) and
`dv/cocotb/test_uet_ack.py` (phases 3–4): 14 tests, all green via `make regress`
(`test_rx_bounds_wrap` and `test_rx_iplen_mismatch` added with the RX-parser
formal work, see below; `test_csr_live_status` with the `EXP_PSN` /
`COMMIT_CNT` registers).

Done since, per `../DV_STANDARDS.md`:

6. **Randomized stress** — `make stress` (`dv/cocotb/test_uet_stress.py`): long
   seeded streams of mixed valid / wrong-R_Key / out-of-bounds writes checked
   against a Python golden memory image and a PSN-scoreboard model (cumulative
   ACK sequence), plus RX_PKT_CNT and the sticky error flags. Deterministic
   per seed; `make stress SEED=<n> STRESS_N=<pkts>` overrides the env case.
7. **Coverage** — `make coverage` (`dv/verilator/sim_main.cpp`, Verilator
   `--coverage`): a hand-rolled C++ harness replays the directed + out-of-order
   + a short random scenario and emits `coverage.info` (lcov) at the repo root.
   Besides the directed / OOO / random replay, the harness drives the
   live-status CSRs, truncated frames (abort) under AW / W / B / TX / RX
   back-pressure, a high memory region (base `0xFFFF_FFFF_FFFF_0000`) with PSN
   wrap-around, all-ones / all-zeros junk frames, CSR full-range values and
   unaligned addresses, every BRESP value, the largest legal packet (65475 B
   at lane 63 = 1025 beats; one byte more is rejected), large packets above
   32 KB, and PSN-window releases of 255 and 256.

   **Coverage is judged per point** (`dv/verilator/cov_report.py`), not by the
   lcov line figure: the lcov view folds a signal's toggle bits into its
   declaration line and calls it hit when any bit toggles. Result: **100 % of
   coverable points** — line 84/84, branch 94/94, toggle 4909/4909 — with 145
   points waived by 25 entries in `dv/verilator/coverage_waivers.txt`. Each
   waiver was checked before it was written and states its evidence:
   - constant protocol fields (AWBURST INCR, AWSIZE 64 B, AXI-Lite B/RRESP
     OKAY, reserved STATUS[31:4]) — RTL ties them off;
   - 64-byte alignment zeros (`alignbase` / `g_byte` / `burst_start_addr`
     [5:0]);
   - SACK / bitmap bit 0 — proved by the tracker's in-RTL `assert (!bitmap[0])`;
   - frame byte counter [32:17] (33 bits so it cannot wrap);
   - CSR packet counters [31:9] (need > 511 packets between soft resets);
   - the three FSM `default:` arms — formal proves `state <= S_DONE` /
     `state <= S_ABORT`, and the framer's 1-bit state is fully decoded.
   `cov_report.py` fails `make coverage` when a waiver matches no point or a
   waived point is hit (stale waiver), so waivers can't silently outlive the
   reason for them. Mutation-checked: the scoreboard without gap release fails
   the window release check, a CSR that never sets `TRUNC_ERR` fails the abort
   check.

   DMA counter widths (RTL, Dec 2026): the DMA's beat and burst counters are
   sized to its contract, `s_desc.length <= MAX_PAYLOAD` (65475 B, `uet_pkg`;
   the largest payload the parser's 16-bit IPv4 total-length check admits):
   `len_q` 16 bits, `total_beats` / `pl_beats` / `g` / `beats_rem` 11 bits
   (≤ 1025 beats), `burst_rem` / `burst_beats` / `beats_to_4k` / `beats_left`
   7 bits (≤ 64), `end_pos` / `g_byte` 17 bits (were 32 / 8 / 64 bits). The
   contract is closed on both sides by formal: the parser proves every
   descriptor's length is ≤ `MAX_PAYLOAD` with the length unconstrained (job
   `uet_rx_parser_len`; the 65475 cover is reached, so the bound is tight;
   it fails with the IPv4 length check removed), and the DMA control job,
   at `FV_DMA_MAXLEN = 65475`, proves the 11-bit counters equal the 32-bit
   reference counts. Every bit of the narrowed counters toggles in
   `make coverage`, so their 11 former waivers (198 points) are gone. This
   replaces the Dec 16 deadness proofs (PR #15), which kept the wide
   registers and proved their high bits zero.

8. **Formal** — `make formal` (`dv/formal/`, yosys + yosys-smtbmc + z3): BMC,
   k-induction (unbounded proof) and cover for four blocks (seven jobs).
   - `uet_csr` (`fv_uet_csr.sv`): a legal AXI4-Lite manager is assumed; proved
     — reset values, B/R held and stable until accepted, OKAY responses,
     `AWREADY == WREADY`, exactly one B per write / one R per read with at most
     one of each outstanding, a presented request is accepted within one idle
     cycle, byte-strobed register writes land exactly and registers otherwise
     hold, `CTRL.soft_reset` is a one-cycle pulse, reads return the register
     value at acceptance (`ID`, unmapped → 0).
   - `uet_pds_tracker` (`fv_uet_pds_tracker.sv`): a symbolic PSN tracked by an
     independent model proves, for every PSN — SACK bit set iff committed, the
     cumulative ACK never moves past an uncommitted PSN, committing the oldest
     missing PSN always advances it, out-of-window commits are no-ops, one ACK
     per commit, soft reset reloads `BASE_PSN`; in-RTL `ifdef FORMAL`
     invariants pin `ack_cum_psn == base_psn`, `ack_sack ==` the live window,
     window bit 0 always clear. Proved on a `WIN = 32` instance of the
     parametric RTL (`make formal FV_WIN=64` also passes, ~2 min); the bridge's
     `WIN = 256` is out of z3's reach.
   - `uet_axi_dma_wr` — properties in `dv/formal/uet_axi_dma_wr_props.svh`
     (`include`d by the RTL under `ifdef FORMAL`, since Yosys 0.33 has no
     hierarchical references); environment in `fv_uet_axi_dma_wr.sv` (AXI4
     slave with free AWREADY/WREADY back-pressure and B only after WLAST,
     AXI4-Stream payload source, descriptor only while idle, length ≤ 65475 B
     — the largest legal payload — for the control job, ≤ 256 B for the data job).
     Two jobs:
     - *control* (payload pinned to 0 — it never steers control): AW/W held
       stable until accepted; AWSIZE 64 B / INCR, AWLEN ≤ 63; no burst
       crosses 4 KB; one burst in flight (next AW only after B); exactly
       AWLEN+1 W beats with WLAST on the last; every beat strobes ≥ 1 byte;
       bursts address-contiguous from the descriptor address; `busy` exactly
       while a commit is owed; one commit per descriptor, after the last B,
       with its PSN, after exactly ⌈(addr%64+len)/64⌉ W beats and ⌈len/64⌉
       payload beats; never over-pulls payload.
     - *data* (`FV_DMA_DATA`, payload values free, length ≤ 256 B): WSTRB lane
       j of the span is set iff `addr ≤ base+j < addr+len`; any strobed W byte
       in lane k equals payload byte `64g + k − addr%64` (from the current or
       previous payload beat; the carry register is shadowed). With the
       contiguous-burst result this is "payload byte i lands at addr + i".
   - All covers reachable; mutation-checked (dropping the CSR's
     "no AR while R pending" guard, a popcount advance, a missing window check,
     a 4 KB off-by-one, an early WLAST, committing without waiting for B, an
     unstrobed first byte and a carry shift off by one byte are each caught).
   - `uet_rx_parser` — properties in `dv/formal/uet_rx_parser_props.svh`,
     environment in `fv_uet_rx_parser.sv` (RX AXI4-Stream source with free
     header bytes and sizes, free payload back-pressure, MR CSRs stable while
     the parser is busy). Proved: status pulses and descriptor only on a
     beat-1 handshake and mutually exclusive; `rx_pkt_inc == m_desc_valid ==`
     format (incl. IPv4 total length == 60 + ses.length) & R_Key match &
     `offset + length <= MR_LEN` in 65 bits; descriptor = `{MR_BASE + offset,
     length, PSN, MSG_ID}` decoded byte-wise; payload stream stable until
     accepted, only for an accepted packet, exactly ⌈length/64⌉ beats, TLAST
     on the last, TKEEP exact. For whole frames (the MAC delivers 14 + IPv4
     length bytes): the payload is fully out before the next packet, and
     every kept output byte (lane arbitrary) is packet byte 74 + 64j + k.
     Mutation-checked: realign off by a byte, TLAST off by one, `rkey_err`
     without the format gate, beat-1 payload dropped, empty TKEEP on an exact
     64 B tail, a 64-bit bounds sum, no IPv4 length check.
   - `uet_rx_parser_len` — the same parser with `-D FV_RX_LENONLY`: only the
     in-RTL assert that every descriptor's length is ≤ `MAX_PAYLOAD` (65475),
     with no length assumption at all (any frame, any `ses.length`, any IPv4
     total length). It is the parser half of the DMA's counter-width
     contract. The 65475 cover is reached (the bound is tight); it fails
     with the IPv4 length check removed.
   - The parser proof found two RTL bugs (fixed, each with a cocotb test that
     failed before the fix): **bounds wrap** — `offset + length` was summed in
     64 bits, so `offset = 2^64 - 0x100` passed and the DMA wrote below
     `MR_BASE` (`test_rx_bounds_wrap`); **length deadlock** — a packet whose
     `ses.length` exceeds its real payload was accepted at beat 1, the parser
     ran out of input, and the DMA waited forever for the rest, blocking all
     later packets until soft reset. Packets whose IPv4 total length disagrees
     with `60 + ses.length` are now dropped as malformed
     (`test_rx_iplen_mismatch`).
   - Runtime ≈ 8 min for all five jobs. The DMA and parser jobs need smtbmc
     `--noincr`: z3 4.8.12 in incremental mode is far slower on them.

9. **Waves** — `WAVES=1` on the cocotb bench dumps a per-test VCD of the whole
   design (`dv/waves/wave_dump.sv`, own `wave_build/`); `dv/waves/` holds a
   generated, grouped GTKWave session per directed test, plus `vlt.gtkw` for
   the Verilator harness FST trace (`make trace`). `make wave-check-all` (in
   `make ci` and CI) re-dumps every test and checks that each session's signals
   exist, that the test's key handshakes happen (minimum edge / change counts
   per test), and, with `gtkwave` + `xvfb-run`, that GTKWave resolves every
   trace headless.

10. **Live-status CSRs** — `EXP_PSN` (`0x24`, the scoreboard's live
    next-expected PSN) and `COMMIT_CNT` (`0x28`, packets fully written and
    ACKed, cleared by soft reset). Formal: reads return the value at
    acceptance; both counters count each pulse once and clear on soft reset
    (mutation-checked: soft reset keeping the count, counting accepts instead
    of commits, `EXP_PSN` returning `BASE_PSN`). cocotb:
    `test_csr_live_status`.

11. **Truncated-frame abort** — the parser counts each frame's real bytes
    (TKEEP on the TLAST beat); an accepted frame that ends before
    `74 + length` bytes is emitted as far as it goes, then the parser holds
    `pl_abort` until the DMA is idle and pulses `trunc_err` (`STATUS[3]`).
    The DMA, once aborted, sends the beats it was waiting for as zero-strobe W
    beats (a beat already presented keeps its strobes; an AW already
    presented completes), issues no burst after the next B, and skips the
    commit: no ACK, so the sender retransmits. Formal: `uet_rx_parser_any`
    (no well-formed assumption) proves `trunc_err` exactly for short accepted
    frames, no input / output while aborting, the abort held until the DMA is
    idle and released after, and that the parser is idle again only once
    the payload is out or aborted; the DMA job proves no commit and no new AW
    after an abort, no waiting on payload, and AXI stability across it.
    Mutation-checked (parser: no abort after a short flush, TKEEP ignored,
    abort released early, short check off by a byte; DMA: zero-filling a
    presented beat, committing, more bursts, waiting on payload). cocotb
    `test_rx_truncated_frame`: three cut points, with and without AXI
    back-pressure; it hung the bridge before.

12. **UVM** (`dv/uvm/`, `make uvm`, `make uvm-vcs`, `make uvm-vcs-vlt`) — two
    benches with the same reference model: one on Verilator `--timing` +
    uvm-core (split files), one single-file env for VCS (constrained-random
    items, covergroups, interface SVA, UVM register model with hw-reset and
    bit-bash). Random mixes of good and reject / abort packets (bad R_Key,
    out of bounds, wrapping offset, IPv4 length mismatch, truncated then
    retransmitted, long frame, runt, not UET, duplicate PSN), out-of-order PSN
    groups and random back-pressure on every channel; checks every written
    byte, completeness, the ACK sequence against the PSN-window model, AXI
    rules and the final CSRs. Mutation-checked (DMA carry shift, no gap
    release, R_Key check removed, ACK PSN off by one, zero-fill WDATA). The
    VCS env runs on Verilator in CI; it has not been run on VCS itself here.
    The interface SVA found that zero-fill beats took WDATA from the unheld
    payload bus (W changed under WVALID with WREADY low); fixed (WDATA = 0 on
    zero-fill beats), and the DMA formal job now leaves TDATA free while TVALID
    is low so the W-stability proof covers it (it fails on the old RTL).

Resolved edge: the DMA's beat counters can't wrap. They are 11 bits, sized
to the DMA contract (length ≤ 65475 B, so ≤ 1025 beats), which the parser
guarantees on the wire and formal proves on both sides (§7, DMA counter widths).

13. **Throughput study** (`make perf`, `docs/THROUGHPUT.md`) — the Verilator
    harness's `+perf` mode sweeps payload length × start lane × AXI B latency
    with every ready high and times commits (ACK to ACK). The measured rate
    matches a single-outstanding DMA model, clocks/packet = W beats + bursts ×
    (2 + L) + 3, at all 65 points (within 0.15 %); `perf_report.py` fails
    `make perf` if a point leaves the model by > 1 %, and CI runs it. The UVM
    env's `uet_perf_test` measures the same rate independently (UVM agents, a
    fixed B latency counted from each burst's last W) and fails > 2 % off.
    Finding: the DMA, not the RX link, limits throughput everywhere —
    ≥ 4 KB payloads reach 91–97 % of the link ceiling at B latency ≤ 4 clocks
    but ~50 % at 64; small payloads are far below it. A DMA with ~4 bursts
    outstanding would recover 2–3× for ≥ 1 KB payloads at tens of clocks of B
    latency; small-packet line rate needs much deeper pipelining.

14. **Bursts in flight** (`DMA_OUTSTANDING`, default 4; `docs/THROUGHPUT.md`)
    — built after the study: the DMA's issue side no longer waits for B; an
    in-order completion queue {final, aborted, PSN} per burst turns each
    packet's final B into its commit, so commits keep descriptor order. The
    final burst's entry waits (`S_FIN`) until the parser closes the frame or
    aborts it (a truncated frame can deliver every payload beat and only turn
    out short at RX TLAST — the cocotb truncated-frame test caught the first
    version committing it). Gain: ≥ 4 KB payloads at 96–98 % of the link up to
    B latency 128 (from 21–62 B/clk), 1 KB 4× at L = 64. `make perf` sweeps
    N = 1 and 4 against an executable timing recurrence (130 points within
    0.44 %; fails > 1 %); UVM `uet_perf_test` agrees to the digit. Formal at
    `MAX_OUT = 2`: AXI rules with the in-flight bound, completion queue equal
    to a spec-level shadow queue (commits = in-order final non-aborted Bs),
    unbounded, 11 covers; mutants (one burst too many, commit ignoring abort,
    final entry at its last W) fail. The cocotb and C++ memory models now
    accept any number of outstanding bursts; the C++ harness fills all four
    slots (incl. an abort before a tail burst's AW, a frame open after its
    payload, a zero-length packet behind bursts) and stays at 100 % of
    coverable points; the UVM random test's B delay goes up to 48 clocks so
    it fills them too.

15. **`DMA_OUTSTANDING` default 4 → 8** — parameter only: 1 KB payloads now
    keep 90 % of the link up to B latency 128 (from 28 to 51 B/clk), 256 B
    and 64 B double at L = 64. `make perf` sweeps N = 1, 4, 8 (195 points,
    model within 0.44 %); the coverage harness fills all 8 slots, with PSNs
    0xFFF8.. so every queue entry's PSN bits toggle, and stays at 100 % of
    coverable points. UVM `tb_top` builds 8. Formal stays at `MAX_OUT = 2`.

16. **Parser ↔ DMA pipelining** (`docs/THROUGHPUT.md`) — removes the fixed
    per-packet cost that kept small packets at 60–75 % of the link even with no
    B latency. The DMA starts a burst with AWVALID and its first W beat in one
    clock and tracks AW and W independently (W may lead AWREADY; next burst
    once both are in; AWADDR / AWLEN latched). The parser takes the next
    header beat as soon as the DMA's issue side is idle (`desc_ready`) and
    reports each accepted frame's end with `frame_end` / `frame_abort`
    pulses, held in a one-entry token in the DMA: the final burst's completion
    entry waits for it (`S_FIN`), an abort zero-fills the open burst, a
    zero-length packet commits with it. `frame_open`, `pl_abort`, the parser's
    `S_ABORT` and the DMA's `issue_busy` are gone. Gain at 8 slots: every size
    at the RX-link ceiling while the slots cover the latency (64 B 12.80 →
    21.33 B/clk up to L = 16, 256 B 32.00 → 42.67, 1 KB 51.20 → 56.89 up to
    L = 64). `make perf`: new recurrence, 195 points within 0.32 % (the old
    one misses 167); UVM `uet_perf_test` carries it too. Every memory slave
    model (cocotb, C++, both UVM agents) accepts W before AW. Formal: DMA props
    rewritten (independent AW/W, one AW per burst, exact WLAST, frame-end
    contract as the environment, AWLEN <= 63 in every state — the evidence
    for the new AWLEN[7:6] coverage waivers), parser props gain the
    frame-end contract (once per accepted packet, the first clock input and
    payload are both done, abort exactly for a short frame) and the header
    beat only while `desc_ready`. Also restores the DMA data job's strobe and
    byte-placement asserts, which PR #19 dropped by mistake (its BMC base
    case is now depth 4, >= its induction depth). Mutants caught: commit
    ignoring abort, final entry before the token, a burst start ignoring the
    slot count (by induction), next burst before the AW is in, WLAST off by
    one on a burst's first beat, no frame end after a dropped tail, header
    beat ignoring `desc_ready`. Harness: 4 KB packets under W throttle so the
    7-bit burst counter's top bit toggles; still 100 % of coverable points.

17. **NACKs** (`docs/register_map.md`, TX frame section) — the bridge NACKs
    R_Key and bounds rejects (addressed to the rejected packet's own sender,
    with its PSN), truncated frames (`frame_psn` from the parser) and commits
    ahead of the PSN window (tracker `oow_valid`: written, not recorded; a
    duplicate behind the window is still only re-ACKed). Frame: the ACK layout
    with PDS type NACK (`0x40`), the reason in byte 43, the NACKed PSN in
    bytes 46..47, the live cumulative PSN + SACK. One NACK slot in the framer;
    a pending NACK goes before a pending ACK; a NACK that finds the slot taken
    (or loses a same-clock collision with another source) is dropped and
    counted. CSRs: `CTRL.NACK_DIS` (bit 2, reset 0: NACKs on), `NACK_CNT`
    (0x2C: `[15:0]` sent, `[31:16]` dropped). The framer now captures each
    frame's outer header at its start: before, the ACK frame read the live
    stored header, which an accepted packet can overwrite while TX is stalled
    (TDATA changed under TVALID: an AXI4-Stream violation, found by the new
    framer proof). DV: cocotb `test_nack` (16 tests) + truncation NACKs + the
    stress model's NACK sequence; C++ harness (both NACK counters wrapped, the
    collision, drops under a held TX; 100 % of coverable points); both UVM
    envs predict NACKs (new `PK_AHEAD` kind; abort test at 10 % TX ready so
    NACKs drop; `NACK_CNT` sent + dropped exact); formal: new `uet_tx_framer`
    job (AXI4-Stream stability, NACK slot taken / dropped / sent exactly once,
    no lost ACK update, arbitration, header as of the frame's start), tracker
    OOW NACK exact, parser `frame_psn`, CSR NACK counters and `NACK_DIS`.
    Mutants caught: frame from the live header (pre-PR behaviour), drop while
    the slot frees, ACK before a pending NACK, a NACK frame clearing the ACK
    request, the tracker NACKing duplicates, the drop counter counting one per
    clock, swapped R_Key / bounds codes (UVM). An extra PSN register in the
    parser was removed when its mutant survived simulation: the PSN bytes stay
    in beat 0 (`d0`) for the whole frame, and the proof shows the header
    decode is the frame's PSN at its end.

## 5. Open points

- **`UET_UDP_PORT`** — *resolved.* Set to `0x12B9` (4793), the IANA-registered
  "uet" UDP destination port (assignee: Ultra Ethernet Consortium, registered
  2025-06-16; RoCEv2 is 4791 for contrast). The parser, the formal env, both
  UVM environments, the cocotb BFM and the Verilator coverage harness all use
  it; the two UVM "not-UET" rejection cases use `0x12BA` (one off, still a
  format reject).

- **PSN width** — *settled at 16-bit on the wire for v1* (scoreboard window
  256). A 16-bit PSN gives a 65536-sequence space against a 256-entry window —
  ample headroom for single-PDC v1 — and the 256-bit SACK already supersets the
  spec's 64-bit one. Matching the exact UEC on-wire PSN field width (not stated
  in the public secondary sources) is a deliberate vNext redesign, not a tweak:
  it would shift every header byte offset after the PSN field and ripple through
  all six modules, both UVM envs, the four formal jobs and the golden models.

- **Aborted packets may leave partial writes** — *by design, no action.* The
  bytes a short frame carried (plus zero-strobe beats that write nothing) may
  sit in the target range. RDMA-Write semantics allow it (the buffer is
  undefined until the ACK) and the retransmission overwrites it. A
  store-and-forward design would avoid it at the cost of a packet buffer.

- **UET header layout** is a documented v1 subset modeled on the public UET
  structure (PDS precedes SES; per-packet PSN; SES carries opcode / msg-id /
  rkey / offset / length). The exact UEC 1.0/1.1 bit layout is behind the
  consortium's terms; see `docs/register_map.md` for exactly what is modeled.
  Nothing further is actionable without the specification itself.
