# uet-axi-bridge — repo guidance

Minimal **UET → AXI4-MM** RTL bridge: an Ethernet MAC's 512-bit AXI4-Stream RX
carries Ultra Ethernet Transport (UET) RUD **RDMA-Write** packets; the bridge
parses them and writes the payload into host memory over a 512-bit AXI4-MM
master, then returns UET ACKs on the TX stream. Control is an AXI4-Lite CSR
block. This inherits the workspace SOPs in `../CLAUDE.md` and the DV standard in
`../DV_STANDARDS.md`.

> **Not for use in real hardware as is** — a DV/research model, *modeled on* UET
> and AMBA AXI, not a compliant implementation. See `docs/register_map.md`.

## Layout

```
rtl/        uet_pkg.sv, uet_csr.sv, uet_rx_parser.sv, uet_axi_bridge.sv (top)
dv/cocotb/  cocotb directed bench (bfm.py, test_uet_bridge.py) — Icarus
dv/formal/  yosys-smtbmc proofs (fv_*.sv harnesses, <module>_props.svh)
dv/waves/   WAVES=1 dump module, per-test GTKWave sessions, wave_check.py
dv/verilator/ Verilator coverage harness (sim_main.cpp); `trace` = FST build
dv/uvm/     verilator/ UVM env (Verilator --timing + uvm-core); vcs/ one-file UVM env for VCS
docs/       register_map.md (CSR + header layout), PLAN.md (build/verify plan), THROUGHPUT.md
metrics/    dv-swarm-kit collector + dashboard (metrics.json repo-owned; metrics.db + dashboard.html committed)
```

## Standard targets (run from repo root)

| Target | What it does |
|--------|--------------|
| `make lint` | Verilator `--lint-only -Wall` on `rtl/` |
| `make sim` | cocotb directed bench on Icarus (`dv/cocotb`) |
| `make regress` | `lint` + `sim` — the fast CI gate |
| `make stress` | randomized cocotb bench vs. a Python golden model (`dv/cocotb/test_uet_stress.py`) |
| `make coverage` | Verilator `--coverage` C++ harness (`dv/verilator/`) → `coverage.info` (lcov) + `cov_report.py`: 100 % of coverable line/branch/toggle points, waivers in `dv/verilator/coverage_waivers.txt`; fails on a stale or unmatched waiver |
| `make formal` | yosys-smtbmc + z3: BMC + k-induction + cover on `uet_csr`, `uet_pds_tracker`, `uet_axi_dma_wr` (control + data jobs), `uet_rx_parser` (whole frames + any frame + length bound), `uet_tx_framer` (`dv/formal/`) |
| `make waves` / `make wave-<t>` | cocotb `test_<t>` with a VCD dump (`dv/cocotb/wave_build/test_<t>.vcd`), checked against `dv/waves/<t>.gtkw`, GTKWave opened if `DISPLAY` (`waves` = `ooo_delivery`) |
| `make wave-check-all` | dump + check all 16 sessions, no GUI (headless GTKWave load if `gtkwave` + `xvfb-run`) |
| `make trace` | Verilator harness with `--trace-fst` → `dv/verilator/trace.fst`, checked vs `dv/waves/vlt.gtkw` |
| `make perf` | throughput sweep (payload × start lane × B latency) in the Verilator harness at `DMA_OUTSTANDING` = 1, 4 and 8 (`PERF_OUTS`) → `dv/verilator/perf_<N>.csv`; `perf_report.py` fails if any point leaves the DMA timing recurrence by > 1 % (`docs/THROUGHPUT.md`) |
| `make uvm` | UVM env on Verilator ≥ 5.030 + Accellera uvm-core (`dv/uvm/verilator`, smoke/err/abort/perf/rand × `SEEDS`) |
| `make uvm-vcs` | single-file UVM env `dv/uvm/vcs/uet_uvm_tb.sv` on Synopsys VCS (`COV=1` for `-cm` + urg); `n/a` without `vcs` |
| `make uvm-vcs-vlt` | that same file on Verilator + uvm-core (portability check) |
| `make ci` | `regress` + `coverage` + `formal` + `wave-check-all` + `uvm` + `uvm-vcs` + `uvm-vcs-vlt` |
| `make metrics` / `make dashboard` | shared `dv-swarm-kit` collector: run+time `METRICS_FLOWS` (`.claude/swarm.env` = `regress coverage formal`), parse the real artifacts → `metrics/metrics.db`, render `metrics/dashboard.html`. **Reporting only — never on the gate.** Repo specifics in `metrics/metrics.json` |
| `make clean` | remove build artifacts |

## Status (v1 datapath complete)

Done and green (`make regress`, 16 cocotb tests): `uet_pkg`, `uet_csr`
(AXI4-Lite), `uet_rx_parser` (parse + validation + realign + payload stream),
`uet_axi_dma_wr` (AXI4-MM write: lane placement, 4 KB split, `wstrb`,
up to `DMA_OUTSTANDING` = 8 bursts in flight, in-order commits), `uet_pds_tracker` (256-bit PSN scoreboard), `uet_tx_framer`
(ACK / NACK frames), and the top wiring all six. Verified: CSR, RX validation, in-order
placement (1 B–1000 B), unaligned offsets, 4 KB split, backpressure, in-order
ACK + address swap, out-of-order delivery (PSN 3→1→4→2), wrapping-offset bounds
error, IPv4/SES length mismatch, live-status CSRs (`EXP_PSN`, `COMMIT_CNT`), truncated-frame abort (3 cut points,
± AXI back-pressure).

Also green: `make stress` (seeded random cocotb bench vs. a Python golden
memory + PSN-scoreboard model) and `make coverage` (Verilator `--coverage` C++
harness in `dv/verilator/`, `coverage.info`/lcov at repo root; 100 % of
coverable points with reviewed waivers).

Also green: `make formal` — unbounded proofs (k-induction) for the CSR AXI4-Lite
slave + register semantics and the PSN-scoreboard invariants (tracker proved at
`WIN = 32`; the RTL is parametric, the bridge uses 256), and the DMA write
engine (AXI4 write-master rules, 4 KB split, packet accounting; exact WSTRB +
byte placement with free payload), and the RX parser (framing, accept/status
incl. 65-bit bounds + IPv4 length check, descriptor decode, payload beats /
TKEEP / bytes for whole frames; every descriptor <= `MAX_PAYLOAD` for any
input, job `uet_rx_parser_len`), all covers reached. The DMA's counters are
sized to that contract (11-bit beat, 7-bit burst); its control job proves them
equal to 32-bit reference counts.

Truncated frames: the parser counts real frame bytes and pulses `frame_end`
with `frame_abort` (= `trunc_err`, `STATUS[3] TRUNC_ERR`) for an accepted frame
that ends short; the DMA zero-fills the burst in flight, issues no more and
skips the commit (no ACK). Proved for any frame (`uet_rx_parser_any` + DMA
abort props).

Parser ↔ DMA pipelining (`docs/THROUGHPUT.md`): a burst starts with AWVALID and
its first W beat together, AW and W tracked independently; the parser's header
beat waits only for `desc_ready` (DMA issue side idle); each accepted frame's
end reaches the DMA as one `frame_end` pulse, kept there as an end token.
Every size runs at the RX-link ceiling while the slots cover the B latency.

NACKs (`docs/register_map.md`, TX frame section): R_Key / bounds rejects (to
the rejected packet's own sender), truncated frames and PSNs ahead of the
window get a NACK (reason code + PSN); one NACK slot in the framer, a pending
NACK before a pending ACK, a NACK that finds the slot taken is dropped and
counted (`NACK_CNT` 0x2C); `CTRL.NACK_DIS` (bit 2) turns them off. The framer
captures each frame's header at its start (TDATA stable under TREADY low).

Next (see `docs/PLAN.md`): open points only (spec alignment items).

## Conventions

- Keep RTL Verilator-`-Wall`-clean; silence genuinely-unused wide signals with a
  single `_unused` reduction, not blanket `lint_off`.
- cocotb/Icarus is the OSS gate (cocotb 1.9.2, pinned in `../dv_env.mk`); hand-
  rolled BFMs, no `cocotbext-axi`.
- Formal uses the stock Ubuntu `yosys` 0.33 frontend: it has no `import pkg::*`
  (`dv/formal/yosys_compat.py` strips it and qualifies package names into
  `dv/formal/build/src`) and no `return` / `T'(x)` with a parameter `T`, so keep
  RTL functions Verilog-2005 style and spell parameter-width constants with
  replication; write power-of-two scaling as concatenation, not `*` (a
  multiplier sinks the solver). In-RTL invariants go under `ifdef FORMAL`
  (Verilator/Icarus never define it); bigger property sets live in
  `dv/formal/<module>_props.svh`, `include`d there (Yosys 0.33 has no
  hierarchical references; write package names qualified in them). Run smtbmc
  with `--unroll` (z3 4.8.12 stalls without it); add `--noincr` per job when
  wide datapaths make incremental z3 crawl (the DMA jobs).
- Waves / debug (DV env map for agents): `WAVES=1` on any cocotb run
  (`make -C dv/cocotb sim WAVES=1 TESTCASE=test_<x>`) dumps the whole design to
  `dv/cocotb/wave_build/<TESTCASE|all>.vcd` (`WAVE_FILE=` overrides), built in
  its own `wave_build/`. The Verilator trace build is `make trace`. Sessions are
  generated: edit the signal / activity table in `dv/waves/wave_check.py`, run
  `python3 dv/waves/wave_check.py gen`, commit the `.gtkw` files with it.
- Coverage waivers (`dv/verilator/coverage_waivers.txt`) are for points no legal
  stimulus can reach: give the evidence (RTL constant, formal assert, bound).
  Anything reachable gets stimulus in `sim_main.cpp` instead. The lcov "line"
  view folds a signal's toggle bits into its declaration line and marks it hit
  when any bit toggles, so judge coverage from `cov_report.py`'s per-point
  numbers, not the lcov figure.
- DMA bursts in flight (`DMA_OUTSTANDING`): any AXI slave model must accept
  AWs while earlier bursts still await B (queue AWs, in order), and W beats
  before their AW (buffer W until its AW is queued; owe one B per burst once
  both are in). Formal runs the DMA at `MAX_OUT = 2` (`FV_OUT` in the harness); the
  "B only when owed" environment assumption lives in the props file, on the
  counter its invariants use. A DMA timing change must update the recurrence
  in `dv/verilator/perf_report.py` and `uet_perf_test` (`make perf` fails
  otherwise). The DMA formal env drives `frame_end` / `frame_abort` the way
  the parser's proof says it produces them; change the two together.
- TX monitors (cocotb `AxisTxMonitor`, the C++ `TxSink`, both UVM scoreboards)
  split frames by `pds.ctl[7:4]` (3 ACK, 4 NACK): count ACKs only as ACKs. A
  UVM env can't predict NACK drops (random TREADY) or the order across
  reasons (an OOW NACK comes at commit time), so it checks per-reason order
  with gaps allowed and `NACK_CNT` sent + dropped == the model's count.
- Header field offsets live once in `rtl/uet_pkg.sv`; the Python side mirrors
  them in `dv/cocotb/bfm.py`, and both UVM envs build headers in
  `uet_pkt_item::build` — change all of them together.
- UVM: Verilator 5.050 from source (apt 5.020 can't compile uvm-core); keep
  `VERILATOR_ROOT` unset. uvm-core is cloned at a pinned commit (or
  `UVM_HOME=`). In the UVM drivers, drive with plain NBAs after a clocking
  event and sample through clocking blocks: a clocking-block drive issued later
  in the same time step (after `get_next_item`) lands an edge late on Verilator.
  Builds take ~3 min and ~1.5 GB each; run them one at a time.
