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
dv/formal/  yosys-smtbmc proofs (fv_*.sv harnesses, uet_axi_dma_wr_props.svh)
dv/uvm/     (reserved) UVM bench
docs/       register_map.md (CSR + header layout), PLAN.md (build/verify plan)
```

## Standard targets (run from repo root)

| Target | What it does |
|--------|--------------|
| `make lint` | Verilator `--lint-only -Wall` on `rtl/` |
| `make sim` | cocotb directed bench on Icarus (`dv/cocotb`) |
| `make regress` | `lint` + `sim` — the fast CI gate |
| `make stress` | randomized cocotb bench vs. a Python golden model (`dv/cocotb/test_uet_stress.py`) |
| `make coverage` | Verilator `--coverage` C++ harness (`dv/verilator/`) → `coverage.info` (lcov), 98.3 % line |
| `make formal` | yosys-smtbmc + z3: BMC + k-induction + cover on `uet_csr`, `uet_pds_tracker`, `uet_axi_dma_wr` (control + data jobs) (`dv/formal/`) |
| `make ci` | `regress` + `coverage` + `formal` |
| `make clean` | remove build artifacts |

## Status (v1 datapath complete)

Done and green (`make regress`, 11 cocotb tests): `uet_pkg`, `uet_csr`
(AXI4-Lite), `uet_rx_parser` (parse + validation + realign + payload stream),
`uet_axi_dma_wr` (AXI4-MM write: lane placement, 4 KB split, `wstrb`,
single-outstanding), `uet_pds_tracker` (256-bit PSN scoreboard), `uet_tx_framer`
(ACK frames), and the top wiring all six. Verified: CSR, RX validation, in-order
placement (1 B–1000 B), unaligned offsets, 4 KB split, backpressure, in-order
ACK + address swap, out-of-order delivery (PSN 3→1→4→2).

Also green: `make stress` (seeded random cocotb bench vs. a Python golden
memory + PSN-scoreboard model) and `make coverage` (Verilator `--coverage` C++
harness in `dv/verilator/`, `coverage.info`/lcov at repo root, 98.3 % line).

Also green: `make formal` — unbounded proofs (k-induction) for the CSR AXI4-Lite
slave + register semantics and the PSN-scoreboard invariants (tracker proved at
`WIN = 32`; the RTL is parametric, the bridge uses 256), and the DMA write
engine (AXI4 write-master rules, 4 KB split, packet accounting; exact WSTRB +
byte placement with free payload), all covers reached.

Next (see `docs/PLAN.md`): formal on the RX parser; a CSR for the current
`base_psn` / commit count.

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
- Header field offsets live once in `rtl/uet_pkg.sv`; the Python side mirrors
  them in `dv/cocotb/bfm.py` — change both together.
