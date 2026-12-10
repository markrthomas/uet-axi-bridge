# uet-axi-bridge

A minimal, synthesizable SystemVerilog bridge from an Ethernet MAC's 512-bit
**AXI4-Stream** carrying **Ultra Ethernet Transport (UET)** traffic to a host
memory subsystem on a 512-bit **AXI4 Memory-Mapped master**. v1 targets the UET
AI Base Profile's **Reliable Unordered Delivery (RUD)** for **RDMA-Write** only,
exploiting RUD semantics to place arriving payloads directly at
`mr_base + ses.offset` with no payload reorder buffer.

> **Disclaimer — not for use in real hardware as is.** This is a
> design-verification / research project. Its RTL, testbench and models are
> *modeled on* industry standards (the Ultra Ethernet Consortium transport
> specification and Arm AMBA AXI), but it is **not** a compliant or complete
> implementation of any of them. It may not be used in a real hardware project
> (silicon, FPGA or any shipping product) unless that project independently
> meets the requirements of the standards it is based on — obtaining the
> specifications under their terms and any membership, licensing, compliance,
> conformance testing and certification the standards bodies require. Passing
> the tests in this repo does not establish compliance with any standard. The
> material is provided as is, without warranty of any kind.

## Interfaces

- **Network RX** `s_axis_rx_*` — 512-bit AXI4-Stream slave (from the MAC).
- **Network TX** `m_axis_tx_*` — 512-bit AXI4-Stream master (UET ACKs).
- **Host memory** `m_axi_*` — 512-bit AXI4-MM write master (AW/W/B; 64 B beats,
  INCR, 4 KB-boundary aware).
- **Control** `s_axil_*` — 32-bit AXI4-Lite CSR slave.

See [`docs/register_map.md`](docs/register_map.md) for the CSR map and the
bit-accurate packet-header layout, and [`docs/PLAN.md`](docs/PLAN.md) for the
module-by-module build and verification plan.

## Build & test

```
make lint       # Verilator --lint-only -Wall
make sim        # cocotb directed bench on Icarus
make regress    # lint + sim (the fast gate)
make stress     # randomized cocotb bench vs. a Python golden model
make coverage   # Verilator --coverage C++ harness -> coverage.info (lcov)
make formal     # BMC + k-induction + cover: CSR, PSN scoreboard, DMA (~7 min)
make ci         # regress + coverage + formal
```

Toolchain (pinned in the workspace `../dv_env.mk`): Verilator ≥ 5.03x,
Icarus ≥ 12, cocotb 1.9.2; formal needs `yosys` (≥ 0.33, includes
`yosys-smtbmc`) and `z3` (Ubuntu: `apt-get install yosys z3`). BFMs are
hand-rolled (no `cocotbext-axi`).

## Status

**v1 datapath complete (green):** CSR (AXI4-Lite), RX parser (parse + R_Key /
bounds validation + payload realignment + streaming), AXI4-MM DMA write engine
(lane placement for unaligned offsets, 4 KB-boundary burst splitting, `wstrb`),
256-bit PSN scoreboard, and TX ACK framer. `make regress` runs 11 cocotb tests:
CSR smoke, RX validation, soft reset, in-order placement (1 B–1000 B), unaligned
offsets, 4 KB split, AXI/RX backpressure, in-order ACK with address swap, and
the out-of-order delivery sequence (PSN 3→1→4→2, cumulative ACK 1/2/2/5).

Beyond the fast gate: `make stress` runs seeded random streams against a Python
golden model, and `make coverage` emits `coverage.info` (lcov) — **98.3 % line
coverage** via a Verilator `--coverage` C++ harness.

`make formal` (`dv/formal/`) proves — unbounded, by k-induction — the CSR's
AXI4-Lite slave behaviour and register semantics; the PSN scoreboard's
invariants (exact SACK, never ACKs past an uncommitted PSN, progress,
out-of-window no-op) for an arbitrary PSN; and the DMA write engine's AXI4
write-master rules (stability, 4 KB split, WLAST/beat counts, one burst in
flight, contiguous bursts, one commit per packet after the last B) plus exact
WSTRB and payload-byte placement with free data. Every cover is reachable.

**Next:** formal on the RX parser; a CSR exposing the live `base_psn`. See
`docs/PLAN.md`.
