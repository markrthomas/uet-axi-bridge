# UVM environments — uet_axi_bridge

Two UVM benches check the same thing (byte-exact payload placement, the PSN /
cumulative-ACK model, CSR state and AXI rules) in two styles:

| dir | target | simulator | style |
|-----|--------|-----------|-------|
| `verilator/` | `make uvm` | Verilator ≥ 5.030 `--binary --timing` + Accellera uvm-core | split files (`uet_bus_if.sv`, `uet_uvm_pkg.sv`, `tb_top.sv`), Verilator-friendly subset |
| `vcs/` | `make uvm-vcs` | Synopsys VCS, built-in UVM (`-ntb_opts uvm-1.2`) | **one file** (`uet_uvm_tb.sv`), full SV: constrained-random items, covergroups, SVA, a UVM register model |
| `vcs/` | `make uvm-vcs-vlt` | the same one file on Verilator + uvm-core | portability check where VCS is not installed |

Each target prints `n/a` and exits 0 when its simulator is missing; a skip is
not a pass.

## Common structure

- **Agents:** AXI4-Lite master (CSR), RX AXI4-Stream driver + monitor (frames
  as bytes, random TVALID gaps), reactive AXI4 write slave (random
  AWREADY/WREADY, B delay; checks AWSIZE = 64 B, INCR, no 4 KB crossing, WLAST,
  AW/W held while not accepted), TX ACK monitor (random TREADY).
- **Stimulus:** `pkt_mix_seq` — good RDMA-Writes with PSNs handed out in
  shuffled groups (out-of-order inside the 256 window) and every reject /
  abort kind: bad R_Key, out of bounds, offset wrapping 2^64, IPv4 length
  mismatch, truncated frame (then retransmitted whole with the same PSN),
  frame longer than its payload, runt, not UET, duplicate / out-of-window PSN.
- **Scoreboard / reference model:** decides each frame (runt, format, R_Key,
  65-bit bounds, accept, abort) like the RTL; tags every AXI write beat with the
  frame being received when it was written; checks each strobed byte belongs to
  that packet's range, carries its payload byte and is written once, that
  accepted whole packets are written completely and dropped ones not at all;
  runs the PSN scoreboard model and checks the ACK sequence is a monotonic
  subsequence of the model's states (coalescing allowed) ending at the final
  state, with addresses swapped; compares `RX_PKT_CNT`, `COMMIT_CNT`,
  `EXP_PSN` and `STATUS` at the end, and that every frame sent was seen.
- **Tests:** `uet_smoke_test` (24 in-order packets), `uet_err_test` (80
  packets, every kind, out-of-order groups of 4, back-pressure),
  `uet_rand_test` (`+NPKT=`, default 200; random back-pressure everywhere,
  out-of-order groups of 2–8), `uet_abort_test` (mostly truncated frames,
  WREADY 25 %, RX gaps: aborts land on a held zero-fill beat while RX changes). The VCS env adds `uet_ral_test`
  (`uvm_reg_hw_reset_seq` + `uvm_reg_bit_bash_seq` on the CSR map).

## VCS env extras (`vcs/uet_uvm_tb.sv`)

- Clocking blocks for sampling; SVA in the interface on every DUT-driven
  handshake (AXI4-Lite B/R, AW, W, TX stream held until accepted).
- `uet_cfg` and `uet_pkt_item` are constrained-random (`kind dist`, length,
  offset near a 4 KB boundary, cut points, IPv4 length deltas).
- Covergroups: decision × length × lane, PSN advance / gap release /
  out-of-window, AWLEN bins and zero-strobe beats. `make uvm-vcs COV=1` adds
  `-cm line+cond+fsm+tgl+assert` and a `urg` report.
- UVM register model (`uet_reg_block`) with an AXI4-Lite adapter; the tests
  program the bridge through it.

## Running

```
make uvm                        # Verilator env: smoke, err, rand x3 seeds
make uvm SEEDS="1 2 3 4 5" NPKT=500
make uvm-vcs                    # VCS: ral, smoke, err, rand x3 seeds
make uvm-vcs COV=1              # + coverage (cov.vdb, cov_report/)
make uvm-vcs-vlt                # the single-file env on Verilator
make -C dv/uvm/vcs vlt-check TESTS=uet_rand_test SEEDS=7
```

Logs: `dv/uvm/<env>/logs/<test>_<seed>.log`; a run passes when it prints
`UVM PASS: <test>` and reports 0 `UVM_ERROR` / `UVM_FATAL`.

Toolchain: Verilator 5.050 built from source, plus `z3` (or `cvc5`) on `PATH`
for `make uvm-vcs-vlt`: Verilator solves constrained `randomize()` at run time
with it, and without one every test stops at `cfg randomize failed` (apt 5.020 cannot compile
uvm-core; keep `VERILATOR_ROOT` unset), uvm-core cloned at the pinned commit
into `dv/uvm/verilator/uvm-core` (or `UVM_HOME=<uvm-core>/src`). CI builds
Verilator once and caches it.

## Mutation check

Each env was run against RTL mutants and fails every one: DMA carry-over shift
off by a byte, PSN scoreboard advancing one PSN per commit (no gap release),
R_Key check removed, ACK cumulative PSN off by one, and (for the AXI hold
checks) zero-fill beats whose WDATA follows the payload bus.
