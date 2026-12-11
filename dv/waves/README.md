# dv/waves — waveform dumps + GTKWave sessions

| File | What |
|------|------|
| `<test>.gtkw` | One GTKWave session per directed cocotb test (`test_<test>`), grouped: clock/reset, CSR AXI4-Lite, config/status, RX stream, RX parser, payload, DMA state, host AXI4-MM write, PSN scoreboard, TX ACK stream. **Generated** by `wave_check.py gen`; edit the table there, not the `.gtkw`. |
| `vlt.gtkw` | The same view for the Verilator harness trace (`make trace`, scope `TOP.uet_axi_bridge`). |
| `wave_dump.sv` | Second top (`uet_wave_dump`) that dumps the whole `uet_axi_bridge` hierarchy to VCD for `+dumpfile=<path>`; compiled in only with `WAVES=1`. |
| `wave_check.py` | `gen` / `check <test> <dump>` / `list` — see below. |
| `gtkw_count.tcl` | Headless GTKWave script used by `check` (lists the traces GTKWave resolved). |
| `zoom_full.tcl` | Startup script for the GUI: zoom to fit on open. |

## Targets (repo root)

```
make waves                 # = wave-ooo_delivery (every datapath + 4 ACKs)
make wave-<test>           # dump test_<test>, check its session, open GTKWave if DISPLAY
make wave-check-all        # dump + check all 15 sessions, no GUI (part of `make ci` / CI)
make trace                 # Verilator harness -> dv/verilator/trace.fst, checked vs vlt.gtkw
make -C dv/cocotb sim WAVES=1 TESTCASE=test_<x>   # just the dump, any cocotb test
```

`<test>`: `csr_smoke rx_accept rx_rkey_error rx_bounds_error rx_bounds_wrap
rx_iplen_mismatch soft_reset write_sizes write_unaligned write_4k_split
write_backpressure ack_inorder csr_live_status rx_truncated_frame ooo_delivery`.

Dumps: `dv/cocotb/wave_build/test_<test>.vcd` (`WAVE_FILE=` overrides). `WAVES=1`
builds in `dv/cocotb/wave_build/`, separate from the gate's `sim_build/`, so
switching it on never reuses a simulator compiled without the dump module.

## What `check` guarantees

1. Every signal in the session exists in the dump. A renamed or moved net
   would otherwise drop silently out of the GTKWave pane.
2. The test's key behaviour is visible. Each test lists signals with a minimum
   number of rising edges (1-bit) or value changes (vectors). Examples:
   `write_4k_split` needs ≥ 2 AW bursts and B responses; `ooo_delivery` needs
   4 commits, 4 ACK frames and ≥ 2 `base_psn` moves; `write_backpressure`
   needs `m_axi_wready` to actually stall.
3. When `gtkwave` and `xvfb-run` are installed (CI installs both), the session
   also loads in a headless GTKWave, which must resolve every trace. Without
   them this step prints `SKIPPED`.

A Verilator FST needs GTKWave's `fst2vcd` for the check; without it the check
is `SKIPPED`.
