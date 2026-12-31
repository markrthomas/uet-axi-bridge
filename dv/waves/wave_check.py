#!/usr/bin/env python3
"""GTKWave session generator + checker for the per-test wave dumps.

  wave_check.py gen                  (re)write dv/waves/<test>.gtkw for every test
  wave_check.py check <test> <vcd>   verify <test>.gtkw against a fresh dump
  wave_check.py list                 print the test keys (for the Makefile)
  wave_check.py check vlt <fst>      same for the Verilator harness trace
                                     (`make trace`; needs GTKWave's fst2vcd,
                                     SKIPPED without it)

Dumps come from dv/waves/wave_dump.sv (`make wave-<test>`, i.e. the cocotb bench
with WAVES=1): the whole uet_axi_bridge hierarchy, one VCD per test in
dv/cocotb/wave_build/test_<test>.vcd.

`check` fails (exit 1) when
  * the dump is missing or empty,
  * any signal listed in the session is absent from the dump (a renamed or moved
    net would otherwise silently drop out of the GTKWave pane), or
  * the test's key handshakes did not happen: each test lists signals with a
    minimum number of rising edges (1-bit) or value changes (vectors), so the
    session is known to show the behaviour it is named after.
If gtkwave and xvfb-run are installed it also loads the session headless
(gtkw_count.tcl) and requires GTKWave itself to resolve every listed signal;
otherwise that step is reported as SKIPPED.

Edit the signal table here and re-run `gen`; never hand-edit the .gtkw files.
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
TOP = "uet_axi_bridge"
DUMP_DIR = "dv/cocotb/wave_build"          # relative to the repo root

# (group, [(signal relative to TOP, width)])
GROUPS = [
    ("Clock / Reset", [("clk", 1), ("rst_n", 1)]),
    ("CSR AXI4-Lite", [("s_axil_awvalid", 1), ("s_axil_awready", 1), ("s_axil_awaddr", 12),
                       ("s_axil_wvalid", 1), ("s_axil_wready", 1), ("s_axil_wdata", 32),
                       ("s_axil_wstrb", 4), ("s_axil_bvalid", 1), ("s_axil_bready", 1),
                       ("s_axil_arvalid", 1), ("s_axil_arready", 1), ("s_axil_araddr", 12),
                       ("s_axil_rvalid", 1), ("s_axil_rready", 1), ("s_axil_rdata", 32)]),
    ("Config / status", [("cfg_enable", 1), ("cfg_soft_reset", 1), ("cfg_mr_base", 64),
                         ("cfg_mr_len", 32), ("cfg_mr_rkey", 32), ("cfg_base_psn", 16),
                         ("u_csr.rx_pkt_cnt", 32), ("u_csr.err_rkey", 1), ("u_csr.err_bounds", 1)]),
    ("RX stream (MAC -> bridge)", [("s_axis_rx_tvalid", 1), ("s_axis_rx_tready", 1),
                                   ("s_axis_rx_tlast", 1), ("s_axis_rx_tkeep", 64),
                                   ("s_axis_rx_tdata", 512)]),
    ("RX parser", [("u_rx_parser.state", 3), ("rx_desc_valid", 1), ("rx_desc", 128),
                   ("sts_rx_pkt_inc", 1), ("sts_rkey_err", 1), ("sts_bounds_err", 1),
                   ("u_rx_parser.fbytes", 33), ("sts_trunc_err", 1), ("frame_end", 1),
                   ("frame_abort", 1), ("dma_desc_ready", 1)]),
    ("Payload (parser -> DMA)", [("pl_tvalid", 1), ("pl_tready", 1), ("pl_tlast", 1),
                                 ("pl_tdata", 512)]),
    ("DMA state", [("u_dma.state", 3), ("u_dma.lane_start", 6), ("u_dma.total_beats", 11),
                   ("u_dma.g", 11), ("u_dma.burst_rem", 7), ("u_dma.aw_pend", 1),
                   ("u_dma.tok_v", 1), ("u_dma.tok_a", 1), ("u_dma.zfill", 1)]),
    ("Host AXI4-MM write", [("m_axi_awvalid", 1), ("m_axi_awready", 1), ("m_axi_awaddr", 64),
                            ("m_axi_awlen", 8), ("m_axi_wvalid", 1), ("m_axi_wready", 1),
                            ("m_axi_wlast", 1), ("m_axi_wstrb", 64), ("m_axi_wdata", 512),
                            ("m_axi_bvalid", 1), ("m_axi_bready", 1), ("m_axi_bresp", 2)]),
    ("PSN scoreboard", [("commit_valid", 1), ("commit_psn", 16), ("u_pds.base_psn", 16),
                        ("u_pds.bitmap", 256), ("ack_valid", 1), ("ack_cum_psn", 16)]),
    ("NACKs", [("nk_valid", 1), ("nk_code", 8), ("nk_psn", 16), ("oow_valid", 1),
               ("u_tx.nk_v", 1), ("tx_nack_sent", 1), ("tx_nack_drop", 1), ("nk_lost", 1),
               ("cfg_nack_dis", 1)]),
    ("TX ACK / NACK stream (bridge -> MAC)", [("u_tx.state", 1), ("u_tx.send_nack", 1),
                                              ("m_axis_tx_tvalid", 1), ("m_axis_tx_tready", 1),
                                              ("m_axis_tx_tlast", 1), ("m_axis_tx_tdata", 512)]),
]

# test key (= cocotb test name without "test_") -> {signal: minimum activity}
# 1-bit: minimum rising edges; vector: minimum value changes after time 0.
_W = {"m_axi_awvalid": 1, "m_axi_wvalid": 1, "m_axi_bvalid": 1, "u_dma.state": 1}
TESTS = {
    "csr_smoke":          {"s_axil_awvalid": 1, "s_axil_bvalid": 1, "s_axil_arvalid": 1,
                           "s_axil_rvalid": 1},
    "rx_accept":          {"s_axis_rx_tvalid": 1, "u_rx_parser.state": 1, "sts_rx_pkt_inc": 1},
    "rx_rkey_error":      {"s_axis_rx_tvalid": 1, "sts_rkey_err": 1, "u_csr.err_rkey": 1},
    "rx_bounds_error":    {"s_axis_rx_tvalid": 1, "sts_bounds_err": 1, "u_csr.err_bounds": 1},
    "rx_bounds_wrap":     {"s_axis_rx_tvalid": 1, "sts_bounds_err": 1, "u_csr.err_bounds": 1},
    "rx_iplen_mismatch":  {"s_axis_rx_tvalid": 2, "rx_desc_valid": 1, "m_axi_awvalid": 1},
    "soft_reset":         {"cfg_soft_reset": 1},
    "write_sizes":        dict(_W),
    "write_unaligned":    dict(_W),
    "write_4k_split":     dict(_W, m_axi_awvalid=2, m_axi_bvalid=2),     # >= 2 bursts
    "write_backpressure": dict(_W, m_axi_wready=2),                      # stalled W
    "ack_inorder":        {"ack_valid": 1, "m_axis_tx_tvalid": 1},
    "csr_live_status":    {"s_axil_arvalid": 8, "commit_valid": 3, "u_pds.base_psn": 3,
                           "cfg_soft_reset": 2},
    "rx_truncated_frame": {"sts_trunc_err": 6, "frame_abort": 6, "u_dma.zfill": 1,
                           "commit_valid": 6, "m_axi_awvalid": 6, "tx_nack_sent": 6},
    "nack":               {"nk_valid": 6, "oow_valid": 1, "tx_nack_sent": 4, "tx_nack_drop": 1,
                           "u_tx.send_nack": 2, "cfg_nack_dis": 1},
    "ooo_delivery":       {"commit_valid": 4, "ack_valid": 4, "m_axis_tx_tvalid": 4,
                           "u_pds.base_psn": 2},
}
ALWAYS = {"clk": 10, "rst_n": 1}

# Verilator harness trace (dv/verilator/sim_main.cpp under `make trace`): scope
# TOP.uet_axi_bridge; it replays directed + OOO + random traffic, so everything
# must be busy.
VLT = ("vlt", "TOP." + TOP, "dv/verilator/trace.fst",
       {"s_axil_awvalid": 10, "s_axil_arvalid": 10, "s_axis_rx_tvalid": 30,
        "sts_rkey_err": 1, "sts_bounds_err": 1, "m_axi_awvalid": 30, "m_axi_bvalid": 30,
        "commit_valid": 30, "ack_valid": 30, "m_axis_tx_tvalid": 30, "cfg_soft_reset": 2,
        "tx_nack_sent": 30, "tx_nack_drop": 30, "nk_lost": 1, "oow_valid": 4})


def dump_path(test):
    return VLT[2] if test == VLT[0] else f"{DUMP_DIR}/test_{test}.vcd"


def scope(test):
    return VLT[1] if test == VLT[0] else TOP


def activity(test):
    return VLT[3] if test == VLT[0] else TESTS[test]


def full(sig, test=None):
    return f"{scope(test)}.{sig}"


def gen():
    for test in list(TESTS) + [VLT[0]]:
        what = ("the Verilator harness trace (make trace)" if test == VLT[0]
                else f"cocotb test 'test_{test}'")
        how = ("gtkwave -a dv/waves/vlt.gtkw dv/verilator/trace.fst" if test == VLT[0]
               else f"make wave-{test}")
        lines = [
            f"[*] GTKWave session for {what}; generated by",
            "[*] dv/waves/wave_check.py gen (edit the table there, not this file).",
            f"[*] open with: {how}",
            f'[dumpfile] "{dump_path(test)}"',
            "[timestart] 0",
            "[size] 1600 900",
            "[sst_width] 260",
            "[signals_width] 320",
            f"[treeopen] {scope(test)}.",
        ]
        for g, sigs in GROUPS:
            lines += ["@800200", f"-{g}"]
            for name, w in sigs:
                lines += (["@28", full(name, test)] if w == 1
                          else ["@22", f"{full(name, test)}[{w - 1}:0]"])
            lines += ["@1000200", f"-{g}"]
        with open(os.path.join(HERE, f"{test}.gtkw"), "w") as fh:
            fh.write("\n".join(lines) + "\n")
        print(f"wrote dv/waves/{test}.gtkw")
    return 0


def parse_vcd(path):
    """Return ({name: (id, width)}, {id: rises}, {id: changes after t=0})."""
    scopes, names = [], {}
    rises, changes, last = {}, {}, {}
    t0 = True
    with open(path, "r", errors="replace") as fh:
        in_defs = True
        for line in fh:
            if in_defs:
                tok = line.split()
                if not tok:
                    continue
                if tok[0] == "$scope":
                    scopes.append(tok[2])
                elif tok[0] == "$upscope":
                    scopes.pop()
                elif tok[0] == "$var":
                    vid, ref = tok[3], tok[4]
                    names[".".join(scopes + [ref])] = (vid, int(tok[2]))
                    rises.setdefault(vid, 0)
                    changes.setdefault(vid, 0)
                elif tok[0] == "$enddefinitions":
                    in_defs = False
                continue
            c = line[:1]
            if c == "#":
                t0 = (line.strip() == "#0")
                continue
            if c in "01xzXZ" and len(line.strip()) > 1:
                val, vid = c, line[1:].strip()
            elif c in "bB":
                parts = line.split()
                if len(parts) < 2:
                    continue
                val, vid = parts[0][1:], parts[1]
            else:
                continue
            if vid not in changes:
                continue
            if not t0 and last.get(vid) != val:
                changes[vid] += 1
                if val == "1" and last.get(vid) != "1":
                    rises[vid] += 1
            last[vid] = val
    return names, rises, changes


def session_signals(test):
    sigs = []
    with open(os.path.join(HERE, f"{test}.gtkw")) as fh:
        for line in fh:
            line = line.strip()
            if not line or line[0] in "[@-*":
                continue
            sigs.append(re.sub(r"\[\d+:\d+\]$", "", line))
    return sigs


def check(test, vcd):
    if test not in TESTS and test != VLT[0]:
        print(f"wave_check: unknown test '{test}' (known: {' '.join(TESTS)} {VLT[0]})")
        return 1
    if not os.path.exists(vcd) or os.path.getsize(vcd) == 0:
        print(f"WAVE CHECK FAIL: {test}: no dump at {vcd}")
        return 1
    if vcd.endswith(".fst"):
        if not shutil.which("fst2vcd"):
            print(f"WAVE CHECK SKIPPED: {test}: {vcd} is FST and GTKWave's fst2vcd is not installed")
            return 0
        with tempfile.TemporaryDirectory() as td:
            tmp = os.path.join(td, "dump.vcd")
            subprocess.run(["fst2vcd", "-f", vcd, "-o", tmp], check=True,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            names, rises, changes = parse_vcd(tmp)
    else:
        names, rises, changes = parse_vcd(vcd)
    sigs = session_signals(test)
    missing = [s for s in sigs if s not in names]
    quiet = []
    for sig, need in {**ALWAYS, **activity(test)}.items():
        ent = names.get(full(sig, test))
        if ent is None:
            missing.append(full(sig, test))
            continue
        vid, w = ent
        got = rises[vid] if w == 1 else changes[vid]
        if got < need:
            quiet.append(f"{full(sig, test)}: {got} {'rising edges' if w == 1 else 'changes'}, "
                         f"need {need}")
    for s in missing:
        print(f"  missing in dump: {s}")
    for s in quiet:
        print(f"  too quiet:       {s}")
    if missing or quiet:
        print(f"WAVE CHECK FAIL: {test}: {len(missing)} missing, {len(quiet)} too quiet "
              f"({len(sigs)} session signals)")
        return 1
    print(f"WAVE CHECK PASS: {test}: all {len(sigs)} session signals in {vcd}, "
          f"{len(activity(test)) + len(ALWAYS)} activity checks met")
    return gui_load(test, vcd, sigs)


def gui_load(test, vcd, sigs):
    """Load the session in a headless GTKWave; every listed signal must resolve.

    GTKWave silently drops a trace it cannot find, and reports the ones it kept
    by leaf name, plus a begin and an end marker per group. So the check is: the
    trace count is signals + 2 x groups, and the leaf names match one for one.
    """
    if not (shutil.which("gtkwave") and shutil.which("xvfb-run")):
        print("  gtkwave load: SKIPPED (gtkwave / xvfb-run not installed)")
        return 0
    with tempfile.TemporaryDirectory() as td:
        out = os.path.join(td, "traces.txt")
        env = dict(os.environ, GTKW_COUNT_OUT=out)
        subprocess.run(["xvfb-run", "-a", "gtkwave", "-S", os.path.join(HERE, "gtkw_count.tcl"),
                        "-a", os.path.join(HERE, f"{test}.gtkw"), vcd],
                       env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=300)
        lines = open(out).read().splitlines() if os.path.exists(out) else []
    m = re.match(r"traces=(\d+)", lines[0]) if lines else None
    got_n = int(m.group(1)) if m else -1
    groups = {g for g, _ in GROUPS}
    # a [msb:lsb] range or a single [i] index (Verilator shows 1-bit enums as x[0])
    leaf = lambda n: re.sub(r"\[\d+(:\d+)?\]$", "", n.strip()).split(".")[-1]
    got = sorted(leaf(n) for n in lines[1:] if n.strip() not in groups)
    want = sorted(leaf(s) for s in sigs)
    want_n = len(sigs) + 2 * len(GROUPS)
    if got_n != want_n or got != want:
        lost = sorted(set(want) - set(got)) or ["(leaf-name multiset differs)"]
        print(f"WAVE CHECK FAIL: {test}: GTKWave resolved {got_n} traces, expected {want_n}; "
              f"not resolved: {' '.join(lost)}")
        return 1
    print(f"  gtkwave load: OK ({len(sigs)} signals + {len(GROUPS)} groups resolved headless)")
    return 0


def main(argv):
    if len(argv) == 2 and argv[1] == "gen":
        return gen()
    if len(argv) == 2 and argv[1] == "list":
        print(" ".join(TESTS))
        return 0
    if len(argv) == 4 and argv[1] == "check":
        return check(argv[2], argv[3])
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
