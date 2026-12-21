#!/usr/bin/env python3
"""Throughput report for `make perf` (dv/verilator/perf.csv from sim_main +perf).

For every measured point (payload length x start lane x B latency L) it prints:
  measured   payload bytes per clock at the bridge (steady state, ACK to ACK)
  model      single-outstanding DMA model:
               cycles/packet = W beats + bursts * (2 + L) + 3
             (per burst: its W beats, one AW cycle, the B latency, one B
             handshake cycle -- nothing overlaps while a burst waits for B;
             per packet: 3 cycles of descriptor / commit handoff)
  rx_ceil    RX link ceiling: payload / ceil((74 + payload) / 64), one 64 B
             beat per clock carrying the 74 B header + payload
  of_rx      measured / rx_ceil
  hide_L     outstanding bursts a pipelined DMA would need to hide L for full
             64-beat bursts: ceil((64 + 2 + L) / 64)

Exit 1 when the model misses a measured point by more than 1 %: the model is
the documented explanation of the RTL's timing, so a timing change must update
it (docs/THROUGHPUT.md) rather than drift silently.

usage: perf_report.py perf.csv [--md]
"""
import csv
import math
import sys

TOL = 0.01


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    md = "--md" in sys.argv[2:]
    rows = list(csv.DictReader(open(sys.argv[1])))
    bad = 0
    if md:
        print("| payload B | lane | B lat | measured B/clk | model B/clk | RX ceiling | % of RX | bursts/pkt | to hide L |")
        print("|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    else:
        print(f"{'len':>6} {'lane':>4} {'L':>4} {'meas':>7} {'model':>7} {'err%':>6} "
              f"{'rx_ceil':>7} {'of_rx':>6} {'bursts':>6} {'hide_L':>6}")
    for r in rows:
        n, L, lane = int(r["len"]), int(r["blat"]), int(r["lane"])
        meas = float(r["bytes_per_cycle"])
        beats, bursts = float(r["wbeats_per_pkt"]), float(r["bursts_per_pkt"])
        cyc = beats + bursts * (2 + L) + 3
        model = n / cyc
        err = (meas - model) / model
        rx = n / math.ceil((74 + n) / 64)
        hide = math.ceil((64 + 2 + L) / 64)
        if abs(err) > TOL:
            bad = 1
        if md:
            print(f"| {n} | {lane} | {L} | {meas:.2f} | {model:.2f} | {rx:.2f} | "
                  f"{100 * meas / rx:.0f} % | {bursts:.2f} | {hide} |")
        else:
            flag = "  <-- model miss" if abs(err) > TOL else ""
            print(f"{n:6d} {lane:4d} {L:4d} {meas:7.2f} {model:7.2f} {100 * err:6.2f} "
                  f"{rx:7.2f} {100 * meas / rx:5.0f}% {bursts:6.2f} {hide:6d}{flag}")
    print(f"[PERF] {len(rows)} points; single-outstanding model "
          f"{'MATCHES' if not bad else 'MISSES'} every point within {100 * TOL:.0f} %")
    return bad


if __name__ == "__main__":
    sys.exit(main())
