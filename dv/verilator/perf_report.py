#!/usr/bin/env python3
"""Throughput report for `make perf` (dv/verilator/perf_<N>.csv from sim_main +perf).

Each row is one measured point: DMA_OUTSTANDING N x payload length x start
lane x B latency L, payload bytes per clock between the first and last ACK of
a stream of back-to-back in-order packets into a contiguous buffer.

The model (`model()`) is an executable timing recurrence over the very burst
sequence the harness generates (64 B beats, <= 64 beats per burst, no 4 KB
crossing). For burst k with `beats` W beats, AW accepted at a[k]:
  issue:   a[k] >= a[k-1] + beats[k-1] + 1           (next burst, same packet)
           a[k] >= a[k-1] + beats[k-1] + 1 + X       (first burst of a packet)
  slots:   a[k] >= B[k-N] + 1                        (at most N bursts in flight)
  B:       B[k] = max(a[k] + beats + 1 + L,          (latency after the last W)
                      a[k] + beats + 1 + F (final),  (final entry waits S_FIN)
                      B[k-1] + 1)                    (in order, one per clock)
with X = 3 (descriptor handoff between packets) and F = 1 (one S_FIN clock).
Throughput = payload of packets 2..n / (B of the last final burst - B of the
first final burst), the same window as the ACK-to-ACK measurement.

Also printed: the RX-link ceiling payload / ceil((74 + payload) / 64).

Exit 1 when the model misses a measured point by more than 1 %: the model is
the documented explanation of the RTL's timing (docs/THROUGHPUT.md), so a
timing change must update it rather than drift silently.

usage: perf_report.py perf_<N>.csv [more.csv ...] [--md]
"""
import csv
import math
import sys

TOL = 0.01
X_PKT = 3      # clocks of descriptor handoff between packets
F_FIN = 1      # clocks the final burst's completion entry waits in S_FIN


def bursts_of(off, n):
    """(beats, final) for each AXI burst of an n-byte payload at byte offset off."""
    if n == 0:
        return []
    start = off - off % 64
    tot = (off + n + 63) // 64 - off // 64
    out, g = [], 0
    while g < tot:
        a = start + 64 * g
        b = min((4096 - a % 4096) // 64, tot - g, 64)
        g += b
        out.append((b, g >= tot))
    return out


def model(n_len, lane, L, npkt, N):
    stride = (n_len + 63) // 64 * 64
    seq = [(i, b, fin) for i in range(npkt) for b, fin in bursts_of(lane + i * stride, n_len)]
    B, done, t_issue = [], {}, 0
    for k, (i, b, fin) in enumerate(seq):
        a = t_issue
        if k >= N:
            a = max(a, B[k - N] + 1)
        last_w = a + b
        bt = max(last_w + 1 + L, last_w + 1 + (F_FIN if fin else 0))
        if B:
            bt = max(bt, B[-1] + 1)
        B.append(bt)
        if fin:
            done[i] = bt
            t_issue = last_w + 1 + X_PKT
        else:
            t_issue = last_w + 1
    return (npkt - 1) * n_len / (done[npkt - 1] - done[0])


def main():
    files = [a for a in sys.argv[1:] if not a.startswith("--")]
    md = "--md" in sys.argv[1:]
    if not files:
        sys.exit(__doc__)
    rows = [r for f in files for r in csv.DictReader(open(f))]
    bad = 0
    misses = 0
    if md:
        print("| N | payload B | lane | B lat | measured B/clk | model B/clk | RX ceiling | % of RX |")
        print("|---:|---:|---:|---:|---:|---:|---:|---:|")
    else:
        print(f"{'N':>2} {'len':>6} {'lane':>4} {'L':>4} {'meas':>7} {'model':>7} {'err%':>6} "
              f"{'rx_ceil':>7} {'of_rx':>6} {'bursts':>6} {'inflt':>5}")
    for r in rows:
        N, n, L, lane = int(r["outstanding"]), int(r["len"]), int(r["blat"]), int(r["lane"])
        meas = float(r["bytes_per_cycle"])
        pred = model(n, lane, L, int(r["npkt"]), N)
        err = (meas - pred) / pred
        rx = n / math.ceil((74 + n) / 64)
        bad |= abs(err) > TOL
        misses += abs(err) > TOL
        if md:
            print(f"| {N} | {n} | {lane} | {L} | {meas:.2f} | {pred:.2f} | {rx:.2f} | {100 * meas / rx:.0f} % |")
        else:
            flag = "  <-- model miss" if abs(err) > TOL else ""
            print(f"{N:2d} {n:6d} {lane:4d} {L:4d} {meas:7.2f} {pred:7.2f} {100 * err:6.2f} "
                  f"{rx:7.2f} {100 * meas / rx:5.0f}% {float(r['bursts_per_pkt']):6.2f} "
                  f"{r['max_in_flight']:>5}{flag}")
    if bad:
        print(f"[PERF] {len(rows)} points; DMA timing model MISSES {misses} of them by > {100 * TOL:.0f} %")
    else:
        print(f"[PERF] {len(rows)} points; DMA timing model MATCHES every point within {100 * TOL:.0f} %")
    return int(bad)


if __name__ == "__main__":
    sys.exit(main())
