#!/usr/bin/env python3
"""Coverage report with waivers for `make coverage`.

Reads Verilator's coverage.dat (line / branch / toggle points), sums each point
over instances, applies dv/verilator/coverage_waivers.txt and prints raw and
waived coverage per point type, then every uncovered point that is not waived.

Exit status 1 when a waiver is wrong:
  * it matches no coverage point (typo, or the RTL moved), or
  * a point it waives was hit (the waiver is stale and must be deleted).
Unwaived misses are reported, not failed: the coverage floor stays advisory.

usage: cov_report.py <coverage.dat> <waivers.txt> <rtl_dir>
"""
import collections
import os
import re
import sys


def load_points(path):
    pts = collections.defaultdict(int)
    with open(path, encoding="latin1") as fh:
        for raw in fh:
            if not raw.startswith("C '"):
                continue
            key, cnt = raw[3:].rsplit("'", 1)
            d = dict(x.split("\x02", 1) for x in key.split("\x01") if "\x02" in x)
            kind = d["page"].split("/")[0][2:]            # v_line -> line
            pts[(kind, os.path.basename(d["f"]), int(d["l"]), d.get("o", ""))] += int(cnt)
    return pts


def load_waivers(path):
    out = []
    with open(path) as fh:
        for n, raw in enumerate(fh, 1):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            f = [x.strip() for x in line.split("|")]
            if len(f) != 5 or f[0] not in ("toggle", "line"):
                sys.exit(f"{path}:{n}: expected 'kind | file | target | bits | reason'")
            kind, fname, target, bits, reason = f
            lo = hi = None
            if kind == "toggle":
                m = re.fullmatch(r"(\d+)(?::(\d+))?", bits)
                if not m:
                    sys.exit(f"{path}:{n}: bits must be N or MSB:LSB")
                hi = int(m.group(1))
                lo = int(m.group(2)) if m.group(2) else hi
            out.append(dict(n=n, kind=kind, file=fname, target=target, lo=lo, hi=hi,
                            reason=reason, matched=0, hit=[]))
    return out


def waiver_for(pt, waivers, src):
    kind, fname, lineno, comment = pt
    # Toggle point name is "<sig>" or "<sig>[<bit>]", optionally with a Verilator
    # direction tail ("...:0->1" / ":1->0") — emitted by 5.050-from-source but not
    # by the apt build. Match the leading identifier + bit and ignore the rest, so
    # the waiver resolves the same under either Verilator.
    sig = bit = None
    if kind == "toggle":
        m = re.match(r"(\w+)(?:\[(\d+)\])?", comment)
        if m:
            sig, bit = m.group(1), int(m.group(2)) if m.group(2) else 0
    for w in waivers:
        if w["file"] != fname:
            continue
        if w["kind"] == "toggle" and kind == "toggle" and sig is not None:
            if sig == w["target"] and w["lo"] <= bit <= w["hi"]:
                return w
        elif w["kind"] == "line" and kind in ("line", "branch"):
            text = src.get(fname, [])
            if 0 < lineno <= len(text) and text[lineno - 1].strip() == w["target"]:
                return w
    return None


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    pts = load_points(sys.argv[1])
    waivers = load_waivers(sys.argv[2])
    wname = os.path.basename(sys.argv[2])
    rtl = sys.argv[3]
    src = {}
    for fname in {p[1] for p in pts}:
        p = os.path.join(rtl, fname)
        if os.path.exists(p):
            with open(p) as fh:
                src[fname] = fh.read().split("\n")

    stats = collections.defaultdict(lambda: [0, 0, 0])   # kind -> [hit, total, waived]
    misses = []
    for pt, cnt in sorted(pts.items()):
        kind = pt[0]
        w = waiver_for(pt, waivers, src)
        stats[kind][1] += 1
        if w:
            w["matched"] += 1
            if cnt > 0:
                w["hit"].append(pt)
            else:
                stats[kind][2] += 1
                continue
        if cnt > 0:
            stats[kind][0] += 1
        else:
            misses.append(pt)

    tot = [0, 0, 0]
    for kind in ("line", "branch", "toggle"):
        hit, total, waived = stats[kind]
        tot = [tot[0] + hit, tot[1] + total, tot[2] + waived]
        print(f"[COVERAGE] {kind:6s}: {hit}/{total - waived} = {100.0 * hit / max(1, total - waived):.1f}% "
              f"of coverable ({waived} waived; raw {hit}/{total} = {100.0 * hit / max(1, total):.1f}%)")
    print(f"[COVERAGE] all   : {tot[0]}/{tot[1] - tot[2]} = {100.0 * tot[0] / max(1, tot[1] - tot[2]):.1f}% "
          f"of coverable points, {tot[2]} waived by {len(waivers)} entries "
          f"(dv/verilator/coverage_waivers.txt)")

    if misses:
        print(f"[COVERAGE] {len(misses)} uncovered point(s) not waived:")
        for kind, fname, lineno, comment in misses:
            print(f"    {kind:6s} {fname}:{lineno} {comment}")

    bad = 0
    for w in waivers:
        if w["matched"] == 0:
            print(f"[COVERAGE] WAIVER ERROR {wname}:{w['n']}: matches no point "
                  f"({w['kind']} {w['file']} {w['target']})")
            bad = 1
        elif w["hit"]:
            k, f, l, c = w["hit"][0]
            print(f"[COVERAGE] WAIVER STALE {wname}:{w['n']}: waived point is covered "
                  f"({f}:{l} {c}{' +%d more' % (len(w['hit']) - 1) if len(w['hit']) > 1 else ''}); delete the waiver")
            bad = 1
    return bad


if __name__ == "__main__":
    sys.exit(main())
