#!/usr/bin/env python3
"""
baseline_script.py - The old interpreted validation program (pure Python
brute-force full-table scan), kept as the speed baseline.

For every query it walks EVERY active obstacle and runs the strict closed
interval test with Python ints (exact volume). There is no spatial index.

Usage:
  python3 baseline_script.py --sample 128      # representative timed sample
  python3 baseline_script.py --qids 0,1,2     # explicit qids
  python3 baseline_script.py --all             # all 14000 (slow, ~minutes)
  python3 baseline_script.py --round 8         # evaluate against final state
                                                # (default: after all 8 rounds)

Prints a JSON line with timings so the 50x comparison is reproducible.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import dataset as D
from wengine_ffi import Box
from oracle import query_reference


def build_state(upto_rounds: int) -> list[Box]:
    boxes = D.build_initial_boxes()
    rounds = D.build_rounds()
    byid = {b.id: b for b in boxes}
    for rnd in rounds[:upto_rounds]:
        for o in rnd.ops:
            if o.op == 1:
                byid[o.id] = Box(o.id, o.level, o.x0, o.y0, o.z0,
                                 o.x1, o.y1, o.z1)
            elif o.op == 2:
                byid.pop(o.id, None)
            else:
                byid[o.id] = Box(o.id, o.level, o.x0, o.y0, o.z0,
                                 o.x1, o.y1, o.z1)
    return list(byid.values())


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sample", type=int, default=128)
    ap.add_argument("--qids", type=str, default="")
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--round", type=int, default=8, choices=range(0, 9))
    args = ap.parse_args()

    state = build_state(args.round)
    queries = D.build_queries()
    qtuples = [q.q for q in queries]

    if args.all:
        qids = list(range(len(qtuples)))
    elif args.qids:
        qids = [int(x) for x in args.qids.split(",") if x.strip()]
    else:
        n = min(args.sample, len(qtuples))
        step = max(1, (len(qtuples) - 122 - 1) // max(n - 1, 1))
        qids = sorted({122 + i * step for i in range(n)})

    print(f"# pure-Python brute-force baseline: boxes={len(state)} "
          f"queries={len(qids)} round={args.round}", file=sys.stderr)
    t_start = time.perf_counter()
    times = []
    counts = []
    for idx, qid in enumerate(qids):
        t0 = time.perf_counter_ns()
        ref = query_reference(state, qtuples[qid])
        times.append(time.perf_counter_ns() - t0)
        counts.append(ref.count)
        if (idx + 1) % 25 == 0:
            print(f"#   {idx + 1}/{len(qids)} elapsed={time.perf_counter() - t_start:.1f}s",
                  file=sys.stderr)
    total_s = time.perf_counter() - t_start
    times.sort()
    med = times[len(times) // 2] / 1e9
    out = {
        "baseline": "pure_python_full_scan",
        "active_boxes": len(state),
        "queries_run": len(qids),
        "total_seconds": round(total_s, 4),
        "per_query_median_ms": round(med * 1000, 4),
        "per_query_p99_ms": round(times[min(len(times) - 1, int(len(times) * 0.99))] / 1e6, 4),
        "projected_full_14k_seconds": round(med * 14000, 2),
        "collision_hits_seen": sum(1 for c in counts if c > 0),
    }
    print(json.dumps(out, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
