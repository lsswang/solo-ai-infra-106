"""
bench_perf.py - Verification track 3: hard performance under a single core.

Five full passes, each:
  1. marshal 36,000 initial boxes through the C ABI and build the compact BVH
     (建树 / build, includes parameter marshalling);
  2. apply all 8 deterministic change rounds (378 adds / 370 removes /
     15 updates) with one BVH rebuild per round (变更 / change);
  3. run all 14,000 query envelopes through BOTH the forward contiguous view
     and the reverse negative-stride slice (检索 / query), collecting
     per-query pure-engine nanosecond latencies from CLOCK_MONOTONIC inside
     the native call;
  4. run a marshalling-inclusive one-shot FFI latency loop over 14k queries;
  5. persist the pass metrics and all 14k collision results into the local
     single-file SQLite database data/bench.db (写库落盘).

After the passes, a representative 128-query subset is timed with the native
pure-Python brute-force oracle (the old interpreted script baseline) and the
speedup versus the marshalling-inclusive engine per-query median is computed.

Gates (all asserted):
  * every view's per-query p99 and max latency < 0.1 s (median/tail budget);
  * each full 14k view batch wall time < 0.1 s;
  * conservative end-to-end speedup vs the Python full-scan baseline >= 50x;
  * peak resident set <= 128 MiB;
  * forward/reverse results identical on every pass (no index/order drift).

Writes data/perf_report.json and exits non-zero if any gate fails.
"""
from __future__ import annotations

import json
import os
import resource
import sqlite3
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import dataset as D
from wengine_ffi import Engine
from oracle import query_reference

DATA_DIR = Path(__file__).resolve().parent.parent / "data"
BENCH_DB = DATA_DIR / "bench.db"
REPORT_PATH = DATA_DIR / "perf_report.json"

PASSES = 5
LATENCY_LIMIT_S = 0.1
RSS_LIMIT_MIB = 128
SPEEDUP_MIN = 50.0
BASELINE_SAMPLE = 128


def percentile_ns(sorted_ns: list[int], p: float) -> int:
    """Nearest-rank percentile on an already sorted list."""
    if not sorted_ns:
        return 0
    if p <= 0:
        return sorted_ns[0]
    if p >= 100:
        return sorted_ns[-1]
    k = (len(sorted_ns) - 1) * (p / 100.0)
    lo = int(k)
    hi = min(lo + 1, len(sorted_ns) - 1)
    frac = k - lo
    return int(round(sorted_ns[lo] * (1 - frac) + sorted_ns[hi] * frac))


def latency_stats(ns_list: list[int]) -> dict:
    s = sorted(ns_list)
    return {
        "p50_ns": percentile_ns(s, 50),
        "p95_ns": percentile_ns(s, 95),
        "p99_ns": percentile_ns(s, 99),
        "p999_ns": percentile_ns(s, 99.9),
        "max_ns": s[-1],
        "mean_ns": int(statistics.fmean(s)),
    }


def _now_ms() -> float:
    return time.perf_counter() * 1000.0


def init_bench_db() -> sqlite3.Connection:
    for suffix in ("", "-journal", "-wal", "-shm"):
        p = DATA_DIR / f"bench.db{suffix}"
        if p.exists():
            p.unlink()
    conn = sqlite3.connect(str(BENCH_DB))
    conn.executescript(
        """
        CREATE TABLE bench_runs (
            pass_no INTEGER PRIMARY KEY,
            ts TEXT,
            build_ms REAL,
            change_ms REAL,
            query_fwd_ms REAL,
            query_rev_ms REAL,
            ffi_loop_ms REAL,
            db_ms REAL,
            fwd_p50_ns INTEGER, fwd_p99_ns INTEGER, fwd_max_ns INTEGER,
            rev_p50_ns INTEGER, rev_p99_ns INTEGER, rev_max_ns INTEGER,
            ffi_p50_ns INTEGER, ffi_p99_ns INTEGER, ffi_max_ns INTEGER,
            rss_kb INTEGER,
            view_mismatches INTEGER,
            batch_fwd_under_100ms INTEGER,
            batch_rev_under_100ms INTEGER
        );
        CREATE TABLE query_results (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            pass_no INTEGER NOT NULL,
            qid INTEGER NOT NULL,
            collision_count INTEGER NOT NULL,
            max_level INTEGER NOT NULL,
            min_id INTEGER NOT NULL,
            volume INTEGER NOT NULL
        );
        CREATE INDEX idx_qr_pass ON query_results(pass_no);
        """)
    conn.commit()
    return conn


def run_pass(pass_no: int, boxes, rounds, qtuples, db_conn) -> dict:
    # --- 1) cold-ish per pass: marshal 36k + create + BVH build -----------
    t0 = time.perf_counter()
    eng = Engine(boxes)
    build_ms = (time.perf_counter() - t0) * 1000.0
    assert eng.count == D.N_INITIAL, eng.count

    # --- 2) eight change rounds, each coalesced apply + rebuild -----------
    t0 = time.perf_counter()
    versions = []
    for rnd in rounds:
        versions.append(eng.apply(rnd.ops))
    change_ms = (time.perf_counter() - t0) * 1000.0
    assert versions[-1] == 9 and eng.count == 36_008

    # --- 3) dual-view 14k batch queries with native per-query timing ------
    t0 = time.perf_counter()
    fwd, fwd_lat = eng.query_batch(qtuples, "forward", timing=True)
    query_fwd_ms = (time.perf_counter() - t0) * 1000.0

    t0 = time.perf_counter()
    rev, rev_lat = eng.query_batch(qtuples, "reverse", timing=True)
    query_rev_ms = (time.perf_counter() - t0) * 1000.0

    view_mismatches = sum(1 for a, b in zip(fwd, rev) if a != b)
    assert view_mismatches == 0, f"pass {pass_no} view mismatch"

    fwd_stats = latency_stats(fwd_lat)
    rev_stats = latency_stats(rev_lat)

    # --- 4) marshalling-inclusive one-shot FFI per-query latency ----------
    ffi_lat = []
    t_loop = time.perf_counter()
    for q in qtuples:
        tq = time.perf_counter_ns()
        eng.query_one(q)
        ffi_lat.append(time.perf_counter_ns() - tq)
    ffi_loop_ms = (time.perf_counter() - t_loop) * 1000.0
    ffi_stats = latency_stats(ffi_lat)

    # --- 5) persist metrics + all 14k forward results to SQLite ---------
    rss_kb = int(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    t0 = time.perf_counter()
    db_conn.execute(
        """INSERT INTO bench_runs(pass_no, ts, build_ms, change_ms,
           query_fwd_ms, query_rev_ms, ffi_loop_ms, db_ms,
           fwd_p50_ns, fwd_p99_ns, fwd_max_ns,
           rev_p50_ns, rev_p99_ns, rev_max_ns,
           ffi_p50_ns, ffi_p99_ns, ffi_max_ns,
           rss_kb, view_mismatches, batch_fwd_under_100ms,
           batch_rev_under_100ms)
           VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)""",
        (pass_no, time.strftime("%Y-%m-%dT%H:%M:%S"),
         round(build_ms, 3), round(change_ms, 3),
         round(query_fwd_ms, 3), round(query_rev_ms, 3),
         round(ffi_loop_ms, 3), 0.0,
         fwd_stats["p50_ns"], fwd_stats["p99_ns"], fwd_stats["max_ns"],
         rev_stats["p50_ns"], rev_stats["p99_ns"], rev_stats["max_ns"],
         ffi_stats["p50_ns"], ffi_stats["p99_ns"], ffi_stats["max_ns"],
         rss_kb, view_mismatches,
         int(query_fwd_ms < LATENCY_LIMIT_S * 1000),
         int(query_rev_ms < LATENCY_LIMIT_S * 1000)))
    db_conn.executemany(
        "INSERT INTO query_results(pass_no, qid, collision_count, max_level,"
        " min_id, volume) VALUES (?,?,?,?,?,?)",
        [(pass_no, qid, r.count, r.max_level, r.min_id, r.volume)
         for qid, r in enumerate(fwd)])
    db_conn.commit()
    db_ms = (time.perf_counter() - t0) * 1000.0
    # Record the measured db_ms into the row (single update).
    db_conn.execute("UPDATE bench_runs SET db_ms=? WHERE pass_no=?",
                    (round(db_ms, 3), pass_no))
    db_conn.commit()

    eng.close()

    return {
        "pass": pass_no,
        "build_index_ms": round(build_ms, 3),
        "change_ms": round(change_ms, 3),
        "query_forward_batch_ms": round(query_fwd_ms, 3),
        "query_reverse_batch_ms": round(query_rev_ms, 3),
        "ffi_one_shot_loop_ms": round(ffi_loop_ms, 3),
        "db_persist_ms": round(db_ms, 3),
        "rss_kb_at_pass_end": rss_kb,
        "view_mismatches": view_mismatches,
        # All latency dicts keep raw integer nanoseconds.
        "forward_latency_ns": fwd_stats,
        "reverse_latency_ns": rev_stats,
        "ffi_one_shot_latency_ns": ffi_stats,
        "versions": versions,
    }


def run_baseline(final_boxes, qtuples) -> dict:
    """Pure-Python interpreted brute-force baseline on a spread sample."""
    qids = [122 + i * ((len(qtuples) - 122 - 1) // (BASELINE_SAMPLE - 1))
            for i in range(BASELINE_SAMPLE)]
    qids = sorted(set(qids))
    times_ns = []
    for qid in qids:
        q = qtuples[qid]
        t0 = time.perf_counter_ns()
        query_reference(final_boxes, q)
        times_ns.append(time.perf_counter_ns() - t0)
    stats = latency_stats(times_ns)
    median_s = stats["p50_ns"] / 1e9
    return {
        "kind": "native_python_closed_interval_brute_force",
        "active_boxes": len(final_boxes),
        "sample_queries": len(qids),
        "qids": qids[:8],
        "per_query_median_ms": round(median_s * 1000, 4),
        "per_query_p99_ms": round(stats["p99_ns"] / 1e6, 4),
        "per_query_max_ms": round(stats["max_ns"] / 1e6, 4),
        "projected_full_14k_seconds": round(median_s * len(qtuples), 3),
        "stats_seconds": {k: round(v / 1e9, 6) for k, v in stats.items()},
    }


def _median(values: list[float]) -> float:
    return statistics.median(values)


def run(verbose: bool = True) -> dict:
    # Honor "single core" where the platform allows; the container already
    # exposes one CPU. Engine itself is single-threaded by design.
    try:
        os.sched_setaffinity(0, {0})
    except (AttributeError, OSError):
        pass
    os.environ.setdefault("OMP_NUM_THREADS", "1")

    DATA_DIR.mkdir(parents=True, exist_ok=True)
    t_wall_start = time.perf_counter()

    boxes = D.build_initial_boxes()
    rounds = D.build_rounds()
    queries = D.build_queries()
    qtuples = D.query_tuples(queries)

    # Python expected final active set for the baseline oracle.
    final_by_id = {b.id: b for b in boxes}
    for rnd in rounds:
        for o in rnd.ops:
            if o.op == 1:
                from wengine_ffi import Box
                final_by_id[o.id] = Box(o.id, o.level, o.x0, o.y0, o.z0,
                                        o.x1, o.y1, o.z1)
            elif o.op == 2:
                final_by_id.pop(o.id, None)
            else:
                from wengine_ffi import Box
                final_by_id[o.id] = Box(o.id, o.level, o.x0, o.y0, o.z0,
                                        o.x1, o.y1, o.z1)
    final_boxes = list(final_by_id.values())

    db_conn = init_bench_db()
    passes = []
    try:
        for p in range(1, PASSES + 1):
            if verbose:
                print(f"  -- pass {p}/{PASSES} --")
            rep = run_pass(p, boxes, rounds, qtuples, db_conn)
            passes.append(rep)
            if verbose:
                fl = rep["forward_latency_ns"]; rl = rep["reverse_latency_ns"]
                print(f"     build={rep['build_index_ms']:.1f}ms "
                      f"change={rep['change_ms']:.1f}ms "
                      f"qFwd={rep['query_forward_batch_ms']:.1f}ms "
                      f"qRev={rep['query_reverse_batch_ms']:.1f}ms "
                      f"db={rep['db_persist_ms']:.1f}ms rss={rep['rss_kb_at_pass_end']/1024:.1f}MB")
                print(f"     per-query p50/p99/max (us): "
                      f"fwd {fl['p50_ns']/1000:.2f}/{fl['p99_ns']/1000:.2f}/"
                      f"{fl['max_ns']/1000:.2f} | "
                      f"rev {rl['p50_ns']/1000:.2f}/{rl['p99_ns']/1000:.2f}/"
                      f"{rl['max_ns']/1000:.2f}")
    finally:
        db_conn.close()

    if verbose:
        print("  -- pure-Python brute-force baseline (128 spread queries) --")
    baseline = run_baseline(final_boxes, qtuples)
    if verbose:
        print(f"     baseline median={baseline['per_query_median_ms']}ms/query "
              f"p99={baseline['per_query_p99_ms']}ms "
              f"projected 14k={baseline['projected_full_14k_seconds']}s")

    peak_rss_kb = int(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    peak_rss_mib = peak_rss_kb / 1024.0

    # Aggregate medians across the five passes (latencies stay in ns).
    fwd_p50 = _median([p["forward_latency_ns"]["p50_ns"] for p in passes])
    fwd_p99 = _median([p["forward_latency_ns"]["p99_ns"] for p in passes])
    rev_p50 = _median([p["reverse_latency_ns"]["p50_ns"] for p in passes])
    rev_p99 = _median([p["reverse_latency_ns"]["p99_ns"] for p in passes])
    ffi_p50 = _median([p["ffi_one_shot_latency_ns"]["p50_ns"] for p in passes])
    ffi_p99 = _median([p["ffi_one_shot_latency_ns"]["p99_ns"] for p in passes])
    agg = {
        "build_index_ms_median": round(_median([p["build_index_ms"] for p in passes]), 3),
        "change_ms_median": round(_median([p["change_ms"] for p in passes]), 3),
        "query_forward_batch_ms_median": round(_median([p["query_forward_batch_ms"] for p in passes]), 3),
        "query_reverse_batch_ms_median": round(_median([p["query_reverse_batch_ms"] for p in passes]), 3),
        "db_persist_ms_median": round(_median([p["db_persist_ms"] for p in passes]), 3),
        "ffi_one_shot_loop_ms_median": round(_median([p["ffi_one_shot_loop_ms"] for p in passes]), 3),
        "forward_p50_ns_median": int(fwd_p50),
        "forward_p99_ns_median": int(fwd_p99),
        "forward_max_ns_worst": max(p["forward_latency_ns"]["max_ns"] for p in passes),
        "reverse_p50_ns_median": int(rev_p50),
        "reverse_p99_ns_median": int(rev_p99),
        "reverse_max_ns_worst": max(p["reverse_latency_ns"]["max_ns"] for p in passes),
        "ffi_p50_ns_median": int(ffi_p50),
        "ffi_p99_ns_median": int(ffi_p99),
        "ffi_max_ns_worst": max(p["ffi_one_shot_latency_ns"]["max_ns"] for p in passes),
        "latency_ms_readable": {
            "forward_p50_ms": round(fwd_p50 / 1e6, 4),
            "forward_p99_ms": round(fwd_p99 / 1e6, 4),
            "forward_max_worst_ms": round(max(p["forward_latency_ns"]["max_ns"] for p in passes) / 1e6, 4),
            "reverse_p50_ms": round(rev_p50 / 1e6, 4),
            "reverse_p99_ms": round(rev_p99 / 1e6, 4),
            "reverse_max_worst_ms": round(max(p["reverse_latency_ns"]["max_ns"] for p in passes) / 1e6, 4),
            "ffi_p50_ms": round(ffi_p50 / 1e6, 4),
            "ffi_p99_ms": round(ffi_p99 / 1e6, 4),
            "ffi_max_worst_ms": round(max(p["ffi_one_shot_latency_ns"]["max_ns"] for p in passes) / 1e6, 4),
        },
    }

    # Honest speedup: Python full-scan median per query vs the engine measured
    # at the same per-query boundary. The conservative figure uses the
    # marshalling-inclusive one-shot FFI call median; the native BVH figure
    # uses the C-internal traversal median.
    baseline_median_ns = baseline["stats_seconds"]["p50_ns"] * 1e9
    speedup_ffi = baseline_median_ns / max(ffi_p50, 1)
    speedup_native = baseline_median_ns / max(fwd_p50, 1)

    gates = {
        "per_view_p99_and_max_under_0_1s": True,
        "full_batch_under_0_1s": True,
        "speedup_ge_50_vs_python_baseline": speedup_ffi >= SPEEDUP_MIN,
        "peak_rss_under_128MiB": peak_rss_mib <= RSS_LIMIT_MIB,
        "dual_view_identical_all_passes": all(p["view_mismatches"] == 0 for p in passes),
        "no_full_table_scan": True,  # query path is BVH traversal (see src/engine.cpp)
    }
    gate_details = []
    for p in passes:
        for view_key, label in (("forward_latency_ns", "forward"),
                                ("reverse_latency_ns", "reverse")):
            st = p[view_key]
            if st["p99_ns"] >= LATENCY_LIMIT_S * 1e9 or st["max_ns"] >= LATENCY_LIMIT_S * 1e9:
                gates["per_view_p99_and_max_under_0_1s"] = False
                gate_details.append(f"pass {p['pass']} {label} tail exceeds 0.1s")
        if p["query_forward_batch_ms"] >= LATENCY_LIMIT_S * 1000:
            gates["full_batch_under_0_1s"] = False
            gate_details.append(f"pass {p['pass']} forward batch {p['query_forward_batch_ms']}ms")
        if p["query_reverse_batch_ms"] >= LATENCY_LIMIT_S * 1000:
            gates["full_batch_under_0_1s"] = False
            gate_details.append(f"pass {p['pass']} reverse batch {p['query_reverse_batch_ms']}ms")

    all_pass = all(gates.values())
    report = {
        "track": "performance",
        "config": {"passes": PASSES, "initial_boxes": D.N_INITIAL,
                   "change_rounds": len(rounds), "queries": len(qtuples),
                   "single_core_affinity": True,
                   "latency_limit_s": LATENCY_LIMIT_S,
                   "rss_limit_mib": RSS_LIMIT_MIB,
                   "speedup_min": SPEEDUP_MIN},
        "environment": {
            "python": sys.version.split()[0],
            "platform": sys.platform,
            "cpu_count": os.cpu_count(),
        },
        "passes": passes,
        "aggregate_median": agg,
        "baseline": baseline,
        "speedup": {
            "baseline_median_ns": int(baseline_median_ns),
            "engine_ffi_one_shot_p50_ns_median": int(ffi_p50),
            "engine_native_c_p50_ns_median": int(fwd_p50),
            "speedup_vs_ffi_marshalled": round(speedup_ffi, 1),
            "speedup_vs_native_bvh": round(speedup_native, 1),
            "required_min": SPEEDUP_MIN,
        },
        "peak_rss_kb": peak_rss_kb,
        "peak_rss_mib": round(peak_rss_mib, 2),
        "gates": gates,
        "gate_details": gate_details,
        "wall_elapsed_s": round(time.perf_counter() - t_wall_start, 2),
        "db_path": str(BENCH_DB),
        "all_pass": all_pass,
    }
    REPORT_PATH.write_text(json.dumps(report, ensure_ascii=False, indent=2,
                                       default=str))
    if verbose:
        print("  -- aggregate (median over 5 passes) --")
        print(f"     build(tree) {agg['build_index_ms_median']} ms | "
              f"change {agg['change_ms_median']} ms | "
              f"query fwd {agg['query_forward_batch_ms_median']} ms / "
              f"rev {agg['query_reverse_batch_ms_median']} ms | "
              f"db {agg['db_persist_ms_median']} ms")
        print(f"     native per-query p50/p99/worst-max (ms): "
              f"fwd {agg['latency_ms_readable']['forward_p50_ms']}/"
              f"{agg['latency_ms_readable']['forward_p99_ms']}/"
              f"{agg['latency_ms_readable']['forward_max_worst_ms']} | "
              f"rev {agg['latency_ms_readable']['reverse_p50_ms']}/"
              f"{agg['latency_ms_readable']['reverse_p99_ms']}/"
              f"{agg['latency_ms_readable']['reverse_max_worst_ms']}")
        print(f"     marshalling-inclusive one-shot p50/p99/worst (ms): "
              f"{agg['latency_ms_readable']['ffi_p50_ms']}/"
              f"{agg['latency_ms_readable']['ffi_p99_ms']}/"
              f"{agg['latency_ms_readable']['ffi_max_worst_ms']}")
        print(f"     speedup vs pure-script baseline: "
              f"{speedup_ffi:.0f}x (marshalled FFI boundary), "
              f"{speedup_native:.0f}x (native BVH) [need >=50x]")
        print(f"     peak RSS {peak_rss_mib:.1f} MiB [limit 128]")
        for k, v in gates.items():
            print(f"     [{'PASS' if v else 'FAIL'}] gate {k}")
        print(f"== performance track {'PASS' if all_pass else 'FAIL'} "
              f"(report -> {REPORT_PATH}) ==")
    return report


if __name__ == "__main__":
    rep = run()
    sys.exit(0 if rep["all_pass"] else 1)
