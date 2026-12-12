"""
verify_precision.py - Verification track 1: numerical precision and views.

Checks
------
P1. Native C++ self test (BVH vs brute-force randomized, overflow, contacts).
P2. All 8 change rounds: engine dump exactly matches the Python-mutated
    expected active set (ids / levels / six bounds / counts) -> no residue,
    no lost update, no duplicate.
P3. Per round, a stratified query subset matches the native Python brute-force
    oracle field-for-field (count, max level, min id at max, exact volume).
P4. Every precision edge world (zero-thickness planes, face contacts, nested
    envelopes, empty void, P^3 int128 traps) matches oracle + hard-coded
    expectations, under both forward and reverse query slices.
P5. All 14,000 queries: forward vs reverse negative-stride query views are
    fully identical after mapping back to logical qid.
P6. The full 14k batch is identical when the 36k obstacle matrix is loaded
    through (a) contiguous SoA, (b) reverse negative-stride SoA, (c) packed AoS
    matrix column slice, (d) reversed AoS matrix slice.

Writes data/precision_report.json and returns the report dict.
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import dataset as D
from wengine_ffi import Engine, Box, native_selftest, library_version
from oracle import query_reference, results_match, explain_mismatch

DATA_DIR = Path(__file__).resolve().parent.parent / "data"
REPORT_PATH = DATA_DIR / "precision_report.json"

# Stratified per-round oracle queries: the two pinned business paths plus 14
# spread bulk queries (fixed qids into the 14k logical batch).
ROUND_QIDS = [0, 1] + [122 + i * 617 for i in range(14)]
# Final-state curated oracle set: all 122 special queries + 38 spread bulk.
FINAL_ORACLE_QIDS = list(range(0, 122)) + [122 + i * 367 for i in range(38)]


def _mutate_expected(byid: dict[int, Box], rounds: list[D.Round], upto: int) -> None:
    for r in rounds[:upto]:
        for o in r.ops:
            if o.op == 1:  # ADD
                byid[o.id] = Box(o.id, o.level, o.x0, o.y0, o.z0,
                                  o.x1, o.y1, o.z1)
            elif o.op == 2:  # REMOVE
                byid.pop(o.id, None)
            elif o.op == 3:  # UPDATE
                byid[o.id] = Box(o.id, o.level, o.x0, o.y0, o.z0,
                                  o.x1, o.y1, o.z1)


def run(verbose: bool = True) -> dict:
    t_start = time.perf_counter()
    report: dict = {"track": "precision", "checks": [], "all_pass": False}

    def record(name: str, ok: bool, detail: str = "", **extra):
        item = {"name": name, "ok": bool(ok), "detail": detail}
        item.update(extra)
        report["checks"].append(item)
        if verbose:
            print(f"  [{'PASS' if ok else 'FAIL'}] {name} {('— ' + detail) if detail else ''}")
        return ok

    print("== Track 1: precision / 128-bit / views / round residue ==")
    print(f"  engine: {library_version()}")

    # P1: native self test (its own output is printed by the C side).
    print("  -- P1 native C++ self test --")
    rc = native_selftest()
    record("native_cpp_selftest", rc == 0, f"we_selftest rc={rc}")

    boxes = D.build_initial_boxes()
    rounds = D.build_rounds()
    queries = D.build_queries()
    qtuples = D.query_tuples(queries)

    # Python expected state starts as id -> Box.
    expected_by_id = {b.id: b for b in boxes}

    # One evolving engine through all eight rounds.
    eng = Engine(boxes)
    record("initial_load_36000", eng.count == D.N_INITIAL,
           f"count={eng.count} version={eng.version}")

    round_results = []
    residue_ok_all = True
    oracle_mismatches = []

    for r in rounds:
        v = eng.apply(r.ops)
        _mutate_expected(expected_by_id, rounds, r.index)  # apply this round's ops
        expected_list = list(expected_by_id.values())
        expected_count = D.expected_active_count_after(rounds, r.index)

        # P2: exact dump comparison.
        dump = eng.dump()
        dump_by_id = {b.id: b for b in dump}
        dump_match = (
            eng.count == expected_count == len(dump) == len(expected_list)
            and set(dump_by_id) == set(expected_by_id)
        )
        field_diffs = 0
        if dump_match:
            for bid, eb in expected_by_id.items():
                db = dump_by_id[bid]
                if db != eb:
                    field_diffs += 1
                    if field_diffs <= 3:
                        print(f"    field diff round {r.index} id {bid}: "
                              f"engine={db} expected={eb}")
            dump_match = field_diffs == 0
        residue_ok_all &= dump_match

        # P3: stratified oracle comparison.
        r_mism = 0
        for qid in ROUND_QIDS:
            q = qtuples[qid]
            er = eng.query_one(q)
            ref = query_reference(expected_list, q)
            if not results_match(er, ref):
                r_mism += 1
                oracle_mismatches.append((r.index, qid, explain_mismatch(er, ref)))
        round_results.append({
            "round": r.index, "name": r.name, "version": v,
            "engine_count": eng.count, "expected_count": expected_count,
            "dump_exact_match": dump_match, "field_diffs": field_diffs,
            "oracle_queries": len(ROUND_QIDS), "oracle_mismatches": r_mism,
        })
        record(f"round_{r.index}_{r.name[:28]}",
               dump_match and r_mism == 0 and v == r.version,
               f"v={v} count={eng.count}/{expected_count} dump={'exact' if dump_match else 'DIFF'} "
               f"oracle_mismatch={r_mism}")

    record("P2_eight_round_add_delete_no_residue", residue_ok_all,
           "all dumps exactly equal Python expected active sets",
           rounds=round_results)
    record("P3_per_round_python_oracle", not oracle_mismatches,
           f"{len(rounds) * len(ROUND_QIDS)} round-query comparisons",
           mismatches=oracle_mismatches[:10])

    # Final expected list after all 8 rounds.
    final_boxes = list(expected_by_id.values())
    record("final_active_count_36008", len(final_boxes) == 36_008,
           f"final={len(final_boxes)}")

    # P4: edge worlds.
    edge_summary = []
    edge_all_ok = True
    for world in D.edge_worlds():
        we = Engine(list(world.boxes))
        case_q = [c.query for c in world.cases]
        fwd = we.query(case_q, "forward")
        rev, _ = we.query_batch(case_q, "reverse")
        world_ok = True
        for case, er, rr in zip(world.cases, fwd, rev):
            ref = query_reference(list(world.boxes), case.query)
            hard = True
            if case.expect_count is not None:
                hard &= er.count == case.expect_count
            if case.expect_level is not None:
                hard &= er.max_level == case.expect_level
            if case.expect_min_id is not None:
                hard &= er.min_id == case.expect_min_id
            if case.expect_volume is not None:
                hard &= er.volume == case.expect_volume
            ok = results_match(er, ref) and er == rr and hard
            if not ok:
                world_ok = False
                edge_all_ok = False
                print(f"    EDGE FAIL {world.name}/{case.name}: "
                      f"{explain_mismatch(er, ref)} rev_eq={er == rr} hard={hard}")
        edge_summary.append({"world": world.name,
                              "cases": len(world.cases), "ok": world_ok})
        record(f"P4_edge_{world.name}", world_ok,
               f"{len(world.cases)} cases vs oracle+hard+reverse")
        we.close()
    record("P4_zero_volume_plane_nested_overflow", edge_all_ok,
           "contact volume 0 still counted; P^3 exact in 128-bit")

    # P5: full 14k forward vs reverse query views on the evolved engine.
    t0 = time.perf_counter()
    fwd_all, fwd_lat = eng.query_batch(qtuples, "forward", timing=True)
    t_fwd = (time.perf_counter() - t0) * 1000
    t0 = time.perf_counter()
    rev_all, rev_lat = eng.query_batch(qtuples, "reverse", timing=True)
    t_rev = (time.perf_counter() - t0) * 1000
    view_mismatch = [i for i, (a, b) in enumerate(zip(fwd_all, rev_all)) if a != b]
    record("P5_full_14k_forward_vs_reverse_query_view",
           not view_mismatch,
           f"mismatches={len(view_mismatch)} fwd_batch_ms={t_fwd:.2f} "
           f"rev_batch_ms={t_rev:.2f}")

    # P5b: curated final-state oracle over 160 queries.
    final_mism = []
    for qid in FINAL_ORACLE_QIDS:
        q = qtuples[qid]
        er = fwd_all[qid]  # fwd_all is in logical qid order
        ref = query_reference(final_boxes, q)
        if not results_match(er, ref):
            final_mism.append((qid, explain_mismatch(er, ref)))
    record("P5b_final_state_curated_python_oracle_160", not final_mism,
           f"queries={len(FINAL_ORACLE_QIDS)} mismatches={len(final_mism)}",
           mismatches=final_mism[:10])

    # P6: obstacle matrix slice orientations, full 14k comparison.
    view_engines = {}
    try:
        view_engines["reverse_soa"] = Engine().load_reverse_strided(final_boxes)
        view_engines["aos_matrix"] = Engine().load_aos_matrix(final_boxes, reverse=False)
        view_engines["reverse_aos_matrix"] = Engine().load_aos_matrix(final_boxes, reverse=True)
        orient_ok = True
        orient_details = []
        for name, ve in view_engines.items():
            vr = ve.query(qtuples, "forward")
            bad = sum(1 for a, b in zip(fwd_all, vr) if a != b)
            orient_details.append(f"{name}:mismatch={bad}")
            orient_ok &= bad == 0
        record("P6_obstacle_slice_orientations_full_14k", orient_ok,
               "; ".join(orient_details))
    finally:
        for ve in view_engines.values():
            ve.close()
    eng.close()

    report["rounds"] = round_results
    report["edge_worlds"] = edge_summary
    report["dual_view"] = {
        "queries": len(qtuples),
        "forward_batch_wall_ms": round(t_fwd, 3),
        "reverse_batch_wall_ms": round(t_rev, 3),
        "view_mismatches": len(view_mismatch),
    }
    report["elapsed_s"] = round(time.perf_counter() - t_start, 3)
    report["all_pass"] = all(c["ok"] for c in report["checks"])

    DATA_DIR.mkdir(parents=True, exist_ok=True)
    REPORT_PATH.write_text(json.dumps(report, ensure_ascii=False, indent=2))
    if verbose:
        print(f"== precision track {'PASS' if report['all_pass'] else 'FAIL'} "
              f"({report['elapsed_s']}s, report -> {REPORT_PATH}) ==")
    return report


if __name__ == "__main__":
    rep = run()
    sys.exit(0 if rep["all_pass"] else 1)
