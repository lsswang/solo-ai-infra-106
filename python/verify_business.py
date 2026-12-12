"""
verify_business.py - Verification track 2: dispatch linkage + sealed orders.

Runs the exact end-to-end narrative against the compiled kernel and a local
single-file SQLite database (data/dispatch.db):

  B1. v1 initial topology, A01 main path clear + all signals green
      -> CRN-A01-0001 persisted as DISPATCH_RUN (normal operation).
  B2. Topology upgrade to v7 adds the level-5 maintenance fence in A01; the
      same main path now returns 4 collisions (min id 50001, exact volume
      156,000,000) -> CRN-A01-0002 flips to COLLISION_ABORT.
  B3. Collision result unchanged, only the emergency-stop switch is tripped
      -> CRN-A01-0003 ESTOP_LOCKED.
  B4. Collision result unchanged, only load over-limit signal is bad
      -> CRN-A01-0004 OVERLOAD_REJECT.
  B5. Adjacent A02 path is obstacle-free and every signal is green
      -> CRN-A02-0001 DISPATCH_RUN.
  B6. Missing safety-officer approval on the clear A02 path
      -> CRN-A02-0002 NO_SAFETY_APPROVAL.
  B7. Control: replaying the pre-fence topology v6 snapshot (whose main path
      is genuinely clear = the missed interception) with topo_version=6 while
      the console current is 7 -> CRN-A01-STALE-V6 refused STALE_TOPOLOGY_REJECT.
  B8. Historical orders are read-only sealed by instruction number: SQL
      UPDATE/DELETE through the console AND through an independent raw
      connection are blocked by triggers; duplicate instruction numbers are
      rejected; the SHA-256 hash chain verifies.

Writes data/business_report.json and returns the report dict.
"""
from __future__ import annotations

import json
import sqlite3
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import dataset as D
from wengine_ffi import Engine, Result
from dispatch import (DispatchConsole,
                      RUN, COLLISION_ABORT, ESTOP_LOCKED,
                      OVERLOAD_REJECT, NO_SAFETY_APPROVAL,
                      STALE_TOPOLOGY_REJECT)

DATA_DIR = Path(__file__).resolve().parent.parent / "data"
DB_PATH = DATA_DIR / "dispatch.db"
REPORT_PATH = DATA_DIR / "business_report.json"

A01 = "A01_MAIN"
A02 = "A02_ADJACENT"


def _fresh_db() -> None:
    for suffix in ("", "-journal", "-wal", "-shm"):
        p = DATA_DIR / f"dispatch.db{suffix}"
        if p.exists():
            p.unlink()


def run(verbose: bool = True) -> dict:
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    _fresh_db()
    report: dict = {"track": "business", "db_path": str(DB_PATH),
                    "scenarios": [], "tamper": {}, "all_pass": False}

    def scenario(sid: str, title: str, order: str, expected: str,
                 row, extra: dict | None = None) -> bool:
        ok = row.decision == expected
        item = {
            "id": sid, "title": title, "order_no": order,
            "expected_decision": expected, "actual_decision": row.decision,
            "allowed": bool(row.allowed), "ok": ok,
            "topo_version": row.topo_version,
            "collision": {"count": row.collision_count,
                          "max_level": row.max_level,
                          "min_id": row.min_collision_id,
                          "volume": row.volume},
            "signals": {"estop": bool(row.estop), "load_ok": bool(row.load_ok),
                        "safety_approved": bool(row.safety_approved)},
            "reason": row.reason,
        }
        if extra:
            item.update(extra)
        report["scenarios"].append(item)
        if verbose:
            print(f"  [{'PASS' if ok else 'FAIL'}] {sid} {title}: "
                  f"{order} -> {row.decision} (allowed={bool(row.allowed)})")
            if not ok:
                print(f"         reason: {row.reason}")
        return ok

    print("== Track 2: dispatch linkage & sealed orders (SQLite) ==")

    boxes = D.build_initial_boxes()
    rounds = D.build_rounds()
    eng = Engine(boxes)

    console = DispatchConsole(DB_PATH, current_version=1)
    console.register_topology(1, "initial topology: 36000 envelopes", D.N_INITIAL)

    all_ok = True

    # --- B1: normal run on v1 before the fence upgrade --------------------
    r_main_v1 = eng.query_one(D.MAIN_PATH)
    assert r_main_v1.count == 0, r_main_v1
    o1 = console.issue(order_no="CRN-A01-0001", aisle=A01, topo_version=1,
                        collision=r_main_v1, estop=False, load_ok=True,
                        safety_approved=True, note="normal production run")
    all_ok &= scenario("B1_normal_before_upgrade",
                       "A01 clear at topology v1 -> normal run",
                       "CRN-A01-0001", RUN, o1)

    # Advance the engine through rounds 1..5 (versions 2..6), capturing the
    # pre-fence main-path result (the old topology that misses the fence).
    r_main_v6 = None
    for rnd in rounds[:5]:
        v = eng.apply(rnd.ops)
        console.register_topology(v, rnd.name, eng.count)
    r_main_v6 = eng.query_one(D.MAIN_PATH)

    # Round 6: fence deployment -> version 7.
    v7 = eng.apply(rounds[5].ops)
    assert v7 == 7, v7
    console.register_topology(v7, rounds[5].name, eng.count)
    r_main_v7 = eng.query_one(D.MAIN_PATH)
    r_adj_v7 = eng.query_one(D.ADJ_PATH)

    fence_evidence = {
        "pre_fence_v6_main_count": r_main_v6.count,
        "post_fence_v7_main": r_main_v7.as_dict(),
        "expected_post_fence": D.MAIN_FENCE_EXPECT,
        "fence_geometry_volume_check": (
            r_main_v7.count == D.MAIN_FENCE_EXPECT["count"] and
            r_main_v7.max_level == D.MAIN_FENCE_EXPECT["max_level"] and
            r_main_v7.min_id == D.MAIN_FENCE_EXPECT["min_id"] and
            r_main_v7.volume == D.MAIN_FENCE_EXPECT["volume"]),
    }
    report["fence_evidence"] = fence_evidence
    if verbose:
        print(f"  fence evidence: v6 main count={r_main_v6.count} "
              f"(old topology misses); v7 main={r_main_v7}")
    all_ok &= fence_evidence["fence_geometry_volume_check"]
    all_ok &= r_main_v6.count == 0  # the control is meaningful only if old view is clear
    all_ok &= r_adj_v7.count == 0

    # --- B2: fence collision flips A01 to collision abort -----------------
    o2 = console.issue(order_no="CRN-A01-0002", aisle=A01, topo_version=7,
                        collision=r_main_v7, estop=False, load_ok=True,
                        safety_approved=True,
                        note="post-upgrade fence collision")
    all_ok &= scenario("B2_fence_collision_abort",
                       "v7 high-risk fence -> collision abort flip",
                       "CRN-A01-0002", COLLISION_ABORT, o2)

    # --- B3: only estop tripped, same collision payload --------------------
    o3 = console.issue(order_no="CRN-A01-0003", aisle=A01, topo_version=7,
                        collision=r_main_v7, estop=True, load_ok=True,
                        safety_approved=True,
                        note="emergency stop pressed during fence state")
    all_ok &= scenario("B3_estop_lockout",
                       "collision unchanged + estop only -> estop locked",
                       "CRN-A01-0003", ESTOP_LOCKED, o3,
                       extra={"collision_unchanged": o3.collision_count == 4})

    # --- B4: only load overload, same collision payload --------------------
    o4 = console.issue(order_no="CRN-A01-0004", aisle=A01, topo_version=7,
                        collision=r_main_v7, estop=False, load_ok=False,
                        safety_approved=True,
                        note="pallet weight/format compliance failure")
    all_ok &= scenario("B4_overload_reject",
                       "collision unchanged + load over-limit only -> overload reject",
                       "CRN-A01-0004", OVERLOAD_REJECT, o4,
                       extra={"collision_unchanged": o4.collision_count == 4})

    # --- B5: adjacent clear aisle, all signals green -> run ---------------
    o5 = console.issue(order_no="CRN-A02-0001", aisle=A02, topo_version=7,
                        collision=r_adj_v7, estop=False, load_ok=True,
                        safety_approved=True,
                        note="adjacent aisle clear")
    all_ok &= scenario("B5_adjacent_aisle_run",
                       "A02 obstacle-free + signals ready -> dispatch run",
                       "CRN-A02-0001", RUN, o5)

    # --- B6: missing safety approval on clear A02 -> refused --------------
    o6 = console.issue(order_no="CRN-A02-0002", aisle=A02, topo_version=7,
                        collision=r_adj_v7, estop=False, load_ok=True,
                        safety_approved=False,
                        note="safety officer review pending")
    all_ok &= scenario("B6_missing_safety_approval",
                       "clear path but no officer permit -> no approval",
                       "CRN-A02-0002", NO_SAFETY_APPROVAL, o6)

    # --- B7: stale topology replay control --------------------------------
    o7 = console.issue(order_no="CRN-A01-STALE-V6", aisle=A01, topo_version=6,
                        collision=r_main_v6, estop=False, load_ok=True,
                        safety_approved=True,
                        note="replayed pre-fence snapshot (stale version)")
    all_ok &= scenario("B7_stale_topology_control",
                       "old v6 snapshot misses fence but version gate fails closed",
                       "CRN-A01-STALE-V6", STALE_TOPOLOGY_REJECT, o7,
                       extra={"stale_snapshot_collision_count": r_main_v6.count,
                              "current_version": console.current_version})

    # --- B8: sealing / tamper resistance ----------------------------------
    upd_blocked, upd_err = console.attempt_update(
        "CRN-A01-0001", decision=COLLISION_ABORT, allowed=0)
    del_blocked, del_err = console.attempt_delete("CRN-A01-0001")

    # Independent raw connection (different sqlite3 handle) must also be gated.
    raw = sqlite3.connect(str(DB_PATH))
    raw_blocked = False
    raw_err = ""
    try:
        raw.execute("UPDATE orders SET decision='DISPATCH_RUN' "
                    "WHERE order_no='CRN-A01-0002'")
        raw.commit()
    except sqlite3.Error as exc:
        raw_blocked = True
        raw_err = f"{type(exc).__name__}: {exc}"
        raw.rollback()
    finally:
        raw.close()

    # Duplicate instruction number is rejected by the primary key.
    dup_blocked = False
    dup_err = ""
    try:
        console.issue(order_no="CRN-A01-0001", aisle=A01, topo_version=1,
                      collision=r_main_v1)
    except ValueError as exc:
        dup_blocked = True
        dup_err = str(exc)

    chain_ok, chain_problems = console.verify_chain()
    untouched = console.get("CRN-A01-0001")
    row0001_intact = (untouched is not None and untouched.decision == RUN
                      and untouched.allowed == 1)
    files = sorted(p.name for p in DATA_DIR.glob("dispatch.db*"))
    single_file = files == ["dispatch.db"]

    tamper = {
        "update_blocked_by_trigger": upd_blocked, "update_error": upd_err,
        "delete_blocked_by_trigger": del_blocked, "delete_error": del_err,
        "raw_connection_update_blocked": raw_blocked, "raw_error": raw_err,
        "duplicate_order_no_rejected": dup_blocked, "duplicate_error": dup_err,
        "hash_chain_verified": chain_ok, "chain_problems": chain_problems,
        "historical_row_0001_unchanged": row0001_intact,
        "db_files": files, "single_relation_file": single_file,
        "order_count": console.count(),
        "topology_versions": console.topology_versions(),
    }
    report["tamper"] = tamper
    if verbose:
        print(f"  [{'PASS' if upd_blocked else 'FAIL'}] B8a UPDATE sealed: {upd_err}")
        print(f"  [{'PASS' if del_blocked else 'FAIL'}] B8b DELETE sealed: {del_err}")
        print(f"  [{'PASS' if raw_blocked else 'FAIL'}] B8c raw connection UPDATE blocked: {raw_err}")
        print(f"  [{'PASS' if dup_blocked else 'FAIL'}] B8d duplicate order_no rejected")
        print(f"  [{'PASS' if chain_ok else 'FAIL'}] B8e hash chain verified "
              f"({console.count()} orders)")
        print(f"  [{'PASS' if row0001_intact else 'FAIL'}] B8f CRN-A01-0001 unchanged")
        print(f"  [{'PASS' if single_file else 'FAIL'}] B8g single SQLite file: {files}")

    all_ok &= all([upd_blocked, del_blocked, raw_blocked, dup_blocked,
                   chain_ok, row0001_intact, single_file])

    report["all_pass"] = all_ok
    REPORT_PATH.write_text(json.dumps(report, ensure_ascii=False, indent=2,
                                       default=str))
    console.close()
    eng.close()
    if verbose:
        print(f"== business track {'PASS' if all_ok else 'FAIL'} "
              f"(report -> {REPORT_PATH}) ==")
    return report


if __name__ == "__main__":
    rep = run()
    sys.exit(0 if rep["all_pass"] else 1)
