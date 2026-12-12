"""Fast unit/semantics tests for the compiled engine and dispatch seal."""
from __future__ import annotations

import os
import sqlite3
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))

from wengine_ffi import Engine, Box, Result, WEResult, WEOp, WBox  # noqa: E402
from oracle import query_reference, results_match  # noqa: E402
import dataset as D  # noqa: E402
from dispatch import (DispatchConsole, RUN, COLLISION_ABORT, ESTOP_LOCKED,
                      STALE_TOPOLOGY_REJECT)  # noqa: E402


class TestAbiLayout(unittest.TestCase):
    def test_struct_sizes(self):
        import ctypes
        self.assertEqual(ctypes.sizeof(WEResult), 32)
        self.assertEqual(ctypes.sizeof(WEOp), 64)
        self.assertEqual(ctypes.sizeof(WBox), 64)


class TestClosedIntervalSemantics(unittest.TestCase):
    def setUp(self):
        self.boxes = [
            Box(1, 2, 0, 0, 0, 1000, 1000, 1000),          # cube
            Box(2, 5, 5000, 0, 0, 5000, 1000, 1000),       # zero-thick plane
            Box(3, 4, 100, 100, 100, 200, 200, 200),       # inner
            Box(4, 2, 0, 0, 0, 10000, 10000, 10000),       # outer nested
        ]
        self.eng = Engine(self.boxes)

    def tearDown(self):
        self.eng.close()

    def test_face_contact_counts_but_zero_volume(self):
        # Query touches the plane exactly at x=5000 (zero volume) and also
        # overlaps the large outer envelope id4 (10 km cube) by 1e9 mm^3.
        r = self.eng.query_one((4000, 0, 0, 5000, 1000, 1000))
        self.assertEqual(r.count, 2)
        self.assertEqual(r.max_level, 5)
        self.assertEqual(r.min_id, 2)
        self.assertEqual(r.volume, 1_000_000_000)
        ref = query_reference(self.boxes, (4000, 0, 0, 5000, 1000, 1000))
        self.assertTrue(results_match(r, ref))

    def test_nested_volume_exact(self):
        r = self.eng.query_one((0, 0, 0, 1000, 1000, 1000))
        # cube id1: 1e9 ; inner id3: 1e6 ; outer id4 (10km): intersection 1e9.
        self.assertEqual(r.count, 3)
        self.assertEqual(r.max_level, 4)
        self.assertEqual(r.min_id, 3)
        self.assertEqual(r.volume, 2_001_000_000)
        ref = query_reference(self.boxes, (0, 0, 0, 1000, 1000, 1000))
        self.assertTrue(results_match(r, ref))

    def test_empty_void(self):
        r = self.eng.query_one((90000, 90000, 90000, 90010, 90010, 90010))
        self.assertEqual(r, Result(0, -1, -1, 0))

    def test_overflow_p3_exact_128bit(self):
        p = D.P_BIG
        eng = Engine([Box(910001, 5, 0, 0, 0, p, p, p)])
        try:
            r = eng.query_one((0, 0, 0, p, p, p))
            self.assertEqual(r.volume, D.VOL_P3)
            self.assertGreater(r.volume, 2**63)
            self.assertEqual(r.count, 1)
        finally:
            eng.close()

    def test_reverse_query_view_matches(self):
        qs = [(i * 137 % 1200, i * 91 % 900, i * 53 % 800,
               (i * 137 % 1200) + 300, (i * 91 % 900) + 300,
               (i * 53 % 800) + 300) for i in range(200)]
        fwd = self.eng.query(qs, "forward")
        rev = self.eng.query(qs, "reverse")
        self.assertEqual(fwd, rev)

    def test_reverse_and_aos_load_match(self):
        qs = [(100 * i % 9000, 100 * i % 8000, 100 * i % 2000,
               100 * i % 9000 + 500, 100 * i % 8000 + 500,
               100 * i % 2000 + 500) for i in range(300)]
        fwd = self.eng.query(qs)
        e_rev = Engine().load_reverse_strided(self.boxes)
        e_aos = Engine().load_aos_matrix(self.boxes)
        e_aos_rev = Engine().load_aos_matrix(self.boxes, reverse=True)
        try:
            self.assertEqual(e_rev.query(qs), fwd)
            self.assertEqual(e_aos.query(qs), fwd)
            self.assertEqual(e_aos_rev.query(qs), fwd)
        finally:
            e_rev.close(); e_aos.close(); e_aos_rev.close()


class TestDatasetInvariants(unittest.TestCase):
    def test_counts_and_round_totals(self):
        boxes = D.build_initial_boxes()
        self.assertEqual(len(boxes), 36_000)
        self.assertEqual(len({b.id for b in boxes}), 36_000)
        rounds = D.build_rounds()
        self.assertEqual(len(rounds), 8)
        qs = D.build_queries()
        self.assertEqual(len(qs), 14_000)
        self.assertEqual([q.qid for q in qs], list(range(14_000)))

    def test_main_and_adj_paths_clear_initially(self):
        boxes = D.build_initial_boxes()
        eng = Engine(boxes)
        try:
            self.assertEqual(eng.query_one(D.MAIN_PATH).count, 0)
            self.assertEqual(eng.query_one(D.ADJ_PATH).count, 0)
        finally:
            eng.close()

    def test_fence_round_creates_expected_collision(self):
        boxes = D.build_initial_boxes()
        rounds = D.build_rounds()
        eng = Engine(boxes)
        try:
            for rnd in rounds[:6]:
                eng.apply(rnd.ops)
            r = eng.query_one(D.MAIN_PATH)
            self.assertEqual(r.count, 4)
            self.assertEqual(r.max_level, 5)
            self.assertEqual(r.min_id, 50001)
            self.assertEqual(r.volume, 156_000_000)
            self.assertEqual(eng.query_one(D.ADJ_PATH).count, 0)
        finally:
            eng.close()


class TestDispatchSeal(unittest.TestCase):
    def test_gate_precedence_and_trigger_seal(self):
        with tempfile.TemporaryDirectory() as td:
            db = Path(td) / "t.db"
            console = DispatchConsole(db, current_version=7)
            clear = Result(0, -1, -1, 0)
            fence = Result(4, 5, 50001, 156_000_000)
            r_run = console.issue(order_no="O-1", aisle="A02", topo_version=7,
                                  collision=clear)
            self.assertEqual(r_run.decision, RUN)
            r_coll = console.issue(order_no="O-2", aisle="A01", topo_version=7,
                                   collision=fence)
            self.assertEqual(r_coll.decision, COLLISION_ABORT)
            r_estop = console.issue(order_no="O-3", aisle="A01", topo_version=7,
                                    collision=fence, estop=True)
            self.assertEqual(r_estop.decision, ESTOP_LOCKED)
            r_stale = console.issue(order_no="O-4", aisle="A01", topo_version=6,
                                    collision=clear)
            self.assertEqual(r_stale.decision, STALE_TOPOLOGY_REJECT)
            blocked_u, _ = console.attempt_update("O-1", decision=COLLISION_ABORT)
            blocked_d, _ = console.attempt_delete("O-1")
            self.assertTrue(blocked_u and blocked_d)
            ok, problems = console.verify_chain()
            self.assertTrue(ok, problems)
            # Independent connection is also blocked by the trigger.
            raw = sqlite3.connect(str(db))
            with self.assertRaises(sqlite3.Error):
                raw.execute("UPDATE orders SET decision='X' WHERE order_no='O-1'")
            raw.close()
            console.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
