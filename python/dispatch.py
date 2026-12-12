"""
dispatch.py - Roadway stacker-crane dispatch console backed by a single-file
SQLite relational database.

Linkage contract
----------------
The console consumes the compiled kernel's collision aggregate
(count / max danger level / smallest id at that level / exact 128-bit volume)
together with the warehouse topology version and three interlock signals:
  * aisle emergency-stop loop      (estop)
  * load compliance signal         (load_ok)
  * safety-officer review permit  (safety_approved)

Gate precedence (fail-closed):
  1. topology version must equal the current registered version
     (a stale snapshot that "misses" a newly deployed fence is refused);
  2. emergency stop -> ESTOP_LOCKED (latched lockout);
  3. load over-limit -> OVERLOAD_REJECT;
  4. missing safety approval -> NO_SAFETY_APPROVAL;
  5. any collision (surface contacts included) -> COLLISION_ABORT;
  6. otherwise -> DISPATCH_RUN.

Sealing
-------
Every dispatch decision is persisted as one `orders` row keyed by the
instruction number. Two SQLite triggers raise ABORT on any UPDATE/DELETE of
the table, so orders are read-only sealed at the relational layer (not merely
by application convention). A SHA-256 hash chain over the rows additionally
detects any off-path tampering; `verify_chain()` recomputes it.
"""
from __future__ import annotations

import hashlib
import json
import sqlite3
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence

from wengine_ffi import Result

# Decision / status vocabulary (stable strings used by the verification track).
RUN = "DISPATCH_RUN"
COLLISION_ABORT = "COLLISION_ABORT"
ESTOP_LOCKED = "ESTOP_LOCKED"
OVERLOAD_REJECT = "OVERLOAD_REJECT"
NO_SAFETY_APPROVAL = "NO_SAFETY_APPROVAL"
STALE_TOPOLOGY_REJECT = "STALE_TOPOLOGY_REJECT"

ALLOWED_DECISIONS = {RUN, COLLISION_ABORT, ESTOP_LOCKED, OVERLOAD_REJECT,
                     NO_SAFETY_APPROVAL, STALE_TOPOLOGY_REJECT}


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%fZ")


def decide(*, current_version: int, topo_version: int,
           collision: Result, estop: bool, load_ok: bool,
           safety_approved: bool) -> tuple[str, bool, str]:
    """Pure gate evaluation. Returns (decision, allowed_to_dispatch, reason)."""
    if topo_version != current_version:
        return (STALE_TOPOLOGY_REJECT, False,
                f"topology version {topo_version} is stale; current is "
                f"{current_version} (collision snapshot must be recomputed "
                f"against the active topology)")
    if estop:
        return ESTOP_LOCKED, False, "aisle emergency-stop interlock is active; crane locked"
    if not load_ok:
        return OVERLOAD_REJECT, False, "load compliance signal failed (overweight/out-of-envelope)"
    if not safety_approved:
        return NO_SAFETY_APPROVAL, False, "safety officer review permission not recorded"
    if collision.count > 0:
        return (COLLISION_ABORT, False,
                f"kernel reported {collision.count} colliding envelope(s); "
                f"max_level={collision.max_level}; min_id_at_max="
                f"{collision.min_id}; volume={collision.volume}")
    return RUN, True, "collision kernel clear and all interlocks satisfied"


@dataclass
class OrderRow:
    order_no: str
    aisle: str
    topo_version: int
    collision_count: int
    max_level: int
    min_collision_id: int
    volume: int
    estop: int
    load_ok: int
    safety_approved: int
    decision: str
    allowed: int
    reason: str
    created_at: str
    payload_json: str
    prev_hash: str
    row_hash: str

    def as_dict(self) -> dict[str, Any]:
        return {k: getattr(self, k) for k in self.__dataclass_fields__}


SCHEMA = """
PRAGMA journal_mode=DELETE;
CREATE TABLE IF NOT EXISTS topology_versions (
    version      INTEGER PRIMARY KEY,
    applied_at   TEXT NOT NULL,
    note         TEXT NOT NULL,
    active_count INTEGER NOT NULL DEFAULT 0
);
CREATE TABLE IF NOT EXISTS orders (
    order_no           TEXT PRIMARY KEY,
    aisle              TEXT NOT NULL,
    topo_version       INTEGER NOT NULL,
    collision_count    INTEGER NOT NULL,
    max_level          INTEGER NOT NULL,
    min_collision_id   INTEGER NOT NULL,
    volume             INTEGER NOT NULL,
    estop              INTEGER NOT NULL,
    load_ok            INTEGER NOT NULL,
    safety_approved    INTEGER NOT NULL,
    decision           TEXT NOT NULL CHECK (decision IN
        ('DISPATCH_RUN','COLLISION_ABORT','ESTOP_LOCKED','OVERLOAD_REJECT',
         'NO_SAFETY_APPROVAL','STALE_TOPOLOGY_REJECT')),
    allowed            INTEGER NOT NULL CHECK (allowed IN (0,1)),
    reason             TEXT NOT NULL,
    created_at        TEXT NOT NULL,
    payload_json      TEXT NOT NULL,
    prev_hash          TEXT NOT NULL,
    row_hash           TEXT NOT NULL
);
CREATE TRIGGER IF NOT EXISTS orders_no_update
BEFORE UPDATE ON orders
BEGIN
    SELECT RAISE(ABORT, 'orders are sealed by instruction number: UPDATE forbidden');
END;
CREATE TRIGGER IF NOT EXISTS orders_no_delete
BEFORE DELETE ON orders
BEGIN
    SELECT RAISE(ABORT, 'orders are sealed by instruction number: DELETE forbidden');
END;
"""


class DispatchConsole:
    def __init__(self, db_path: str | Path, current_version: int = 1):
        self.db_path = Path(db_path)
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self.conn = sqlite3.connect(str(self.db_path))
        self.conn.row_factory = sqlite3.Row
        self.conn.executescript(SCHEMA)
        self.conn.commit()
        self.current_version = int(current_version)

    def close(self) -> None:
        self.conn.close()

    def __enter__(self) -> "DispatchConsole":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # ---- topology ---------------------------------------------------------

    def register_topology(self, version: int, note: str,
                          active_count: int = 0, *, set_current: bool = True) -> None:
        self.conn.execute(
            "INSERT OR IGNORE INTO topology_versions(version, applied_at, note, active_count)"
            " VALUES (?,?,?,?)",
            (int(version), utc_now_iso(), note, int(active_count)))
        self.conn.commit()
        if set_current:
            self.current_version = int(version)

    def topology_versions(self) -> list[dict]:
        rows = self.conn.execute(
            "SELECT version, applied_at, note, active_count "
            "FROM topology_versions ORDER BY version").fetchall()
        return [dict(r) for r in rows]

    # ---- orders ------------------------------------------------------------

    @staticmethod
    def _hash_payload(*, order_no: str, aisle: str, topo_version: int,
                      collision: Result, estop: bool, load_ok: bool,
                      safety_approved: bool, decision: str, reason: str,
                      created_at: str, prev_hash: str) -> str:
        canonical = json.dumps({
            "order_no": order_no,
            "aisle": aisle,
            "topo_version": topo_version,
            "collision_count": collision.count,
            "max_level": collision.max_level,
            "min_collision_id": collision.min_id,
            "volume": collision.volume,
            "estop": int(estop),
            "load_ok": int(load_ok),
            "safety_approved": int(safety_approved),
            "decision": decision,
            "reason": reason,
            "created_at": created_at,
            "prev_hash": prev_hash,
        }, sort_keys=True, separators=(",", ":"))
        return hashlib.sha256(canonical.encode("utf-8")).hexdigest()

    def _last_hash(self) -> str:
        row = self.conn.execute(
            "SELECT row_hash FROM orders ORDER BY rowid DESC LIMIT 1").fetchone()
        return row["row_hash"] if row else "GENESIS"

    def issue(self, *, order_no: str, aisle: str, topo_version: int,
              collision: Result, estop: bool = False, load_ok: bool = True,
              safety_approved: bool = True, note: str = "") -> OrderRow:
        decision, allowed, reason = decide(
            current_version=self.current_version,
            topo_version=int(topo_version),
            collision=collision,
            estop=bool(estop),
            load_ok=bool(load_ok),
            safety_approved=bool(safety_approved))
        created_at = utc_now_iso()
        prev_hash = self._last_hash()
        payload = {
            "order_no": order_no, "aisle": aisle,
            "topo_version": int(topo_version),
            "collision": collision.as_dict(),
            "signals": {"estop": bool(estop), "load_ok": bool(load_ok),
                        "safety_approved": bool(safety_approved)},
            "note": note,
        }
        row_hash = self._hash_payload(
            order_no=order_no, aisle=aisle, topo_version=int(topo_version),
            collision=collision, estop=estop, load_ok=load_ok,
            safety_approved=safety_approved, decision=decision, reason=reason,
            created_at=created_at, prev_hash=prev_hash)
        try:
            self.conn.execute(
                """INSERT INTO orders(order_no, aisle, topo_version,
                   collision_count, max_level, min_collision_id, volume,
                   estop, load_ok, safety_approved, decision, allowed, reason,
                   created_at, payload_json, prev_hash, row_hash)
                   VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)""",
                (order_no, aisle, int(topo_version),
                 collision.count, collision.max_level, collision.min_id,
                 collision.volume,
                 int(estop), int(load_ok), int(safety_approved),
                 decision, int(allowed), reason, created_at,
                 json.dumps(payload, ensure_ascii=False),
                 prev_hash, row_hash))
            self.conn.commit()
        except sqlite3.IntegrityError as exc:
            self.conn.rollback()
            raise ValueError(f"instruction number {order_no!r} already sealed: {exc}") from exc
        return self.get(order_no)  # type: ignore[return-value]

    def get(self, order_no: str) -> OrderRow | None:
        row = self.conn.execute(
            "SELECT * FROM orders WHERE order_no=?", (order_no,)).fetchone()
        return OrderRow(**dict(row)) if row else None

    def all_orders(self) -> list[OrderRow]:
        rows = self.conn.execute(
            "SELECT * FROM orders ORDER BY rowid").fetchall()
        return [OrderRow(**dict(r)) for r in rows]

    def count(self) -> int:
        return int(self.conn.execute("SELECT COUNT(*) FROM orders").fetchone()[0])

    # ---- tamper evidence ---------------------------------------------------

    def attempt_update(self, order_no: str, **changes: Any) -> tuple[bool, str]:
        """Attempt a forbidden UPDATE through the relational layer.
        Returns (blocked, error_message)."""
        if not changes:
            changes = {"decision": RUN, "allowed": 1}
        cols = ", ".join(f"{k}=?" for k in changes)
        vals = list(changes.values()) + [order_no]
        try:
            self.conn.execute(
                f"UPDATE orders SET {cols} WHERE order_no=?", vals)
            self.conn.commit()
            return False, "UPDATE succeeded (seal missing!)"
        except sqlite3.Error as exc:
            self.conn.rollback()
            return True, f"{type(exc).__name__}: {exc}"

    def attempt_delete(self, order_no: str) -> tuple[bool, str]:
        try:
            self.conn.execute("DELETE FROM orders WHERE order_no=?", (order_no,))
            self.conn.commit()
            return False, "DELETE succeeded (seal missing!)"
        except sqlite3.Error as exc:
            self.conn.rollback()
            return True, f"{type(exc).__name__}: {exc}"

    def verify_chain(self) -> tuple[bool, list[str]]:
        """Recompute the SHA-256 chain over all rows in insertion order."""
        problems: list[str] = []
        prev = "GENESIS"
        for row in self.all_orders():
            if row.prev_hash != prev:
                problems.append(
                    f"{row.order_no}: prev_hash linkage broken "
                    f"(stored={row.prev_hash[:12]} expected={prev[:12]})")
            recomputed = self._hash_payload(
                order_no=row.order_no, aisle=row.aisle,
                topo_version=row.topo_version,
                collision=Result(row.collision_count, row.max_level,
                                row.min_collision_id, row.volume),
                estop=bool(row.estop), load_ok=bool(row.load_ok),
                safety_approved=bool(row.safety_approved),
                decision=row.decision, reason=row.reason,
                created_at=row.created_at, prev_hash=row.prev_hash)
            if recomputed != row.row_hash:
                problems.append(f"{row.order_no}: row_hash mismatch (row altered)")
            prev = row.row_hash
        return (not problems), problems
