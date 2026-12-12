"""
oracle.py - Native Python reference implementation of the collision semantics.

This is the independent golden oracle: straightforward interpreted nested
loops over every active obstacle with strict closed-interval tests and Python
arbitrary-precision integers (so the 128-bit volume result is exact by
construction). It is deliberately the "old script" brute-force program: the
compiled BVH engine must match it field-for-field on every checked query.

Semantics contract (shared with src/engine.cpp):
  * closed intervals: collision iff max(lo) <= min(hi) on all three axes;
    equality on any axis is a surface contact and IS a collision;
  * per-axis overlap length = min(hi) - max(lo), which is 0 on a pure
    face/plane contact; intersection volume = product of the three lengths
    (exact, never 64-bit truncated);
  * aggregate: collision count includes zero-volume contacts;
    max danger level; smallest obstacle id among hits at that level;
    sum of all intersection volumes.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

from wengine_ffi import Box, Result


@dataclass(frozen=True)
class RefResult:
    count: int
    max_level: int
    min_id: int
    volume: int

    def to_result(self) -> Result:
        return Result(self.count, self.max_level, self.min_id, self.volume)


def axis_overlap_len(q0: int, q1: int, b0: int, b1: int) -> int | None:
    """Closed-interval overlap length; None when disjoint.

    For closed intervals the intersection is [max(q0,b0), min(q1,b1)] and the
    length is hi-lo. Equality -> 0 (contact), never None.
    """
    lo = q0 if q0 > b0 else b0
    hi = q1 if q1 < b1 else b1
    if lo > hi:
        return None
    return hi - lo


def query_reference(boxes: Sequence[Box], q: Sequence[int]) -> RefResult:
    """Brute-force exact reference query over ALL active boxes."""
    qx0, qy0, qz0, qx1, qy1, qz1 = q
    count = 0
    max_level = -1
    min_id = -1
    total_volume = 0

    for b in boxes:
        lx = axis_overlap_len(qx0, qx1, b.x0, b.x1)
        if lx is None:
            continue
        ly = axis_overlap_len(qy0, qy1, b.y0, b.y1)
        if ly is None:
            continue
        lz = axis_overlap_len(qz0, qz1, b.z0, b.z1)
        if lz is None:
            continue

        count += 1
        total_volume += lx * ly * lz

        if b.level > max_level:
            max_level = b.level
            min_id = b.id
        elif b.level == max_level and b.id < min_id:
            min_id = b.id

    return RefResult(count, max_level, min_id, total_volume)


def reference_batch(boxes: Sequence[Box], queries: Sequence[Sequence[int]],
                     progress_every: int = 0) -> list[RefResult]:
    out: list[RefResult] = []
    for i, q in enumerate(queries):
        out.append(query_reference(boxes, q))
        if progress_every and (i + 1) % progress_every == 0:
            print(f"    oracle {i + 1}/{len(queries)} queries "
                  f"({len(boxes)} boxes each)")
    return out


def results_match(engine: Result, ref: RefResult) -> bool:
    return (engine.count == ref.count and
            engine.max_level == ref.max_level and
            engine.min_id == ref.min_id and
            engine.volume == ref.volume)


def explain_mismatch(engine: Result, ref: RefResult) -> str:
    return (f"engine(count={engine.count}, lv={engine.max_level}, "
            f"id={engine.min_id}, vol={engine.volume}) != "
            f"python(count={ref.count}, lv={ref.max_level}, "
            f"id={ref.min_id}, vol={ref.volume})")
