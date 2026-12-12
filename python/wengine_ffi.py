"""
wengine_ffi.py - ctypes binding for the compiled wengine shared library.

The C ABI uses signed ELEMENT strides for every coordinate/id/level array, so
this binding can present:
  * ordinary contiguous SoA arrays            (stride = 1)
  * a column slice of a packed AoS matrix     (stride = row width)
  * a reverse-order matrix slice              (pointer at last row, stride < 0)

Results are returned as plain Python values; the 128-bit volume is rebuilt
from the low/high u64 words into an arbitrary-precision Python int.
"""
from __future__ import annotations

import ctypes as C
import os
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_LIB = ROOT / "build" / "libwengine.so"


class EngineError(RuntimeError):
    pass


# ---- C structure mirrors (sizes are part of the ABI) -----------------------

class WEResult(C.Structure):
    _fields_ = [
        ("collision_count", C.c_int32),
        ("max_level", C.c_int32),
        ("min_id_at_max", C.c_int64),
        ("vol_lo", C.c_uint64),
        ("vol_hi", C.c_uint64),
    ]


class WEOp(C.Structure):
    _fields_ = [
        ("id", C.c_int64),
        ("level", C.c_int32),
        ("op", C.c_int8),
        ("pad", C.c_int8 * 3),
        ("x0", C.c_int64), ("y0", C.c_int64), ("z0", C.c_int64),
        ("x1", C.c_int64), ("y1", C.c_int64), ("z1", C.c_int64),
    ]


class WBox(C.Structure):
    _fields_ = [
        ("id", C.c_int64),
        ("level", C.c_int32),
        ("flags", C.c_int32),
        ("x0", C.c_int64), ("y0", C.c_int64), ("z0", C.c_int64),
        ("x1", C.c_int64), ("y1", C.c_int64), ("z1", C.c_int64),
    ]


assert C.sizeof(WEResult) == 32, C.sizeof(WEResult)
assert C.sizeof(WEOp) == 64, C.sizeof(WEOp)
assert C.sizeof(WBox) == 64, C.sizeof(WBox)

OP_ADD, OP_REMOVE, OP_UPDATE = 1, 2, 3


@dataclass(frozen=True)
class Box:
    id: int
    level: int
    x0: int
    y0: int
    z0: int
    x1: int
    y1: int
    z1: int

    def as_tuple(self) -> tuple:
        return (self.id, self.level, self.x0, self.y0, self.z0,
                self.x1, self.y1, self.z1)


@dataclass(frozen=True)
class Op:
    id: int
    level: int
    op: int
    x0: int = 0
    y0: int = 0
    z0: int = 0
    x1: int = 0
    y1: int = 0
    z1: int = 0


@dataclass(frozen=True)
class Result:
    count: int
    max_level: int
    min_id: int
    volume: int

    def as_dict(self) -> dict:
        return {
            "collision_count": self.count,
            "max_level": self.max_level,
            "min_id_at_max": self.min_id,
            "volume": self.volume,
        }


def _load_library() -> C.CDLL:
    path = Path(os.environ.get("WENGINE_LIB", str(DEFAULT_LIB)))
    if not path.exists():
        # Convenience for direct test invocation: cold-build from source.
        build = ROOT / "build.sh"
        if build.exists():
            print(f"[wengine_ffi] {path} missing; running {build}", file=sys.stderr)
            subprocess.run(["bash", str(build)], check=True, cwd=str(ROOT))
        else:
            raise EngineError(
                f"engine library not found: {path}; run ./build.sh first")
    lib = C.CDLL(str(path))
    lib.we_create.restype = C.c_void_p
    lib.we_create.argtypes = [
        C.c_int64,
        C.c_void_p, C.c_int64,          # ids, id stride
        C.c_void_p, C.c_int64,          # levels, level stride
        C.c_void_p, C.c_void_p, C.c_void_p,
        C.c_void_p, C.c_void_p, C.c_void_p,
        C.c_int64,
    ]
    lib.we_destroy.argtypes = [C.c_void_p]
    lib.we_apply_changes.restype = C.c_int64
    lib.we_apply_changes.argtypes = [C.c_void_p, C.c_int64, C.POINTER(WEOp)]
    lib.we_version.restype = C.c_int64
    lib.we_version.argtypes = [C.c_void_p]
    lib.we_active_count.restype = C.c_int64
    lib.we_active_count.argtypes = [C.c_void_p]
    lib.we_dump.restype = C.c_int64
    lib.we_dump.argtypes = [C.c_void_p, C.POINTER(WBox), C.c_int64]
    lib.we_query.restype = C.c_int
    lib.we_query.argtypes = [
        C.c_void_p, C.c_int64,
        C.c_void_p, C.c_void_p, C.c_void_p,
        C.c_void_p, C.c_void_p, C.c_void_p,
        C.c_int64, C.POINTER(WEResult), C.POINTER(C.c_int64),
    ]
    lib.we_selftest.restype = C.c_int
    lib.we_selftest.argtypes = []
    lib.we_version_string.restype = C.c_char_p
    lib.we_version_string.argtypes = []
    return lib


LIB = _load_library()


def _ptr(arr) -> C.c_void_p:
    return C.cast(arr, C.c_void_p)


def _i64_array(values: Sequence[int]) -> C.Array:
    return (C.c_int64 * len(values))(*(int(v) for v in values))


def _i32_array(values: Sequence[int]) -> C.Array:
    return (C.c_int32 * len(values))(*(int(v) for v in values))


def _to_result(r: WEResult) -> Result:
    vol = int(r.vol_lo) | (int(r.vol_hi) << 64)
    return Result(int(r.collision_count), int(r.max_level),
                  int(r.min_id_at_max), vol)


class Engine:
    """Handle to a compiled engine instance."""

    def __init__(self, boxes: Sequence[Box] | None = None):
        self.h: int | None = None
        if boxes is not None:
            self.load_soa(boxes)

    # ---- construction -----------------------------------------------------

    def load_soa(self, boxes: Sequence[Box]) -> "Engine":
        """Load boxes through six contiguous SoA arrays (stride 1)."""
        n = len(boxes)
        if n == 0:
            # we_create rejects null pointers; build a tiny dummy then the
            # engine is legitimately empty only via a real handle path.
            ids = _i64_array([0])
            lvs = _i32_array([0])
            xs = [_i64_array([0]) for _ in range(6)]
            h = LIB.we_create(0, _ptr(ids), 1, _ptr(lvs), 1,
                              _ptr(xs[0]), _ptr(xs[1]), _ptr(xs[2]),
                              _ptr(xs[3]), _ptr(xs[4]), _ptr(xs[5]), 1)
        else:
            ids = _i64_array([b.id for b in boxes])
            lvs = _i32_array([b.level for b in boxes])
            x0 = _i64_array([b.x0 for b in boxes])
            y0 = _i64_array([b.y0 for b in boxes])
            z0 = _i64_array([b.z0 for b in boxes])
            x1 = _i64_array([b.x1 for b in boxes])
            y1 = _i64_array([b.y1 for b in boxes])
            z1 = _i64_array([b.z1 for b in boxes])
            self._keep = (ids, lvs, x0, y0, z0, x1, y1, z1)
            h = LIB.we_create(n, _ptr(ids), 1, _ptr(lvs), 1,
                              _ptr(x0), _ptr(y0), _ptr(z0),
                              _ptr(x1), _ptr(y1), _ptr(z1), 1)
        if not h:
            raise EngineError("we_create failed (bad bounds or duplicate id)")
        self.close()
        self.h = int(h)
        return self

    def load_reverse_strided(self, boxes: Sequence[Box]) -> "Engine":
        """Load the same logical boxes via a reverse negative-stride slice:
        every array pointer addresses the last element and stride is -1."""
        n = len(boxes)
        ids = _i64_array([b.id for b in boxes])
        lvs = _i32_array([b.level for b in boxes])
        coords = [_i64_array([getattr(b, ax) for b in boxes])
                  for ax in ("x0", "y0", "z0", "x1", "y1", "z1")]
        self._keep = (ids, lvs, *coords)
        id_p = C.c_void_p(C.addressof(ids) + (n - 1) * C.sizeof(C.c_int64))
        lv_p = C.c_void_p(C.addressof(lvs) + (n - 1) * C.sizeof(C.c_int32))
        cptrs = [C.c_void_p(C.addressof(a) + (n - 1) * C.sizeof(C.c_int64))
                 for a in coords]
        h = LIB.we_create(n, id_p, -1, lv_p, -1,
                          cptrs[0], cptrs[1], cptrs[2],
                          cptrs[3], cptrs[4], cptrs[5], -1)
        if not h:
            raise EngineError("reverse-stride we_create failed")
        self.close()
        self.h = int(h)
        return self

    def load_aos_matrix(self, boxes: Sequence[Box], reverse: bool = False) -> "Engine":
        """Load from a packed row-major 6-column coordinate matrix (the six
        bounds live in one int64 matrix; each column is a strided slice with
        element stride 6). `reverse=True` presents the matrix backwards with
        stride -6 (the 'reverse matrix slice' view)."""
        n = len(boxes)
        m = (C.c_int64 * (6 * n))()
        for i, b in enumerate(boxes):
            row = (b.x0, b.y0, b.z0, b.x1, b.y1, b.z1)
            for j, v in enumerate(row):
                m[i * 6 + j] = int(v)
        ids = _i64_array([b.id for b in boxes])
        lvs = _i32_array([b.level for b in boxes])
        self._keep = (m, ids, lvs)
        if not reverse:
            base = C.addressof(m)
            coord_stride = 6
            cptrs = [C.c_void_p(base + j * 8) for j in range(6)]
            id_stride, lv_stride = 1, 1
            id_p, lv_p = _ptr(ids), _ptr(lvs)
        else:
            base_last_row = C.addressof(m) + (n - 1) * 6 * 8
            coord_stride = -6
            cptrs = [C.c_void_p(base_last_row + j * 8) for j in range(6)]
            id_p = C.c_void_p(C.addressof(ids) + (n - 1) * 8)
            lv_p = C.c_void_p(C.addressof(lvs) + (n - 1) * 4)
            id_stride, lv_stride = -1, -1
        h = LIB.we_create(n, id_p, id_stride, lv_p, lv_stride,
                          cptrs[0], cptrs[1], cptrs[2],
                          cptrs[3], cptrs[4], cptrs[5], coord_stride)
        if not h:
            raise EngineError("AoS-matrix we_create failed")
        self.close()
        self.h = int(h)
        return self

    # ---- mutations / inspection -------------------------------------------

    def apply(self, ops: Sequence[Op]) -> int:
        if self.h is None:
            raise EngineError("engine not loaded")
        n = len(ops)
        arr = (WEOp * n)()
        for i, o in enumerate(ops):
            arr[i].id = int(o.id)
            arr[i].level = int(o.level)
            arr[i].op = C.c_int8(int(o.op)).value
            for k in range(3):
                arr[i].pad[k] = 0
            arr[i].x0, arr[i].y0, arr[i].z0 = int(o.x0), int(o.y0), int(o.z0)
            arr[i].x1, arr[i].y1, arr[i].z1 = int(o.x1), int(o.y1), int(o.z1)
        rc = LIB.we_apply_changes(self.h, n, arr) if n else LIB.we_apply_changes(self.h, 0, None)
        if rc < 0:
            raise EngineError(f"we_apply_changes failed with code {rc}")
        return int(rc)

    @property
    def version(self) -> int:
        return int(LIB.we_version(self.h))

    @property
    def count(self) -> int:
        return int(LIB.we_active_count(self.h))

    def dump(self) -> list[Box]:
        n = int(LIB.we_dump(self.h, None, 0))
        if n < 0:
            raise EngineError("we_dump sizing failed")
        arr = (WBox * max(n, 1))()
        written = int(LIB.we_dump(self.h, arr, n))
        out: list[Box] = []
        for i in range(written):
            r = arr[i]
            out.append(Box(int(r.id), int(r.level), int(r.x0), int(r.y0),
                           int(r.z0), int(r.x1), int(r.y1), int(r.z1)))
        return out

    # ---- queries ----------------------------------------------------------

    def query_batch(self, queries: Sequence[Sequence[int]],
                    view: str = "forward",
                    timing: bool = False) -> tuple[list[Result], list[int] | None]:
        """Run n queries. `view` is 'forward' (logical order) or 'reverse'
        (negative-stride reversed slice; results are mapped back to logical
        order so index i always corresponds to queries[i]).
        With timing=True also returns per-query engine nanoseconds aligned to
        logical order."""
        if self.h is None:
            raise EngineError("engine not loaded")
        n = len(queries)
        if n == 0:
            return [], [] if timing else None
        x0 = _i64_array([q[0] for q in queries])
        y0 = _i64_array([q[1] for q in queries])
        z0 = _i64_array([q[2] for q in queries])
        x1 = _i64_array([q[3] for q in queries])
        y1 = _i64_array([q[4] for q in queries])
        z1 = _i64_array([q[5] for q in queries])
        coords = (x0, y0, z0, x1, y1, z1)
        out = (WEResult * n)()
        lat = (C.c_int64 * n)() if timing else None

        if view == "forward":
            ptrs = [_ptr(a) for a in coords]
            stride = 1
            rev = False
        elif view == "reverse":
            ptrs = [C.c_void_p(C.addressof(a) + (n - 1) * 8) for a in coords]
            stride = -1
            rev = True
        else:
            raise ValueError(f"unknown view {view!r}")

        rc = LIB.we_query(self.h, n,
                          ptrs[0], ptrs[1], ptrs[2],
                          ptrs[3], ptrs[4], ptrs[5],
                          stride, out, lat)
        if rc != 0:
            raise EngineError(f"we_query failed with code {rc}")
        results = [_to_result(out[i]) for i in range(n)]
        lats = [int(lat[i]) for i in range(n)] if timing else None
        if rev:
            results.reverse()
            if lats is not None:
                lats.reverse()
        return results, lats

    def query(self, queries: Sequence[Sequence[int]], view: str = "forward") -> list[Result]:
        results, _ = self.query_batch(queries, view=view, timing=False)
        return results

    def query_one(self, q: Sequence[int]) -> Result:
        return self.query_batch([q])[0][0]

    def close(self) -> None:
        if self.h is not None:
            LIB.we_destroy(self.h)
            self.h = None

    def __enter__(self) -> "Engine":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


def native_selftest() -> int:
    """Run the C++ built-in self test (prints its report)."""
    return int(LIB.we_selftest())


def library_version() -> str:
    return LIB.we_version_string().decode()
