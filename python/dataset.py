"""
dataset.py - Deterministic digital-twin workload for the AS/RS safety engine.

Contents
--------
* build_initial_boxes() -> exactly 36,000 active safety envelopes:
    33,000 货位 (rack slot cells on a regular 12-aisle x 2-face grid)
      240  钢结构立柱 (tall 400x400x24000 columns, the voxel-inflation case)
      480  输送线段 (south/north cross conveyors + east longitudinal lines)
    2,280  在途托盘 (transit pallets in aisles A03..A12 + staging grids)
  IDs are stable and unique; the reserved main aisle A01 and adjacent aisle
  A02 corridors stay clear of every initial box (strict positive clearance
  from the pinned crane path envelopes).
* build_rounds() -> 8 coalesced change rounds (370 adds / 370 removes /
  15 updates) covering inbound occupancy, outbound removal, over-width frame
  expansion and the high-risk maintenance-fence deployment in A01 (round 6,
  topology version 7).
* build_queries() -> exactly 14,000 path envelopes in fixed logical order:
  pinned business queries, exact surface-contact queries, guaranteed-empty
  queries and a seeded mix of travel / fork-reach / wide envelopes.
* edge_worlds() -> small worlds for zero-thickness planes, nested envelopes,
  empty voids and the int64 overflow traps (P^3 with P=3e9).

Everything is seeded and reproducible; no network or external data.
"""
from __future__ import annotations

import random
from dataclasses import dataclass, field

from wengine_ffi import Box, Op, OP_ADD, OP_REMOVE, OP_UPDATE

SEED = 20261212

# ---- global layout (millimetres) ------------------------------------------
N_INITIAL = 36_000
N_SLOT = 33_000
N_COLUMN = 240
N_CONVEYOR = 480
N_PALLET = 2_280

NAISLE = 12
CX0 = 8_000          # centre x of aisle A01
PITCH_X = 8_000      # centre-to-centre aisle pitch
AISLE_HALF = 900     # clear corridor half-width
FACE_SETBACK = 950   # slot inner face is 50 mm outside the corridor edge
SLOT_DX = 1_150      # slot envelope depth along x

Y0 = 2_500           # first bay start
BAY_PITCH = 1_500
SLOT_DY = 1_200
NBAY = 64

Z0 = 100
LEVEL_PITCH = 950
SLOT_DZ = 800
NLEVEL = 22

# Pinned business path envelopes (also qid 0 / qid 1 of the 14k batch).
MAIN_AISLE_INDEX = 0
ADJ_AISLE_INDEX = 1
MAIN_CX = CX0 + MAIN_AISLE_INDEX * PITCH_X          # 8000
ADJ_CX = CX0 + ADJ_AISLE_INDEX * PITCH_X            # 16000
PATH_HALF_X = 650
MAIN_PATH = (MAIN_CX - PATH_HALF_X, 40_000, 200,
             MAIN_CX + PATH_HALF_X, 50_000, 2_400)  # [7350..8650]
ADJ_PATH = (ADJ_CX - PATH_HALF_X, 40_000, 200,
            ADJ_CX + PATH_HALF_X, 50_000, 2_400)  # [15350..16650]

FENCE_ROUND_INDEX = 5   # zero-based -> 6th round -> engine version 7
FENCE_LEVEL = 5
FENCE_ID_FIRST = 50_001
FENCE_ID_LAST = 50_008
FENCE_Y0, FENCE_Y1 = 44_970, 45_030
FENCE_Z1 = 2_200

# Exact expected aggregate for MAIN_PATH immediately after the fence round.
MAIN_FENCE_EXPECT = {
    "count": 4,
    "max_level": FENCE_LEVEL,
    "min_id": FENCE_ID_FIRST,
    "volume": 156_000_000,
}

P_BIG = 3_000_000_000
VOL_P3 = P_BIG ** 3                       # 27,000,000,000,000,000,000,000,000,000
VOL_2P_CUBED = (2 * P_BIG) ** 3          # 216,000,000,000,000,000,000,000,000,000


@dataclass(frozen=True)
class Round:
    index: int          # 1-based round number
    version: int        # topology version after applying this round (1 + index)
    name: str
    ops: tuple[Op, ...] = field(default_factory=tuple)


@dataclass(frozen=True)
class Query:
    qid: int
    kind: str
    q: tuple[int, int, int, int, int, int]
    note: str = ""


# ---- geometry helpers ------------------------------------------------------

def aisle_cx(i: int) -> int:
    return CX0 + i * PITCH_X


def slot_bounds(i: int, side: int, b: int, k: int) -> tuple[int, int, int, int, int, int]:
    """Bounds of the grid cell for aisle i, side -1 (left) / +1 (right),
    bay b and level k. Mirrors the generation order used by build_initial."""
    cx = aisle_cx(i)
    if side < 0:
        x1 = cx - FACE_SETBACK
        x0 = x1 - SLOT_DX
    else:
        x0 = cx + FACE_SETBACK
        x1 = x0 + SLOT_DX
    y0 = Y0 + b * BAY_PITCH
    y1 = y0 + SLOT_DY
    z0 = Z0 + k * LEVEL_PITCH
    z1 = z0 + SLOT_DZ
    return (x0, y0, z0, x1, y1, z1)


def slot_id(i: int, side: int, b: int, k: int) -> int:
    side_index = 0 if side < 0 else 1
    return (((i * 2 + side_index) * NBAY + b) * NLEVEL + k) + 1


# ---- initial 36,000 boxes --------------------------------------------------

def _build_slots() -> list[Box]:
    boxes: list[Box] = []
    for i in range(NAISLE):
        for side in (-1, +1):
            for b in range(NBAY):
                for k in range(NLEVEL):
                    if len(boxes) >= N_SLOT:
                        return boxes
                    x0, y0, z0, x1, y1, z1 = slot_bounds(i, side, b, k)
                    boxes.append(Box(slot_id(i, side, b, k), 1,
                                     x0, y0, z0, x1, y1, z1))
    return boxes


def _build_columns() -> list[Box]:
    boxes: list[Box] = []
    cid = N_SLOT + 1  # 33001
    for i in range(NAISLE):
        cx = aisle_cx(i)
        for side in (-1, +1):
            xc = cx + side * 2_300
            for t in range(10):
                yc = 3_000 + t * 9_800
                boxes.append(Box(cid, 4,
                                 xc - 200, yc - 200, 0,
                                 xc + 200, yc + 200, 24_000))
                cid += 1
    assert len(boxes) == N_COLUMN
    return boxes


def _build_conveyors() -> list[Box]:
    boxes: list[Box] = []
    cid = N_SLOT + N_COLUMN + 1  # 33241

    def add(x0, y0, z0, x1, y1, z1, level=2):
        nonlocal cid
        boxes.append(Box(cid, level, x0, y0, z0, x1, y1, z1))
        cid += 1

    # South cross lines along X: 3 lines x 60 segments = 180.
    for yc in (500, 1_100, 1_700):
        for j in range(60):
            x0 = 400 + j * 1_500
            add(x0, yc - 300, 200, x0 + 1_400, yc + 300, 800)
    # North cross lines along X: 3 x 60 = 180 (Y warehouse spans 120 m).
    for yc in (100_500, 101_100, 101_700):
        for j in range(60):
            x0 = 400 + j * 1_500
            add(x0, yc - 300, 200, x0 + 1_400, yc + 300, 800)
    # East longitudinal lines along Y: 2 lines x 60 = 120.
    for xc in (93_800, 97_200):
        for j in range(60):
            y0 = 3_000 + j * 1_500
            add(xc - 300, y0, 200, xc + 300, y0 + 1_400, 800)
    assert len(boxes) == N_CONVEYOR
    assert cid == N_SLOT + N_COLUMN + N_CONVEYOR + 1  # 33721
    return boxes


def _build_pallets() -> list[Box]:
    """2280 in-transit / staging pallets with deterministic placement.

    A01 (i=0) and A02 (i=1) corridors are never used by the transit pool and
    the staging grids live in the south/north/east auxiliary zones, so the
    two pinned business paths stay clear initially.
    """
    boxes: list[Box] = []
    pid = N_SLOT + N_COLUMN + N_CONVEYOR + 1  # 33721
    rng = random.Random(SEED ^ 0x5041_4C54)

    def add(x0, y0, z0, x1, y1, z1, level=3):
        nonlocal pid
        boxes.append(Box(pid, level, x0, y0, z0, x1, y1, z1))
        pid += 1

    # Pool P1: 1598 transit pallets round-robined over aisles A03..A12 (i=2..11).
    n_p1 = 1_598
    for k in range(n_p1):
        i = 2 + (k % 10)
        cx = aisle_cx(i)
        yc = 4_000 + ((k * 7_919) % 86_000) + rng.randint(-250, 250)
        y0 = yc - 550
        off = rng.randint(-450, 450)
        xc = cx + off
        z0 = rng.randint(100, 21_000)
        add(xc - 600, y0, z0, xc + 600, y0 + 1_100, min(z0 + 1_500, 24_000))

    # Pool P2: 152 elevated staging pallets above the south conveyors
    # (z starts at 900, conveyor tops at 800 -> no z overlap).
    for row_y in (300, 1_500):
        for j in range(76):
            x0 = 300 + j * 1_300
            add(x0, row_y, 900, x0 + 1_100, row_y + 1_000, 2_100)

    # Pool P3: 152 elevated staging pallets above the north conveyors.
    for row_y in (102_600, 104_000):
        for j in range(76):
            x0 = 300 + j * 1_300
            add(x0, row_y, 900, x0 + 1_100, row_y + 1_000, 2_100)

    # Pool P4: 378 east staging grid = 6 columns x 63 rows, elevated.
    for r in range(63):
        y0 = 2_600 + r * 1_400
        for c in range(6):
            x0 = 92_300 + c * 1_300
            add(x0, y0, 900, x0 + 1_100, y0 + 1_100, 2_100)

    assert len(boxes) == N_PALLET, len(boxes)
    assert pid == N_INITIAL + 1  # next id would be 36001
    return boxes


def build_initial_boxes() -> list[Box]:
    boxes = _build_slots() + _build_columns() + _build_conveyors() + _build_pallets()
    assert len(boxes) == N_INITIAL, len(boxes)
    ids = [b.id for b in boxes]
    assert len(set(ids)) == N_INITIAL
    assert ids == list(range(1, N_INITIAL + 1)), "initial ids must be 1..36000"
    for b in boxes:
        assert b.x0 <= b.x1 and b.y0 <= b.y1 and b.z0 <= b.z1
    return boxes


# ---- eight change rounds ---------------------------------------------------

def _inbound_coord(j: int) -> tuple[int, int, int, int, int, int]:
    """Deterministic coordinate for the j-th inbound pallet (id 40001+),
    placed in the east inbound staging grid (x >= 92300, clear of A01/A02)."""
    col = j % 6
    row = j // 6
    x0 = 92_300 + col * 1_300
    y0 = 3_000 + row * 1_500
    return (x0, y0, 200, x0 + 1_100, y0 + 1_100, 1_400)


def _fence_ops() -> tuple[Op, ...]:
    ops: list[Op] = []
    # Four cross-aisle panels forming the barrier at y ~ 45000 across A01.
    for k in range(4):
        fid = FENCE_ID_FIRST + k
        x0 = 7_100 + k * 450
        ops.append(Op(fid, FENCE_LEVEL, OP_ADD,
                      x0, FENCE_Y0, 0, x0 + 450, FENCE_Y1, FENCE_Z1))
    # Four return panels along the aisle edges (do NOT intersect MAIN_PATH x).
    ops.append(Op(FENCE_ID_FIRST + 4, FENCE_LEVEL, OP_ADD,
                  7_070, 44_000, 0, 7_130, 45_000, FENCE_Z1))
    ops.append(Op(FENCE_ID_FIRST + 5, FENCE_LEVEL, OP_ADD,
                  7_070, 45_000, 0, 7_130, 46_000, FENCE_Z1))
    ops.append(Op(FENCE_ID_FIRST + 6, FENCE_LEVEL, OP_ADD,
                  8_870, 44_000, 0, 8_930, 45_000, FENCE_Z1))
    ops.append(Op(FENCE_ID_FIRST + 7, FENCE_LEVEL, OP_ADD,
                  8_870, 45_000, 0, 8_930, 46_000, FENCE_Z1))
    return tuple(ops)


def build_rounds() -> list[Round]:
    rounds: list[Round] = []

    # Round 1: inbound occupancy, +120 pallets (ids 40001..40120).
    ops1 = tuple(
        Op(40_001 + j, 3, OP_ADD, *_inbound_coord(j)) for j in range(120)
    )
    rounds.append(Round(1, 2, "inbound_wave_1_add_120", ops1))

    # Round 2: outbound removal, -120 initial transit pallets (33721..33840).
    ops2 = tuple(Op(33_721 + j, 3, OP_REMOVE) for j in range(120))
    rounds.append(Round(2, 3, "outbound_wave_1_remove_120", ops2))

    # Round 3: over-width frame expansion on the first ten inbound pallets.
    ops3: list[Op] = []
    for j in range(10):
        fid = 40_001 + j
        x0, y0, z0, _x1, y1, z1 = _inbound_coord(j)
        ops3.append(Op(fid, 4, OP_UPDATE, x0, y0, z0,
                       x0 + 2_400, y1, z1))  # width 1100 -> 2400
    rounds.append(Round(3, 4, "overwidth_expand_update_10", tuple(ops3)))

    # Round 4: inbound wave 2, +160 (40121..40280), global inbound index 120..279.
    ops4 = tuple(
        Op(40_121 + j, 3, OP_ADD, *_inbound_coord(120 + j)) for j in range(160)
    )
    rounds.append(Round(4, 5, "inbound_wave_2_add_160", ops4))

    # Round 5: outbound wave 2, -160 (33841..34000).
    ops5 = tuple(Op(33_841 + j, 3, OP_REMOVE) for j in range(160))
    rounds.append(Round(5, 6, "outbound_wave_2_remove_160", ops5))

    # Round 6: maintenance fence deployment in A01 -> topology version 7.
    rounds.append(Round(6, 7, "maintenance_fence_a01_add_8_level5", _fence_ops()))

    # Round 7: inbound wave 3, +90 (40281..40370), inbound index 280..369.
    ops7 = tuple(
        Op(40_281 + j, 3, OP_ADD, *_inbound_coord(280 + j)) for j in range(90)
    )
    rounds.append(Round(7, 8, "inbound_wave_3_add_90", ops7))

    # Round 8: outbound wave 3 (-90, 34001..34090) + five more overwidth updates.
    ops8: list[Op] = [Op(34_001 + j, 3, OP_REMOVE) for j in range(90)]
    for j in range(5):
        fid = 40_121 + j
        idx = 120 + j
        x0, y0, z0, _x1, y1, z1 = _inbound_coord(idx)
        ops8.append(Op(fid, 4, OP_UPDATE, x0, y0, z0,
                       x0 + 2_400, y1, z1))
    rounds.append(Round(8, 9, "outbound_wave_3_remove_90_plus_overwidth_5",
                        tuple(ops8)))

    # Sanity: operation totals.
    adds = sum(1 for r in rounds for o in r.ops if o.op == OP_ADD)
    removes = sum(1 for r in rounds for o in r.ops if o.op == OP_REMOVE)
    updates = sum(1 for r in rounds for o in r.ops if o.op == OP_UPDATE)
    # 370 inbound-pallet adds + 8 fence panels = 378 adds; 370 removes; 15 updates.
    # Net active count after all rounds: 36000 + 378 - 370 = 36008.
    assert (adds, removes, updates) == (378, 370, 15), (adds, removes, updates)
    return rounds


def expected_active_count_after(rounds: Sequence[Round], upto: int) -> int:
    """Count of active boxes after applying rounds[0:upto] to the initial set."""
    n = N_INITIAL
    for r in rounds[:upto]:
        for o in r.ops:
            if o.op == OP_ADD:
                n += 1
            elif o.op == OP_REMOVE:
                n -= 1
    return n


# ---- the 14,000 query batch ------------------------------------------------

def _touch_queries() -> list[Query]:
    """Exact-face contact queries against known grid slots."""
    out: list[Query] = []
    rng = random.Random(SEED ^ 0x70_6F_63_68)
    for t in range(40):
        i = rng.randrange(0, 11)          # full aisles only
        side = rng.choice((-1, +1))
        b = rng.randrange(0, NBAY)
        k = rng.randrange(0, NLEVEL)
        sx0, sy0, sz0, sx1, sy1, sz1 = slot_bounds(i, side, b, k)
        mode = t % 4
        if mode == 0:
            # Query shares the slot's inner x face exactly; extend toward aisle.
            if side < 0:  # slot inner/high-x face is sx1 = cx-950
                q = (sx1, sy0, sz0, sx1 + 1_000, sy1, sz1)
            else:
                q = (sx0 - 1_000, sy0, sz0, sx0, sy1, sz1)
        elif mode == 1:
            # Share the slot's low-y face exactly.
            q = (sx0, sy0 - 800, sz0, sx1, sy0, sz1)
        elif mode == 2:
            # Share the slot's top-z face exactly (zero z-length contact).
            q = (sx0, sy0, sz1, sx1, sy1, sz1 + 800)
        else:
            # Query plane coincident with the slot's outer x face.
            if side < 0:
                q = (sx0, sy0, sz0, sx0, sy1, sz1)
            else:
                q = (sx1, sy0, sz0, sx1, sy1, sz1)
        out.append(Query(0, "touch", q, f"exact-face slot id={slot_id(i, side, b, k)} mode={mode}"))
    return out


def _empty_queries() -> list[Query]:
    """80 queries entirely above the 24 m columns (z >= 24200): guaranteed
    empty against every generated box."""
    out: list[Query] = []
    rng = random.Random(SEED ^ 0x45_4D_50_54)
    for t in range(80):
        x0 = rng.randint(0, 90_000)
        y0 = rng.randint(0, 110_000)
        z0 = 24_200 + rng.randint(0, 2_000)
        out.append(Query(0, "empty",
                         (x0, y0, z0, x0 + rng.randint(200, 2_000),
                          y0 + rng.randint(200, 2_000), z0 + 500),
                         "above-roof void"))
    return out


def _bulk_queries(n: int) -> list[Query]:
    rng = random.Random(SEED ^ 0x62_75_6C_6B)
    out: list[Query] = []
    for _ in range(n):
        kind = rng.random()
        if kind < 0.55:
            # Crane travel envelope along an aisle.
            i = rng.randrange(NAISLE)
            cx = aisle_cx(i)
            qx0 = cx - PATH_HALF_X
            qx1 = cx + PATH_HALF_X
            qy0 = rng.randint(2_000, 90_000)
            qy1 = min(qy0 + rng.randint(1_000, 8_000), 118_000)
            qz0 = rng.randint(100, 21_000)
            qz1 = min(qz0 + rng.randint(800, 2_500), 24_000)
            q = (qx0, qy0, qz0, qx1, qy1, qz1)
            out.append(Query(0, "travel", q, f"aisle A{i + 1:02d}"))
        elif kind < 0.90:
            # Fork reach into a rack face, targeted at a real grid cell.
            i = rng.randrange(0, 11)
            side = rng.choice((-1, +1))
            b = rng.randrange(NBAY)
            k = rng.randrange(NLEVEL)
            sx0, sy0, sz0, sx1, sy1, sz1 = slot_bounds(i, side, b, k)
            if side < 0:
                qx0, qx1 = sx0 - 450, sx1 + 300
            else:
                qx0, qx1 = sx0 - 300, sx1 + 450
            q = (qx0, sy0 - 100, sz0 - 100, qx1, sy1 + 100, sz1 + 100)
            out.append(Query(0, "reach", q,
                              f"fork->A{i + 1:02d} side{side:+d} b{b} l{k} "
                              f"slot={slot_id(i, side, b, k)}"))
        else:
            # Wide sweep envelope.
            x0 = rng.randint(0, 80_000)
            y0 = rng.randint(0, 100_000)
            z0 = rng.randint(100, 20_000)
            q = (x0, y0, z0,
                 x0 + rng.randint(1_500, 8_000),
                 y0 + rng.randint(1_500, 8_000),
                 min(z0 + rng.randint(1_000, 4_000), 24_000))
            out.append(Query(0, "wide", q, "wide sweep"))
    return out


def build_queries() -> list[Query]:
    qs: list[Query] = [
        Query(0, "pinned_main", MAIN_PATH, "A01 main crane path (business linkage)"),
        Query(1, "pinned_adj", ADJ_PATH, "A02 adjacent clear aisle path"),
    ]
    qs.extend(_touch_queries())     # 40  -> qid 2..41
    qs.extend(_empty_queries())     # 80  -> qid 42..121
    qs.extend(_bulk_queries(14_000 - len(qs)))  # 13878 -> qid 122..13999
    assert len(qs) == 14_000, len(qs)
    # Assign the fixed logical qid after construction (Query is frozen).
    return [Query(qid, q.kind, q.q, q.note) for qid, q in enumerate(qs)]


def query_tuples(qs: Sequence[Query]) -> list[tuple[int, int, int, int, int, int]]:
    return [q.q for q in qs]


# ---- precision edge worlds --------------------------------------------------

@dataclass(frozen=True)
class EdgeCase:
    name: str
    query: tuple[int, int, int, int, int, int]
    expect_count: int | None = None
    expect_level: int | None = None
    expect_min_id: int | None = None
    expect_volume: int | None = None


@dataclass(frozen=True)
class EdgeWorld:
    name: str
    boxes: tuple[Box, ...]
    cases: tuple[EdgeCase, ...]


def edge_worlds() -> list[EdgeWorld]:
    contact = EdgeWorld(
        "contact_plane_face",
        (
            Box(900_001, 3, 5_000, 0, 0, 5_000, 1_000, 1_000),   # zero-thick plane
            Box(900_002, 2, 0, 0, 0, 1_000, 1_000, 1_000),      # unit cube
        ),
        (
            EdgeCase("touch_plane_exact", (4_000, 0, 0, 5_000, 1_000, 1_000),
                     1, 3, 900_001, 0),
            EdgeCase("cross_plane_zero_len", (4_999, 0, 0, 5_001, 1_000, 1_000),
                     1, 3, 900_001, 0),
            EdgeCase("query_plane_on_cube_face", (1_000, 0, 0, 1_000, 1_000, 1_000),
                     1, 2, 900_002, 0),
            EdgeCase("disjoint_void", (6_000, 0, 0, 7_000, 1_000, 1_000),
                     0, -1, -1, 0),
        ),
    )
    nested = EdgeWorld(
        "nested_envelopes",
        (
            Box(900_003, 2, 0, 0, 0, 1_000, 1_000, 1_000),
            Box(900_004, 4, 100, 100, 100, 200, 200, 200),
        ),
        (
            EdgeCase("query_equals_outer", (0, 0, 0, 1_000, 1_000, 1_000),
                     2, 4, 900_004, 1_001_000_000),
            EdgeCase("query_equals_inner", (100, 100, 100, 200, 200, 200),
                     2, 4, 900_004, 2_000_000),
        ),
    )
    void = EdgeWorld(
        "empty_aisle",
        (Box(900_005, 1, 0, 0, 0, 10, 10, 10),),
        (EdgeCase("far_void", (50_000, 50_000, 50_000, 50_010, 50_010, 50_010),
                  0, -1, -1, 0),),
    )
    overflow_pos = EdgeWorld(
        "int128_overflow_positive_P3",
        (Box(910_001, 5, 0, 0, 0, P_BIG, P_BIG, P_BIG),),
        (EdgeCase("P_cubed_exact_128bit", (0, 0, 0, P_BIG, P_BIG, P_BIG),
                  1, 5, 910_001, VOL_P3),),
    )
    overflow_neg = EdgeWorld(
        "int128_overflow_symmetric_2P_cubed",
        (Box(910_002, 5, -P_BIG, -P_BIG, -P_BIG, P_BIG, P_BIG, P_BIG),),
        (EdgeCase("symmetric_side_6e9",
                  (-P_BIG, -P_BIG, -P_BIG, P_BIG, P_BIG, P_BIG),
                  1, 5, 910_002, VOL_2P_CUBED),),
    )
    return [contact, nested, void, overflow_pos, overflow_neg]


if __name__ == "__main__":
    # Quick inventory report when run directly.
    boxes = build_initial_boxes()
    print(f"initial boxes: {len(boxes)}")
    from collections import Counter
    # Category counts by id ranges.
    print("id range inventory:",
          "slots", sum(1 for b in boxes if b.id <= N_SLOT),
          "columns", sum(1 for b in boxes if N_SLOT < b.id <= N_SLOT + N_COLUMN),
          "conveyors", sum(1 for b in boxes if N_SLOT + N_COLUMN < b.id <= N_SLOT + N_COLUMN + N_CONVEYOR),
          "pallets", sum(1 for b in boxes if b.id > N_SLOT + N_COLUMN + N_CONVEYOR))
    rounds = build_rounds()
    for r in rounds:
        print(f"round {r.index} v{r.version} {r.name}: {len(r.ops)} ops, "
              f"active={expected_active_count_after(rounds, r.index)}")
    qs = build_queries()
    kinds = Counter(q.kind for q in qs)
    print("queries:", len(qs), dict(kinds))
    print("MAIN_PATH", MAIN_PATH, "ADJ_PATH", ADJ_PATH)
    print("VOL_P3 =", VOL_P3)
