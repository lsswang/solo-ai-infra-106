/*
 * engine.cpp - Compiled 3D collision engine core.
 *
 * Architecture
 * ------------
 * Storage : SoA six-axis parallel int64 arrays (+ id / level arrays), which
 *           keeps every hot overlap test reading contiguous cache lines and
 *           lets the compiler turn the axis masks into branchless SIMD-ish
 *           code. Records are addressed by compact slot; id -> slot is kept
 *           in a hash map so remove/update are O(1).
 * Index   : A compact array BVH built by median partitioning on the longest
 *           extent. Node bounds are the exact union of their children (no
 *           refit inflation). All ops of one change round are coalesced and
 *           the BVH is rebuilt once after the batch: at 36k boxes a rebuild
 *           is a few milliseconds and is strictly cheaper than carrying
 *           refit bloat / per-op local rebalancing across eight rounds.
 * Query   : iterative BVH traversal with exact closed-interval node culling;
 *           leaves scan SoA slots with branchless axis overlap masks.
 * Aggreg  : count (contacts included), max danger level, smallest id at that
 *           level, and an exact unsigned __int128 cumulative volume.
 *
 * The query path never performs a full-table scan: candidate boxes are only
 * those reached through BVH nodes whose AABB intersects the query.
 */
#include "wengine.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <unordered_map>
#include <vector>

#if defined(__GNUC__)
#  define WE_LIKELY(x)   __builtin_expect(!!(x), 1)
#  define WE_UNLIKELY(x) __builtin_expect(!!(x), 0)
#else
#  define WE_LIKELY(x)   (x)
#  define WE_UNLIKELY(x) (x)
#endif

using i128 = __int128_t;
using u128 = __uint128_t;

namespace {

constexpr int LEAF_CAP = 8;      /* max boxes per BVH leaf */
constexpr int STACK_CAP = 256;   /* balanced tree height is ~log2(n/8) < 20 */

struct SoA {
    std::vector<int64_t>  id;
    std::vector<int32_t>  level;
    std::vector<int64_t>  x0, y0, z0, x1, y1, z1;

    void reserve(size_t n) {
        id.reserve(n); level.reserve(n);
        x0.reserve(n); y0.reserve(n); z0.reserve(n);
        x1.reserve(n); y1.reserve(n); z1.reserve(n);
    }
    size_t size() const { return id.size(); }

    void push(int64_t _id, int32_t _lv,
              int64_t a0, int64_t b0, int64_t c0,
              int64_t a1, int64_t b1, int64_t c1) {
        id.push_back(_id);
        level.push_back(_lv);
        x0.push_back(a0); y0.push_back(b0); z0.push_back(c0);
        x1.push_back(a1); y1.push_back(b1); z1.push_back(c1);
    }

    /* Swap-remove slot `s`; returns the id that moved into s (or -1). */
    int64_t swapRemove(size_t s) {
        size_t last = size() - 1;
        int64_t movedId = -1;
        if (s != last) {
            movedId = id[last];
            id[s] = id[last];
            level[s] = level[last];
            x0[s] = x0[last]; y0[s] = y0[last]; z0[s] = z0[last];
            x1[s] = x1[last]; y1[s] = y1[last]; z1[s] = z1[last];
        }
        id.pop_back(); level.pop_back();
        x0.pop_back(); y0.pop_back(); z0.pop_back();
        x1.pop_back(); y1.pop_back(); z1.pop_back();
        return movedId;
    }
};

struct BvhNode {
    int64_t lo[3];
    int64_t hi[3];
    int left;    /* internal: child node index; leaf: -1 */
    int right;   /* internal: child node index; leaf: first index in order */
    int cnt;     /* leaf: number of slots in order[right .. right+cnt) */
};

struct Agg {
    int32_t  count = 0;
    int32_t  maxLevel = -1;
    int64_t  minId = -1;
    u128     volume = 0;
};

/* Exact closed-interval overlap length widened to 128 bits.
 * Returns false when the closed intervals are disjoint. Equality gives
 * length 0 (surface contact) but the caller still counts the hit. */
inline bool axisLen128(int64_t q0, int64_t q1, int64_t b0, int64_t b1,
                       i128& len) {
    const int64_t lo = std::max(q0, b0);
    const int64_t hi = std::min(q1, b1);
    if (lo > hi) return false;
    len = (i128)hi - (i128)lo; /* >= 0, no 64-bit subtraction overflow */
    return true;
}

/* Branchless closed-interval overlap mask for one axis:
 * overlap iff q0 <= b1 AND b0 <= q1 (equality accepted). */
inline uint32_t axisMask(int64_t q0, int64_t q1, int64_t b0, int64_t b1) {
    return static_cast<uint32_t>((q0 <= b1) & (b0 <= q1));
}

inline bool nodeHits(const BvhNode& n,
                      int64_t qx0, int64_t qy0, int64_t qz0,
                      int64_t qx1, int64_t qy1, int64_t qz1) {
    return (qx0 <= n.hi[0] && n.lo[0] <= qx1) &&
           (qy0 <= n.hi[1] && n.lo[1] <= qy1) &&
           (qz0 <= n.hi[2] && n.lo[2] <= qz1);
}

class Engine {
public:
    SoA soa;
    std::unordered_map<int64_t, int32_t> slotOf;
    std::vector<BvhNode> nodes;
    std::vector<int> order;
    int root = -1;
    int64_t versionNo = 1;

    explicit Engine(int64_t n) {
        soa.reserve(static_cast<size_t>(n > 0 ? n : 0));
        slotOf.reserve(static_cast<size_t>(n * 2 + 1));
        slotOf.max_load_factor(0.7f);
    }

    void rebuildBvh() {
        const int n = static_cast<int>(soa.size());
        nodes.clear();
        order.resize(n);
        for (int i = 0; i < n; ++i) order[i] = i;
        if (n == 0) { root = -1; nodes.shrink_to_fit(); return; }

        /* Worst case a leaf per box -> <= 2n-1 nodes. */
        nodes.reserve(static_cast<size_t>(2 * n + 5));
        root = buildRange(0, n);
    }

private:
    int buildRange(int l, int r) {
        const int rangeLen = r - l;
        int nodeIdx = static_cast<int>(nodes.size());
        nodes.push_back(BvhNode{}); /* placeholder; recursion may append */

        if (rangeLen <= LEAF_CAP) {
            BvhNode& nd = nodes[nodeIdx];
            nd.lo[0] = nd.lo[1] = nd.lo[2] = std::numeric_limits<int64_t>::max();
            nd.hi[0] = nd.hi[1] = nd.hi[2] = std::numeric_limits<int64_t>::min();
            for (int k = l; k < r; ++k) {
                int s = order[k];
                nd.lo[0] = std::min(nd.lo[0], soa.x0[s]);
                nd.hi[0] = std::max(nd.hi[0], soa.x1[s]);
                nd.lo[1] = std::min(nd.lo[1], soa.y0[s]);
                nd.hi[1] = std::max(nd.hi[1], soa.y1[s]);
                nd.lo[2] = std::min(nd.lo[2], soa.z0[s]);
                nd.hi[2] = std::max(nd.hi[2], soa.z1[s]);
            }
            nd.left = -1;
            nd.right = l;
            nd.cnt = rangeLen;
            return nodeIdx;
        }

        /* Choose the axis with the largest extent of box midpoints. */
        int64_t mn[3] = { std::numeric_limits<int64_t>::max(),
                          std::numeric_limits<int64_t>::max(),
                          std::numeric_limits<int64_t>::max() };
        int64_t mx[3] = { std::numeric_limits<int64_t>::min(),
                          std::numeric_limits<int64_t>::min(),
                          std::numeric_limits<int64_t>::min() };
        for (int k = l; k < r; ++k) {
            int s = order[k];
            /* midpoint*2 = lo+hi (certified coordinates stay far below
             * INT64_MAX; the 128-bit volume path handles the trap values). */
            int64_t c[3] = {
                soa.x0[s] + soa.x1[s],
                soa.y0[s] + soa.y1[s],
                soa.z0[s] + soa.z1[s]
            };
            for (int a = 0; a < 3; ++a) { mn[a] = std::min(mn[a], c[a]); mx[a] = std::max(mx[a], c[a]); }
        }
        int axis = 0;
        int64_t bestSpan = mx[0] - mn[0];
        for (int a = 1; a < 3; ++a) {
            int64_t span = mx[a] - mn[a];
            if (span > bestSpan) { bestSpan = span; axis = a; }
        }
        const int mid = l + rangeLen / 2;
        const int ax = axis;
        std::nth_element(order.begin() + l, order.begin() + mid,
                         order.begin() + r,
                         [&](int ia, int ib) {
                             int64_t ca, cb;
                             if (ax == 0) {
                                 ca = soa.x0[ia] + soa.x1[ia];
                                 cb = soa.x0[ib] + soa.x1[ib];
                             } else if (ax == 1) {
                                 ca = soa.y0[ia] + soa.y1[ia];
                                 cb = soa.y0[ib] + soa.y1[ib];
                             } else {
                                 ca = soa.z0[ia] + soa.z1[ia];
                                 cb = soa.z0[ib] + soa.z1[ib];
                             }
                             if (ca != cb) return ca < cb;
                             return ia < ib; /* deterministic tie-break */
                         });

        int lc = buildRange(l, mid);
        int rc = buildRange(mid, r);

        BvhNode& nd = nodes[nodeIdx]; /* safe: reserve() bounds reallocation */
        const BvhNode& ln = nodes[lc];
        const BvhNode& rn = nodes[rc];
        for (int a = 0; a < 3; ++a) {
            nd.lo[a] = std::min(ln.lo[a], rn.lo[a]);
            nd.hi[a] = std::max(ln.hi[a], rn.hi[a]);
        }
        nd.left = lc;
        nd.right = rc;
        nd.cnt = 0;
        return nodeIdx;
    }

public:
    /* Evaluate one query against the whole index. */
    WEResult queryOne(int64_t qx0, int64_t qy0, int64_t qz0,
                      int64_t qx1, int64_t qy1, int64_t qz1) const {
        Agg agg;
        if (root >= 0) {
            int stk[STACK_CAP];
            int sp = 0;
            stk[sp++] = root;
            while (sp > 0) {
                const BvhNode& nd = nodes[stk[--sp]];
                if (WE_UNLIKELY(!nodeHits(nd, qx0, qy0, qz0, qx1, qy1, qz1)))
                    continue;
                if (nd.left < 0) {
                    /* Leaf: scan compact slot range with branchless masks. */
                    const int end = nd.right + nd.cnt;
                    for (int k = nd.right; k < end; ++k) {
                        const int s = order[k];
                        const uint32_t m =
                            axisMask(qx0, qx1, soa.x0[s], soa.x1[s]) &
                            axisMask(qy0, qy1, soa.y0[s], soa.y1[s]) &
                            axisMask(qz0, qz1, soa.z0[s], soa.z1[s]);
                        if (WE_LIKELY(m == 0)) continue;

                        i128 lx = 0, ly = 0, lz = 0;
                        /* Masks already proved closed-interval overlap. */
                        axisLen128(qx0, qx1, soa.x0[s], soa.x1[s], lx);
                        axisLen128(qy0, qy1, soa.y0[s], soa.y1[s], ly);
                        axisLen128(qz0, qz1, soa.z0[s], soa.z1[s], lz);
                        u128 vol = (u128)lx * (u128)ly * (u128)lz;
                        agg.volume += vol;

                        const int32_t lv = soa.level[s];
                        const int64_t id = soa.id[s];
                        ++agg.count;
                        if (lv > agg.maxLevel) {
                            agg.maxLevel = lv;
                            agg.minId = id;
                        } else if (lv == agg.maxLevel && id < agg.minId) {
                            agg.minId = id;
                        }
                    }
                } else {
                    if (sp + 2 <= STACK_CAP) {
                        stk[sp++] = nd.left;
                        stk[sp++] = nd.right;
                    }
                }
            }
        }
        WEResult r{};
        r.collision_count = agg.count;
        r.max_level = agg.maxLevel;
        r.min_id_at_max = agg.minId;
        r.vol_lo = (uint64_t)agg.volume;
        r.vol_hi = (uint64_t)(agg.volume >> 64);
        return r;
    }

    /* Independent brute-force scan, used by the built-in self test. */
    WEResult queryBrute(int64_t qx0, int64_t qy0, int64_t qz0,
                        int64_t qx1, int64_t qy1, int64_t qz1) const {
        Agg agg;
        const size_t n = soa.size();
        for (size_t s = 0; s < n; ++s) {
            uint32_t m =
                axisMask(qx0, qx1, soa.x0[s], soa.x1[s]) &
                axisMask(qy0, qy1, soa.y0[s], soa.y1[s]) &
                axisMask(qz0, qz1, soa.z0[s], soa.z1[s]);
            if (!m) continue;
            i128 lx = 0, ly = 0, lz = 0;
            axisLen128(qx0, qx1, soa.x0[s], soa.x1[s], lx);
            axisLen128(qy0, qy1, soa.y0[s], soa.y1[s], ly);
            axisLen128(qz0, qz1, soa.z0[s], soa.z1[s], lz);
            agg.volume += (u128)lx * (u128)ly * (u128)lz;
            const int32_t lv = soa.level[s];
            const int64_t id = soa.id[s];
            ++agg.count;
            if (lv > agg.maxLevel) { agg.maxLevel = lv; agg.minId = id; }
            else if (lv == agg.maxLevel && id < agg.minId) { agg.minId = id; }
        }
        WEResult r{};
        r.collision_count = agg.count;
        r.max_level = agg.maxLevel;
        r.min_id_at_max = agg.minId;
        r.vol_lo = (uint64_t)agg.volume;
        r.vol_hi = (uint64_t)(agg.volume >> 64);
        return r;
    }
};

/* ---------- strided access helpers ---------- */

template <class T>
static inline const T& strideAt(const T* base, int64_t i, int64_t strideElems) {
    return base[i * strideElems]; /* signed stride is well defined */
}

static bool boundsValid(int64_t x0, int64_t y0, int64_t z0,
                        int64_t x1, int64_t y1, int64_t z1) {
    return x0 <= x1 && y0 <= y1 && z0 <= z1;
}

static bool resultEqual(const WEResult& a, const WEResult& b) {
    return a.collision_count == b.collision_count &&
           a.max_level == b.max_level &&
           a.min_id_at_max == b.min_id_at_max &&
           a.vol_lo == b.vol_lo && a.vol_hi == b.vol_hi;
}

static int64_t nowNs() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

} /* namespace */

/* ============================ C ABI ============================ */

extern "C" WEngine* we_create(int64_t n,
                              const int64_t* ids, int64_t id_stride,
                              const int32_t* levels, int64_t level_stride,
                              const int64_t* x0, const int64_t* y0, const int64_t* z0,
                              const int64_t* x1, const int64_t* y1, const int64_t* z1,
                              int64_t coord_stride) {
    if (n < 0 || !ids || !levels || !x0 || !y0 || !z0 || !x1 || !y1 || !z1 ||
        id_stride == 0 || level_stride == 0 || coord_stride == 0)
        return nullptr;
    Engine* e = new (std::nothrow) Engine(n);
    if (!e) return nullptr;
    try {
        for (int64_t i = 0; i < n; ++i) {
            int64_t id = strideAt(ids, i, id_stride);
            int32_t lv = strideAt(levels, i, level_stride);
            int64_t ax0 = strideAt(x0, i, coord_stride);
            int64_t ay0 = strideAt(y0, i, coord_stride);
            int64_t az0 = strideAt(z0, i, coord_stride);
            int64_t ax1 = strideAt(x1, i, coord_stride);
            int64_t ay1 = strideAt(y1, i, coord_stride);
            int64_t az1 = strideAt(z1, i, coord_stride);
            if (!boundsValid(ax0, ay0, az0, ax1, ay1, az1)) { delete e; return nullptr; }
            if (e->slotOf.find(id) != e->slotOf.end()) { delete e; return nullptr; }
            int32_t slot = static_cast<int32_t>(e->soa.size());
            e->soa.push(id, lv, ax0, ay0, az0, ax1, ay1, az1);
            e->slotOf.emplace(id, slot);
        }
        e->rebuildBvh();
    } catch (...) {
        delete e;
        return nullptr;
    }
    return reinterpret_cast<WEngine*>(e);
}

extern "C" void we_destroy(WEngine* h) {
    delete reinterpret_cast<Engine*>(h);
}

extern "C" int64_t we_apply_changes(WEngine* h, int64_t nops, const WEOp* ops) {
    Engine* e = reinterpret_cast<Engine*>(h);
    if (!e || nops < 0 || (!ops && nops > 0)) return -1;
    try {
        for (int64_t i = 0; i < nops; ++i) {
            const WEOp& op = ops[i];
            if (!boundsValid(op.x0, op.y0, op.z0, op.x1, op.y1, op.z1))
                return -4;
            auto it = e->slotOf.find(op.id);
            if (op.op == WE_OP_ADD) {
                if (it != e->slotOf.end()) return -3;
                int32_t slot = static_cast<int32_t>(e->soa.size());
                e->soa.push(op.id, op.level, op.x0, op.y0, op.z0,
                            op.x1, op.y1, op.z1);
                e->slotOf.emplace(op.id, slot);
            } else if (op.op == WE_OP_REMOVE) {
                if (it == e->slotOf.end()) return -2;
                int32_t s = it->second;
                int64_t moved = e->soa.swapRemove(static_cast<size_t>(s));
                e->slotOf.erase(it);
                if (moved >= 0) e->slotOf[moved] = s;
            } else if (op.op == WE_OP_UPDATE) {
                if (it == e->slotOf.end()) return -2;
                int32_t s = it->second;
                e->soa.level[s] = op.level;
                e->soa.x0[s] = op.x0; e->soa.y0[s] = op.y0; e->soa.z0[s] = op.z0;
                e->soa.x1[s] = op.x1; e->soa.y1[s] = op.y1; e->soa.z1[s] = op.z1;
            } else {
                return -1;
            }
        }
        e->versionNo += 1;
        e->rebuildBvh();
    } catch (...) {
        return -1;
    }
    return e->versionNo;
}

extern "C" int64_t we_version(const WEngine* h) {
    return reinterpret_cast<const Engine*>(h)->versionNo;
}

extern "C" int64_t we_active_count(const WEngine* h) {
    return static_cast<int64_t>(reinterpret_cast<const Engine*>(h)->soa.size());
}

extern "C" int64_t we_dump(const WEngine* h, WBox* out, int64_t maxn) {
    const Engine* e = reinterpret_cast<const Engine*>(h);
    if (!e) return -1;
    int64_t n = static_cast<int64_t>(e->soa.size());
    if (!out || maxn <= 0) return n;
    int64_t w = std::min(n, maxn);
    for (int64_t i = 0; i < w; ++i) {
        out[i].id = e->soa.id[i];
        out[i].level = e->soa.level[i];
        out[i].flags = 0;
        out[i].x0 = e->soa.x0[i]; out[i].y0 = e->soa.y0[i]; out[i].z0 = e->soa.z0[i];
        out[i].x1 = e->soa.x1[i]; out[i].y1 = e->soa.y1[i]; out[i].z1 = e->soa.z1[i];
    }
    return n;
}

extern "C" int we_query(const WEngine* h, int64_t nq,
                        const int64_t* qx0, const int64_t* qy0, const int64_t* qz0,
                        const int64_t* qx1, const int64_t* qy1, const int64_t* qz1,
                        int64_t q_stride,
                        WEResult* out, int64_t* lat_ns) {
    const Engine* e = reinterpret_cast<const Engine*>(h);
    if (!e || nq < 0 || !out || !qx0 || !qy0 || !qz0 || !qx1 || !qy1 || !qz1 ||
        q_stride == 0)
        return -1;
    for (int64_t i = 0; i < nq; ++i) {
        int64_t a0 = strideAt(qx0, i, q_stride);
        int64_t b0 = strideAt(qy0, i, q_stride);
        int64_t c0 = strideAt(qz0, i, q_stride);
        int64_t a1 = strideAt(qx1, i, q_stride);
        int64_t b1 = strideAt(qy1, i, q_stride);
        int64_t c1 = strideAt(qz1, i, q_stride);
        if (!boundsValid(a0, b0, c0, a1, b1, c1)) {
            /* Invalid query bounds are reported as an error rather than
             * silently producing nonsense; Python generator never emits. */
            return -2;
        }
        int64_t t0 = lat_ns ? nowNs() : 0;
        out[i] = e->queryOne(a0, b0, c0, a1, b1, c1);
        if (lat_ns) lat_ns[i] = nowNs() - t0;
    }
    return 0;
}

extern "C" const char* we_version_string(void) {
    return "wengine 1.0.0 (C++17 BVH/SoA, __int128 exact volume)";
}

/* ============================ self test ============================ */

namespace {

struct Rng {
    uint64_t s = 0x123456789abcdef0ULL;
    uint64_t next() {
        /* xorshift64* */
        s ^= s << 13; s ^= s >> 7; s ^= s << 17;
        return s;
    }
    int64_t between(int64_t lo, int64_t hi) {
        if (hi <= lo) return lo;
        uint64_t span = static_cast<uint64_t>(hi - lo + 1);
        return lo + static_cast<int64_t>(next() % span);
    }
};

static int check(const char* name, bool ok, const char* detail = "") {
    std::printf("  [%s] %s%s%s\n", ok ? "PASS" : "FAIL", name,
                detail[0] ? " -- " : "", detail);
    return ok ? 0 : 1;
}

} /* namespace */

extern "C" int we_selftest(void) {
    int failures = 0;
    std::printf("== wengine built-in self test ==\n");

    /* 1) Deterministic randomized BVH vs brute force over a dense-ish set. */
    {
        constexpr int N = 4000;
        Engine e(N);
        Rng rng;
        for (int i = 0; i < N; ++i) {
            int64_t cx = rng.between(-2000, 120000);
            int64_t cy = rng.between(-2000, 100000);
            int64_t cz = rng.between(-500, 24000);
            int64_t dx = rng.between(1, 4000), dy = rng.between(1, 4000), dz = rng.between(1, 3000);
            int32_t lv = static_cast<int32_t>(rng.between(1, 5));
            e.soa.push(100000LL + i, lv, cx, cy, cz, cx + dx, cy + dy, cz + dz);
            e.slotOf.emplace(100000LL + i, i);
        }
        e.rebuildBvh();
        int mismatches = 0;
        for (int q = 0; q < 3000; ++q) {
            int64_t qx0 = rng.between(-3000, 120000);
            int64_t qy0 = rng.between(-3000, 100000);
            int64_t qz0 = rng.between(-1000, 24000);
            int64_t qx1 = qx0 + rng.between(0, 6000);
            int64_t qy1 = qy0 + rng.between(0, 6000);
            int64_t qz1 = qz0 + rng.between(0, 4000);
            WEResult a = e.queryOne(qx0, qy0, qz0, qx1, qy1, qz1);
            WEResult b = e.queryBrute(qx0, qy0, qz0, qx1, qy1, qz1);
            if (!resultEqual(a, b)) {
                ++mismatches;
                if (mismatches <= 3) {
                    char d[256];
                    std::snprintf(d, sizeof(d),
                        "q=%d bvh(c=%d,lv=%d,id=%lld,vol=%016llx%016llx) "
                        "brute(c=%d,lv=%d,id=%lld,vol=%016llx%016llx)",
                        q, a.collision_count, a.max_level, (long long)a.min_id_at_max,
                        (unsigned long long)a.vol_hi, (unsigned long long)a.vol_lo,
                        b.collision_count, b.max_level, (long long)b.min_id_at_max,
                        (unsigned long long)b.vol_hi, (unsigned long long)b.vol_lo);
                    std::printf("    mismatch: %s\n", d);
                }
            }
        }
        failures += check("random BVH==brute (3000 queries x 4000 boxes)",
                          mismatches == 0, mismatches ? "mismatches" : "");
    }

    /* 2) Surface contact counts but zero volume. */
    {
        Engine e(2);
        e.soa.push(1, 3, 0, 0, 0, 1000, 1000, 1000);       /* solid */
        e.soa.push(2, 5, 5000, 0, 0, 5000, 1000, 1000);    /* zero-thick plane x=5000 */
        e.slotOf.emplace(1, 0); e.slotOf.emplace(2, 1);
        e.rebuildBvh();
        /* query touches the plane exactly at x=5000 and overlaps the solid?
         * q x [4000,5000]: touches plane at 5000; does NOT reach solid [0,1000]. */
        WEResult r = e.queryOne(4000, 0, 0, 5000, 1000, 1000);
        bool ok = r.collision_count == 1 && r.max_level == 5 && r.min_id_at_max == 2 &&
                  r.vol_lo == 0 && r.vol_hi == 0;
        char d[128]; std::snprintf(d, sizeof(d), "count=%d lv=%d id=%lld vol=%llu",
            r.collision_count, r.max_level, (long long)r.min_id_at_max,
            (unsigned long long)r.vol_lo);
        failures += check("face/plane contact counted with zero volume", ok, d);

        /* Query plane exactly coincident with the solid's face x=1000. */
        WEResult r2 = e.queryOne(1000, 0, 0, 1000, 1000, 1000);
        /* hits solid face (id1, lv3, zero vol) and plane? plane x=5000 no. */
        bool ok2 = r2.collision_count == 1 && r2.max_level == 3 && r2.min_id_at_max == 1 &&
                   r2.vol_lo == 0;
        failures += check("zero-thickness query on box face", ok2, "");
    }

    /* 3) Nested envelopes: volume is sum of exact intersections. */
    {
        Engine e(2);
        e.soa.push(1, 2, 0, 0, 0, 1000, 1000, 1000);
        e.soa.push(2, 4, 100, 100, 100, 200, 200, 200);
        e.slotOf.emplace(1, 0); e.slotOf.emplace(2, 1);
        e.rebuildBvh();
        WEResult r = e.queryOne(0, 0, 0, 1000, 1000, 1000);
        const u128 expect = (u128)1000 * 1000 * 1000 + (u128)100 * 100 * 100;
        u128 got = (u128)r.vol_lo | ((u128)r.vol_hi << 64);
        bool ok = r.collision_count == 2 && r.max_level == 4 && r.min_id_at_max == 2 &&
                  got == expect;
        char d[160]; std::snprintf(d, sizeof(d),
            "count=%d lv=%d id=%lld vol=%llu (expect 1001000000)",
            r.collision_count, r.max_level, (long long)r.min_id_at_max,
            (unsigned long long)got);
        failures += check("nested envelopes exact cumulative volume", ok, d);
    }

    /* 4) Empty void -> no collision. */
    {
        Engine e(1);
        e.soa.push(7, 1, 0, 0, 0, 10, 10, 10);
        e.slotOf.emplace(7, 0);
        e.rebuildBvh();
        WEResult r = e.queryOne(50000, 50000, 50000, 50010, 50010, 50010);
        bool ok = r.collision_count == 0 && r.max_level == -1 && r.min_id_at_max == -1 &&
                  r.vol_lo == 0 && r.vol_hi == 0;
        failures += check("empty aisle/void returns zero", ok, "");
    }

    /* 5) int64 overflow trap: P^3 with P=3e9 -> 2.7e28 needs 128 bits. */
    {
        const int64_t P = 3000000000LL;
        Engine e(1);
        e.soa.push(910001, 5, 0, 0, 0, P, P, P);
        e.slotOf.emplace(910001, 0);
        e.rebuildBvh();
        WEResult r = e.queryOne(0, 0, 0, P, P, P);
        const u128 expect = (u128)P * (u128)P * (u128)P;
        u128 got = (u128)r.vol_lo | ((u128)r.vol_hi << 64);
        /* Demonstrate the naive 64-bit product cannot hold P^3: the exact
         * value exceeds INT64_MAX and the wrapping signed result is negative.
         * Unsigned multiply wraps deterministically (plain signed P*P*P would
         * itself be UB at the overflowing multiply). */
        uint64_t naiveU = (uint64_t)P * (uint64_t)P * (uint64_t)P;
        int64_t naive = static_cast<int64_t>(naiveU);
        bool naiveWraps = (expect > (u128)std::numeric_limits<int64_t>::max()) &&
                          (naive < 0);
        bool ok = r.collision_count == 1 && got == expect && r.vol_hi != 0 && naiveWraps;
        char d[200];
        std::snprintf(d, sizeof(d),
            "exact=27000000000000000000000000000 vol_hi=%llu vol_lo=%llu "
            "naive_i64=%lld (negative => wrapped)",
            (unsigned long long)r.vol_hi, (unsigned long long)r.vol_lo,
            (long long)naive);
        failures += check("128-bit volume defeats int64 multiply overflow", ok, d);
    }

    /* 6) Reverse-stride presentation through the C API equals forward. */
    {
        constexpr int N = 200;
        std::vector<int64_t> ids(N), x0(N), y0(N), z0(N), x1(N), y1(N), z1(N);
        std::vector<int32_t> lv(N);
        Rng rng;
        for (int i = 0; i < N; ++i) {
            ids[i] = 2000 + i; lv[i] = static_cast<int32_t>(rng.between(1, 5));
            int64_t cx = rng.between(0, 50000), cy = rng.between(0, 50000), cz = rng.between(0, 10000);
            x0[i] = cx; y0[i] = cy; z0[i] = cz;
            x1[i] = cx + rng.between(1, 1500); y1[i] = cy + rng.between(1, 1500);
            z1[i] = cz + rng.between(1, 1500);
        }
        WEngine* f = we_create(N, ids.data(), 1, lv.data(), 1,
            x0.data(), y0.data(), z0.data(), x1.data(), y1.data(), z1.data(), 1);
        /* Reverse presentation: pointer to last + stride -1. */
        WEngine* rv = we_create(N, ids.data() + N - 1, -1, lv.data() + N - 1, -1,
            x0.data() + N - 1, y0.data() + N - 1, z0.data() + N - 1,
            x1.data() + N - 1, y1.data() + N - 1, z1.data() + N - 1, -1);
        int bad = 0;
        for (int q = 0; q < 500; ++q) {
            int64_t qx0 = rng.between(-500, 50000), qy0 = rng.between(-500, 50000),
                    qz0 = rng.between(-500, 10000);
            int64_t qx1 = qx0 + rng.between(0, 2000), qy1 = qy0 + rng.between(0, 2000),
                    qz1 = qz0 + rng.between(0, 2000);
            WEResult a{}, b{};
            we_query(f, 1, &qx0, &qy0, &qz0, &qx1, &qy1, &qz1, 1, &a, nullptr);
            we_query(rv, 1, &qx0, &qy0, &qz0, &qx1, &qy1, &qz1, 1, &b, nullptr);
            if (!resultEqual(a, b)) ++bad;
        }
        we_destroy(f); we_destroy(rv);
        failures += check("reverse negative-stride load matches forward", bad == 0,
                          bad ? "mismatches" : "");
    }

    std::printf("== self test %s (%d failure%s) ==\n",
                failures == 0 ? "OK" : "FAILED", failures, failures == 1 ? "" : "s");
    return failures == 0 ? 0 : 1;
}
