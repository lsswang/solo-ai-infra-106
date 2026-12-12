/*
 * wengine.h - Compiled 3D safety-envelope collision engine (C ABI).
 *
 * Semantics (must match the native Python reference exactly):
 *   - Every box is a closed axis-aligned interval [lo, hi] in millimetres.
 *   - Two envelopes collide iff they overlap on ALL three axes with
 *     max(lo_a, lo_b) <= min(hi_a, hi_b)  (equality = surface contact).
 *   - A surface-only contact has intersection volume 0 but STILL counts as a
 *     collision. Intersection volumes are accumulated exactly in 128-bit
 *     integer arithmetic (the three axis lengths are widened to __int128
 *     before multiplication, so large forbidden zones cannot overflow the
 *     signed 64-bit product).
 *
 * All array strides are signed ELEMENT strides:
 *   - contiguous SoA arrays use stride 1;
 *   - an AoS matrix slice may point at a column with stride = row width;
 *   - a reverse-order slice passes a pointer at the LAST logical element
 *     and a negative stride (e.g. -1).
 * The engine keys records by explicit id, so presentation order never affects
 * the aggregated answer; per-query outputs are emitted in presentation order.
 */
#ifndef WENGINE_H
#define WENGINE_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WENGINE_API_VERSION 1

/* Change operations applied through we_apply_changes(). */
enum {
    WE_OP_ADD    = 1,
    WE_OP_REMOVE = 2,
    WE_OP_UPDATE = 3
};

/* Danger levels: larger value = higher risk. 0 is reserved for "unrated". */

/* One obstacle record / dump row. 64 bytes, naturally aligned. */
typedef struct WBox {
    int64_t  id;        /* stable obstacle identifier (unique while active) */
    int32_t  level;     /* danger level, >= 0 */
    int32_t  flags;     /* reserved, always 0 from the C API */
    int64_t  x0, y0, z0;
    int64_t  x1, y1, z1; /* closed bounds, each lo <= hi */
} WBox;

/* One change operation. Same footprint as WBox plus an op tag. */
typedef struct WEOp {
    int64_t  id;
    int32_t  level;
    int8_t   op;        /* WE_OP_* */
    int8_t   pad[3];
    int64_t  x0, y0, z0;
    int64_t  x1, y1, z1;
} WEOp;

/* Per-query aggregated result. 32 bytes. Volume is returned as two u64
 * words so it crosses the FFI boundary losslessly (value = lo | hi<<64). */
typedef struct WEResult {
    int32_t  collision_count; /* active obstacles touching/overlapping query */
    int32_t  max_level;       /* -1 when no collision */
    int64_t  min_id_at_max;   /* smallest id among max-level hits; -1 if none */
    uint64_t vol_lo;          /* exact cumulative intersection volume, low 64 */
    uint64_t vol_hi;          /* exact cumulative intersection volume, high 64 */
} WEResult;

typedef struct WEngine WEngine;

/* Build an engine from n initial obstacles given as six parallel coordinate
 * arrays (ids / levels likewise strided). Returns NULL on allocation failure
 * or invalid arguments. */
WEngine* we_create(int64_t n,
                   const int64_t* ids,     int64_t id_stride,
                   const int32_t* levels,  int64_t level_stride,
                   const int64_t* x0, const int64_t* y0, const int64_t* z0,
                   const int64_t* x1, const int64_t* y1, const int64_t* z1,
                   int64_t coord_stride);

void we_destroy(WEngine* e);

/* Apply a batch of change ops (add/remove/update), then rebuild the compact
 * BVH once for the whole round. Returns the new monotonic topology version
 * (initial engine is version 1; each successful batch increments by one),
 * or a negative error code:
 *   -1 invalid argument, -2 unknown id for remove/update, -3 duplicate add,
 *   -4 bad bounds. */
int64_t we_apply_changes(WEngine* e, int64_t nops, const WEOp* ops);

int64_t we_version(const WEngine* e);
int64_t we_active_count(const WEngine* e);

/* Dump all active records in compact engine order. If out==NULL or maxn==0
 * only returns the active count (used for sizing). Otherwise writes up to
 * maxn records and returns the total active count. */
int64_t we_dump(const WEngine* e, WBox* out, int64_t maxn);

/* Run a batch of nq queries. The six query coordinate arrays share
 * q_stride (signed element stride). Results are written in presentation
 * order to out[0..nq). If lat_ns is non-NULL it receives the per-query
 * pure-engine traversal time in nanoseconds (CLOCK_MONOTONIC).
 * Returns 0 on success, negative on bad arguments. */
int we_query(const WEngine* e, int64_t nq,
             const int64_t* qx0, const int64_t* qy0, const int64_t* qz0,
             const int64_t* qx1, const int64_t* qy1, const int64_t* qz1,
             int64_t q_stride,
             WEResult* out, int64_t* lat_ns);

/* Built-in deterministic self test: BVH traversal vs brute-force scan on
 * randomized cases plus int128 overflow / contact / nesting cases.
 * Returns 0 iff every check passes. Prints a report to stdout. */
int we_selftest(void);

/* Engine/library version string. */
const char* we_version_string(void);

#ifdef __cplusplus
}
#endif

#endif /* WENGINE_H */
