/*
 * cli.cpp - Command line front end for the wengine shared core.
 *
 *   wengine_cli selftest      run C++ BVH-vs-brute and semantics checks
 *   wengine_cli version       print version string
 *   wengine_cli bench-native  small compiled-only sanity benchmark
 */
#include "wengine.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <cstdint>

int main(int argc, char** argv) {
    if (argc >= 2 && std::strcmp(argv[1], "selftest") == 0) {
        return we_selftest();
    }
    if (argc >= 2 && std::strcmp(argv[1], "version") == 0) {
        std::printf("%s\n", we_version_string());
        return 0;
    }
    if (argc >= 2 && std::strcmp(argv[1], "bench-native") == 0) {
        /* Quick native smoke benchmark: 36k boxes, 14k queries, BVH path.
         * The authoritative five-pass benchmark lives in python/bench_perf.py
         * and includes marshalling + SQLite persistence. */
        const int N = 36000, Q = 14000;
        std::vector<int64_t> id(N), x0(N), y0(N), z0(N), x1(N), y1(N), z1(N);
        std::vector<int32_t> lv(N);
        uint64_t st = 42;
        auto rnd = [&]() -> uint64_t { st ^= st << 13; st ^= st >> 7; st ^= st << 17; return st; };
        for (int i = 0; i < N; ++i) {
            id[i] = i + 1;
            lv[i] = 1 + (int)(rnd() % 5);
            int64_t cx = (int64_t)(rnd() % 90000);
            int64_t cy = (int64_t)(rnd() % 90000);
            int64_t cz = (int64_t)(rnd() % 20000);
            x0[i] = cx; y0[i] = cy; z0[i] = cz;
            x1[i] = cx + 600 + (rnd() % 2000);
            y1[i] = cy + 600 + (rnd() % 2000);
            z1[i] = cz + 600 + (rnd() % 2000);
        }
        WEngine* e = we_create(N, id.data(), 1, lv.data(), 1,
            x0.data(), y0.data(), z0.data(), x1.data(), y1.data(), z1.data(), 1);
        if (!e) { std::fprintf(stderr, "create failed\n"); return 2; }
        std::vector<int64_t> qx0(Q), qy0(Q), qz0(Q), qx1(Q), qy1(Q), qz1(Q);
        std::vector<WEResult> res(Q);
        std::vector<int64_t> lat(Q);
        for (int q = 0; q < Q; ++q) {
            int64_t cx = (int64_t)(rnd() % 90000);
            int64_t cy = (int64_t)(rnd() % 90000);
            int64_t cz = (int64_t)(rnd() % 20000);
            qx0[q] = cx; qy0[q] = cy; qz0[q] = cz;
            qx1[q] = cx + 1000 + (rnd() % 3000);
            qy1[q] = cy + 1000 + (rnd() % 3000);
            qz1[q] = cz + 1000 + (rnd() % 3000);
        }
        int rc = we_query(e, Q, qx0.data(), qy0.data(), qz0.data(),
                          qx1.data(), qy1.data(), qz1.data(), 1,
                          res.data(), lat.data());
        if (rc != 0) { std::fprintf(stderr, "query failed %d\n", rc); return 2; }
        int64_t sum = 0, mx = 0;
        for (int q = 0; q < Q; ++q) { sum += lat[q]; if (lat[q] > mx) mx = lat[q]; }
        std::printf("bench-native: n=%d q=%d mean=%.2f ns max=%lld ns active=%lld\n",
                    N, Q, (double)sum / Q, (long long)mx,
                    (long long)we_active_count(e));
        we_destroy(e);
        return 0;
    }
    std::printf("usage: %s selftest|version|bench-native\n", argv[0]);
    return 1;
}
