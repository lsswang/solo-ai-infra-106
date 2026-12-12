# 自动化立体仓 · 三维安全包络实时碰撞检索 + 巷道堆垛机派令联动

编译态（C++17）三维闭区间相交引擎，经 `ctypes` 以纯 C ABI 接入 Python 编排层；
配本地单文件 SQLite 派令库（触发器只读封存 + SHA-256 哈希链）。
一键冷编译 + 三路独立核验（精确度 / 业务联动 / 硬性能），全部门禁通过。

> 参考机实测（容器单核 `aarch64`，g++ 12.2 `-O3`，Python 3.11.2，2026-12-12）：
> 冷编译 **1.30 s**；36,000 盒建树（含封送）中位 **28.8 ms**；八轮变更（含 8 次重建）
> 中位 **32.2 ms**；14,000 查询双视图批量（含 Python 封送）**19.4 / 25.8 ms**；
> 单查询引擎内 p50 ≈ **0.38 µs**、p99 ≈ **1.7 µs**、五趟双视图最坏长尾 **55 µs**，
> 远低于 0.1 s；相对纯 Python 全表扫描基线，**封送边界保守加速 267×**（原生 BVH 3645×，门槛 50×）；
> 峰值常驻 **63.7 MiB**（门槛 128 MiB）。

---

## 1. 快速开始

```bash
# 唯一评测入口：冷态编译 -> 11 项单元语义测试 -> 三路独立核验
bash run_all.sh

# 或分步执行
bash build.sh                         # 冷编译（rm -rf build）并跑 C++ 内置自检
python3 python/verify_precision.py    # 核验轨 1：精度 / 128 位 / 八轮残留 / 双视图
python3 python/verify_business.py     # 核验轨 2：SQLite 派令五场景 + 防篡改
python3 python/bench_perf.py         # 核验轨 3：五趟性能 + RSS + 基线对比
python3 python/baseline_script.py --sample 128   # 纯脚本基线（旧解释执行程序）
make selftest                         # 仅 C++ BVH==暴力 等内置自检
```

产物：

| 文件 | 内容 |
|---|---|
| `build/libwengine.so` | 编译态引擎（C ABI，可被 ctypes / 任意语言加载） |
| `build/wengine_cli` | 命令行：`selftest` / `version` / `bench-native` |
| `data/precision_report.json` | 轨 1 全部检查项与逐轮对照 |
| `data/business_report.json` | 轨 2 七个派令场景、围栏证据、防篡改结果 |
| `data/perf_report.json` | 五趟分项计时、双视图分位延迟、基线加速、RSS、门禁 |
| `data/full_report.json` | 三路汇总裁决 `overall_pass` |
| `data/dispatch.db` | 派令台单文件关系库（`orders` 触发器封存） |
| `data/bench.db` | 五趟指标 + 70,000 条查询结果落库 |
| `data/build_meta.json` | 冷编译耗时与工具链 |

无第三方 Python 依赖（仅标准库 `ctypes/sqlite3/hashlib/...`）；编译仅需 g++/clang++ 与 make（可选）。

---

## 2. 严格语义契约（与原生 Python 参照逐字段一致）

每个障碍/查询都是**轴向对齐的三维闭区间** `[lo, hi]`，单位毫米：

- 三轴同时满足 `max(q0,b0) <= min(q1,b1)` 才判碰撞；**等号成立即表面贴合/擦碰**。
- 单轴重叠长度 `len = min(hi) - max(lo)`；纯面接触时某轴 `len = 0`，
  交集体积 `= lx*ly*lz = 0`，但**碰撞计数 +1**。
- 体积在引擎内把三个轴长先拓宽到 `__int128` 再连乘、累加于 `unsigned __int128`，
  经 `vol_lo/vol_hi` 两个 u64 无损失传 Python 还原为任意精度整数。
  对 `P=3_000_000_000` 的大禁区，`P³ = 27,000,000,000,000,000,000,000,000,000`（2.7e28）
  远超 int64，朴素 `int64 连乘` 回绕为负数；本引擎结果与 Python 大整数**完全相等**。
- 聚合回传四元组：`collision_count`（含零体积接触）、`max_level`（危险等级越大越高，无碰撞为 -1）、
  `min_id_at_max`（最高同级中的最小障碍编号，遍历顺序无关）、`volume`（128 位精确累计）。

Python 金标准 `python/oracle.py` 是直白的全仓嵌套循环 + Python 任意精度整数，
不使用任何索引；编译引擎在每一轮、每一个抽查查询上都与其 `(count, level, id, volume)` 全字段比对。

边界用例（`dataset.edge_worlds()`，全部通过）：零厚度隔离面（`x0==x1`）、
零厚度查询面贴合盒面、交叉过面但体积为 0、嵌套包络（体积取各交集体之和）、
空巷道/屋顶以上空区返回 `(0,-1,-1,0)`、正/负大坐标 int128 陷阱。

---

## 3. 引擎架构与两组工程博弈的落地选择

### 3.1 空间索引：紧凑数组动态 BVH（而非哈希体素 / 扫掠剪枝）

工作负载是 36,000 个初始盒的混合体：33,000 个规则货位格、240 根
`400×400×24000 mm` 贯通立柱、480 段输送线、2,280 个在途/暂存托盘，
外加八轮中插入的 8 块 `60 mm` 厚、最高 2.2 m 的检修围栏（含沿巷道的细长回边板）。

- **三维哈希体素网格**对标准托盘近似常数时间，但 24 m 立柱与大片围栏会横跨成千上万个体素，
  造成体素膨胀与同一障碍重复访问；本场景不采用。
- **扫掠剪枝**对规则一维流很好，但三维波峰期增删频繁、需维护多轴排序结构，八轮中代价不稳定。
- 本实现采用 **SoA 紧凑数组 + 中位数分裂 BVH**（叶容量 8，按最长跨度中点 `nth_element` 均衡切分）：
  节点 AABB 是子节点的精确并集，**无重拟合虚胖**；对细长立柱/围栏包裹紧密。
  一轮内的全部增/删/改先合并到 `WEOp` 批次，应用后**整轮只重建一次 BVH**
  （36k 盒重建为毫秒级，实测八轮变更总耗时 ≈32 ms，含 378 增 / 370 删 / 15 改与 8 次重建），
  规避了逐 op 原地重拟合的停顿与包围盒膨胀。删除用 `unordered_map<id,slot>` + 交换删除（O(1)），
  因此八轮后 `we_dump` 与 Python 期望活动集**逐 id、逐字段完全一致（无残留）**。
- 查询为迭代式 BVH 遍历 + 闭区间节点剔除；叶节点用 SoA 连续数组扫描。
  **检索路径不存在全表暴力扫描**（轨 3 门禁 `no_full_table_scan`；C++ 自检另用 3000 查询×4000 盒
  把 BVH 结果与编译期暴力扫描逐字段对齐）。

### 3.2 内存与计算：SoA 六路平行阵列 + 无分支轴向掩码

- 六条边界 `int64` 平行数组 + `id(int64)` / `level(int32)`，热循环按轴连续读，
  缓存行利用率高；对比"六维边界塞进单结构体标量短路"的 AoS，避免每条记录读入无关字段与
  频繁分支预测失败。
- 叶内三轴重叠判定写成位运算掩码
  `(q0<=b1) & (b0<=q1) & (qz...)`（布尔按位与，不短路），
  `-O3` 下可向量化；命中后才做 128 位长度/体积与等级聚合。
- ABI 同时接受**带符号元素步长**：连续 SoA 传 `stride=1`；
  打包 AoS 六列矩阵可对每列传指针、`stride=6`；
  **正/反两套矩阵切片**通过"指针指向末行 + 负步长（-1 / -6）"表达。
  轨 1 的 P5/P6 对全部 14,000 查询验证：正向查询视图 vs 反跨步视图（结果按逻辑 qid 映射回序）
  以及正向 SoA / 反向 SoA / 正向 AoS 矩阵 / 反向 AoS 矩阵四种装载，结果**零差异**。

### 3.3 ABI（`src/wengine.h`）

```c
WEngine* we_create(n, ids, id_stride, levels, level_stride,
                  x0,y0,z0,x1,y1,z1, coord_stride);   // 步长为带符号元素数
int64_t  we_apply_changes(e, nops, const WEOp*);      // 返回新版本号或负错误码
int64_t  we_version(e);  int64_t we_active_count(e);
int64_t  we_dump(e, WBox* out, maxn);                // 全量活动记录（残留核查）
int      we_query(e, nq, qx0,...,qz1, q_stride,
                  WEResult* out, int64_t* lat_ns);    // lat_ns 可选：每查询原生纳秒
int      we_selftest(void);
```

`WEResult` 32 字节：`i32 count, i32 max_level, i64 min_id_at_max, u64 vol_lo, u64 vol_hi`。
Python 绑定见 `python/wengine_ffi.py`（`Engine` / `Box` / `Op` / `Result`）。

---

## 4. 确定性数字孪生与八轮变更（`python/dataset.py`）

种子固定 `20261212`，可复现。初始 **正好 36,000** 盒且 id 恰为 `1..36000`：

| 类别 | 数量 | id 段 | 几何要点 |
|---|---:|---|---|
| 货位格 | 33,000 | 1–33000 | 12 巷道 × 2 面 × 64  bay × 22 层规则网格（取前 33000） |
| 钢结构立柱 | 240 | 33001–33240 | 400×400×**24000**，12 巷 × 2 侧 × 10 站位 |
| 输送线段 | 480 | 33241–33720 | 南/北各 3×60 横线 + 东侧 2×60 纵线 |
| 在途/暂存托盘 | 2,280 | 33721–36000 | A03–A12 在途池 1598 + 南/北高架暂存 304 + 东网格 378 |

主巷道 **A01（中心 x=8000）** 与邻巷 **A02（x=16000）** 的钉选路径包络
`MAIN_PATH=[7350,40000,200,8650,50000,2400]`、`ADJ_PATH=[15350,40000,200,16650,50000,2400]`
与所有初始盒保持 ≥300 mm 正间隙（立柱/货位/托盘/输送线均不侵入）。

八轮（每轮一个批次，拓扑版本 1→9）：

1. `v2` 入库占格 +120（id 40001–40120，东入库网格）→ 36,120
2. `v3` 出库撤盒 −120（33721–33840）→ 36,000
3. `v4` 超宽托盘扩框 UPDATE 10 个（宽 1100→2400，等级 3→4）
4. `v5` 入库 +160（40121–40280）→ 36,160
5. `v6` 出库 −160（33841–34000）→ 36,000
6. **`v7` A01 检修围栏布设 +8（id 50001–50008，等级 5）**：4 块横跨面板
   `y∈[44970,45030]、z∈[0,2200]` 覆盖 `x∈[7100,8900]`，加 4 块巷道边缘回边板
7. `v8` 入库 +90（40281–40370）→ 36,098
8. `v9` 出库 −90（34001–34090）+ 5 个超宽扩框 → 终态 **36,008**

围栏轮后 `MAIN_PATH` 的**精确**内核结果被硬断言并经 Python 金标准复算：

```
count=4, max_level=5, min_id_at_max=50001, volume=156,000,000 mm³
（四块面板 x 重叠长度 200/450/450/200，y 长 60，z 长 2000：
 2·(200·60·2000) + 2·(450·60·2000) = 156,000,000）
```

14,000 查询固定逻辑序：qid 0/1 为 A01/A02 钉选业务路径；qid 2–41 为 40 个
精确面贴合查询；qid 42–121 为 80 个屋顶以上空区查询；qid 122–13999 为
13,878 个种子化 `travel / fork-reach / wide` 包络（含真实货位瞄准的货叉伸出）。

---

## 5. 巷道堆垛机派令台联动（`python/dispatch.py` + `verify_business.py`）

派令台消费内核四元组 + 拓扑版次 + 三类联锁信号，门禁优先级（失败闭合）：

1. **拓扑版次必须等于当前注册版次**——旧快照即使算出来"无碰撞"也拒绝（防误用旧版漏拦）；
2. 急停回路 → `ESTOP_LOCKED`（急停锁死）；
3. 载荷合规失败 → `OVERLOAD_REJECT`（超载拒发）；
4. 安全员复核未许可 → `NO_SAFETY_APPROVAL`；
5. `collision_count>0`（含零体积擦碰）→ `COLLISION_ABORT`（碰撞中止）；
6. 全部满足 → `DISPATCH_RUN`（放车）。

`data/dispatch.db` 为本地单文件关系库，表 `orders` 以指令编号为主键，
并建立 `BEFORE UPDATE/DELETE` 触发器，任何改写/删除都被 SQLite 以
`RAISE(ABORT, 'orders are sealed ...')` 拒绝（独立新连接同样被拦）；
每行另有 `prev_hash/row_hash`（SHA-256 规范串链），`verify_chain()` 全链重算。

轨 2 实跑序列（`business_report.json` / `dispatch.db` 可查）：

| 场景 | 指令号 | 输入要点 | 落库决策 |
|---|---|---|---|
| B1 升级前正常运行 | `CRN-A01-0001` | v1，A01 无碰撞，三信号齐备 | **DISPATCH_RUN** |
| B2 围栏突增拦截（状态翻转） | `CRN-A01-0002` | v7，4 碰撞/ lv5 / id50001 / 156M，信号全绿 | **COLLISION_ABORT** |
| B3 仅拍急停 | `CRN-A01-0003` | 碰撞结果不变，`estop=True` | **ESTOP_LOCKED** |
| B4 仅载荷超限 | `CRN-A01-0004` | 碰撞结果不变，`load_ok=False` | **OVERLOAD_REJECT** |
| B5 邻巷照常派车 | `CRN-A02-0001` | v7 A02 零碰撞，信号齐备 | **DISPATCH_RUN** |
| B6 缺安全员许可 | `CRN-A02-0002` | A02 零碰撞，`safety_approved=False` | **NO_SAFETY_APPROVAL** |
| B7 旧版次漏拦对照 | `CRN-A01-STALE-V6` | 重放 v6 快照（主路径确实 count=0，围栏尚不存在）但版次=6≠当前 7 | **STALE_TOPOLOGY_REJECT** |
| B8 不可篡改 | 对 `CRN-A01-0001` 等 | SQL UPDATE/DELETE（控制台连接 + 独立 raw 连接）、重复指令号 | 全部阻断；哈希链验证通过；原行不变；库目录仅 `dispatch.db` 单文件 |

B7 的对照含义是双重的：证据层记录"旧拓扑 v6 对同一主路径返回 0 碰撞"（漏拦真实存在），
联动层用版次门禁失败闭合，绝不凭过期结果放车。

---

## 6. 三路独立核验如何对应评测要求

`run_all.py` 以**三个独立 Python 子进程**分别运行三轨（独立解释器与 RSS 计量），
汇总 `data/full_report.json`，任一轨失败则整体退出码非 0。

### 轨 1 · 精确度（`verify_precision.py`，22 项检查全 PASS，约 1 s）

- C++ 内置自检：3000 随机查询 × 4000 随机盒，BVH vs 编译期暴力逐字段一致；
  面/平面接触、零厚度查询面、嵌套体积、空区、P³ 溢出、负步长装载共 7 组。
- 八轮逐轮：`we_dump` 全量导出与 Python 变更字典做 **id 集合 + 六边界 + 等级** 精确比对
  （`dump=exact, field_diffs=0`），并各跑 16 条分层查询 × 8 = 128 次 Python 金标准对照，零不一致。
- 边界世界 5 组 9 个用例：引擎 vs 金标准 + 硬编码期望值 + 反序视图，全过。
- 终态 160 条精选查询（含全部 122 个钉选/接触/空查询）Python 金标准零差异。
- 全量 14,000：正/反查询视图映射回序后零差异；四种障碍切片装载（SoA 正/反、AoS 矩阵正/反）
  对 14k 结果零差异。

### 轨 2 · 业务联动（`verify_business.py`，7 场景 + 8 项封存检查全 PASS，约 0.2 s）

见第 5 节表；数据库与报告均落盘。

### 轨 3 · 硬性能（`bench_perf.py`，6 项门禁全 PASS，五趟）

每趟独立重建引擎并跑满：36,000 初始盒封送+建树 → 八轮变更 → 14k 双视图查询
（C 内 `CLOCK_MONOTONIC` 逐查询纳秒计时）→ 14k 次封送式 one-shot FFI 延迟循环 →
指标行 + 14k 结果写入 `data/bench.db`。分项（五趟中位，毫秒）：

| 阶段 | 中位耗时 |
|---|---:|
| 建树（含 36k SoA 封送 + BVH） | 28.77 ms |
| 八轮变更（含 8 次重建） | 32.16 ms |
| 检索 14k 正向批量（含查询数组封送） | 19.42 ms |
| 检索 14k 反向跨步批量 | 25.83 ms |
| 写库（指标 + 14k 行，事务提交） | 19.83 ms |

延迟（五趟中位 / 五趟最坏）：正向单查询 p50 0.0004 ms、p99 0.0017 ms、最坏 max 0.032 ms；
反向 p50 0.0004 ms、p99 0.0016 ms、最坏 max 0.056 ms；封送式 one-shot p50 0.0051 ms、
p99 0.034 ms、偶发调度/GC 长尾最坏 6.45 ms——**所有中位与长尾均 < 100 ms**。

基线：`baseline_script.py` 的纯 Python 闭区间全表扫描在终态 36,008 盒上
128 条分布查询中位 **1.37 ms/查询**（p99 1.67 ms），投影全量 14k ≈ **19.1 s**；
与封送边界引擎中位 5.1 µs 相比 **267×**（原生 BVH 0.375 µs 相比为 3645×），≥50× 门禁通过。
`data/bench.db` 的 `bench_runs` / `query_results` 表留存每趟原始数据可复核。
峰值 RSS（`ru_maxrss`）**63.7 MiB ≤ 128 MiB**；进程内引擎单线程，`run_all.sh` 以 `taskset -c 0`
显式绑定单核（容器本身亦为 1 CPU）。

---

## 7. 目录结构与扩展点

```
/workspace
├── build.sh                 # 冷编译 + C++ 自检 + data/build_meta.json
├── run_all.sh               # 评测入口：编译 -> 单测 -> 三路核验
├── Makefile                 # make / make selftest / make verify / make clean
├── requirements.txt         # 无第三方依赖说明
├── src/
│   ├── wengine.h            # 纯 C ABI、结构体、错误码、语义注释
│   ├── engine.cpp           # SoA + 紧凑 BVH + 无分支掩码 + __int128 + ABI + 自检
│   └── cli.cpp              # selftest / version / bench-native
├── python/
│   ├── wengine_ffi.py      # ctypes 绑定；SoA / 反跨步 / AoS 矩阵切片
│   ├── oracle.py            # 原生 Python 严格闭区间金标准（任意精度）
│   ├── dataset.py           # 36k 盒 + 8 轮 + 14k 查询 + 边界世界（确定性）
│   ├── dispatch.py          # 派令门禁 + SQLite 封存触发器 + 哈希链
│   ├── verify_precision.py # 核验轨 1
│   ├── verify_business.py   # 核验轨 2
│   ├── bench_perf.py        # 核验轨 3
│   ├── baseline_script.py   # 纯脚本基线 CLI（--sample/--qids/--all/--round）
│   └── run_all.py           # 三轨子进程编排与总裁决
├── tests/test_semantics.py   # 11 项 unittest（ABI 布局/语义/数据不变量/封存）
└── data/                    # 报告与 SQLite 库（运行产物，可随时重生成）
```

集成到真实派令台时，只需：`Engine(initial_boxes)` → 每轮 `apply(ops)` →
`query_batch(path_envelopes, view=...)` 取 `Result` → 传入 `DispatchConsole.issue(...)`
（或复用 `decide()` 纯函数）；拓扑版次以 `Engine.version` 为准并在 `topology_versions` 登记。

## 8. 复现说明与边界

- 所有随机数均由固定种子生成，报告数字在同机多次运行仅有小幅抖动，门禁余量均在数量级以上。
- 坐标按毫米 int64 承载；体积按 128 位精确累计。当前数据集坐标范围远小于 int64 极限，
  溢出陷阱用例（±3e9 边长）专门验证了 64 位乘积回绕被 `__int128` 消除。
- 引擎查询路径为 BVH 索引检索；Python 金标准与 `baseline_script.py` 才是全表暴力扫描，
  用于正确性对照与加速比基线，不参与在线检索。
- 若环境无 `taskset`，`run_all.sh` 自动跳过绑定；`bench_perf.py` 内部仍尝试
  `sched_setaffinity({0})`，且引擎不创建工作线程。
