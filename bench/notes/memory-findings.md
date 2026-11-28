# Where the 663 MB actually goes — and why the 400 MB budget does not bound it

Read-only analysis, 2026-11-27. Board `D:\CodeProjects\drone-arm\hardware\main\rev_b\main_rev_b.kicad_pcb`
(4 Cu layers, 679 terminals, 710 segments, 401 vias, 657 pads, 0 zones). No `src/`, `include/`, `tests/` file
was modified and nothing was rebuilt. All numbers below are labelled **[M]** measured or **[E]** estimate.

## 1. What `--memory-budget-mb` actually controls (and what it cannot)

`memory_budget_bytes` enters exactly **four** expressions, all pure parameter clamps in `src/maturity.cpp`.
Nothing in this path allocates, reserves, frees, or observes the heap.

| Site | Bound | At 400 MB | Binds? |
|---|---|---|---|
| `src/maturity.cpp:208-213` | `mem_cells = memory_budget_bytes / 64` for hier grid cells | 6.5 M cells | **No** — base `max_grid_cells` is 8 M; never reached |
| `src/maturity.cpp:217-219` | `route_k` via `bound_by_mem(want, budget, 128 MB)` | 3 | Yes (K wants 12 at CLOSURE) |
| `src/maturity.cpp:233-246` | `batch_width = min(want, budget / per_task_bytes)` | 25 | Yes for `remaining>=128`; collapses to 8 below that |
| `src/maturity.cpp:273-279` | `recovery_beam` via `bound_by_mem(..., 256 MB)` | 1 | Yes |

`bound_by_mem` itself is `src/maturity.cpp:140-148` — `max(floor, budget/per_unit)`, no allocation.
`int threads_effective` is taken by `effective_budget_for_phase` (`src/maturity.cpp:156`) but is **only
copied into the output struct at `src/maturity.cpp:331` and printed at `:374`**. Grep for
`memory_budget_bytes /` yields four divisors — `maturity.cpp:209,240`, `portfolio.cpp:163`,
`recovery.cpp:702`, `engine.cpp:2952` — **none divides by the thread count**. **So the budget is a
per-process number applied to per-thread work**: eight threads each get an allowance as if sole occupant.
That is the structural root cause.

## 2. Measured RSS time series — memory is spent only inside the epoch loop

`bench/notes/rss-sample.ps1` samples `Get-Process WorkingSet64` / `PrivateMemorySize64` every 200 ms.
Run `run-ep2` (8 threads, 400 MB, `--max-epochs 2 --timeout 300`, wall 253.5 s, exit 5).

| t (s) | phase | WS MB | private MB |
|---|---|---|---|
| 0.3 | startup / import | 31.5 | 30.9 |
| 8–150 | **escape stage** (151.7 s of the 253 s wall) | 14–21 | 10–31 |
| 154.7 | escape done, before epochs | 11.7 | 7.9 |
| 158.0 → 165.6 | epoch 0 (graph builds + A*) | 31 → **427.7** → 14 | 32 → **634.0** → 10.6 |
| 166–175 | arbitration / commit | 15 | 12 |
| 175.1 → 192.0 | epoch 1 | 33 → 412.7 → 133 | 40 → **616.8** → 133 |
| 196–250 | later generations + verify | oscillates 120–420 | 120–627 |

**[M]** Peak 427.7 MB WS / 634.0 MB private vs the 663 MB the benchmark harness reported (`bench/run.ps1:52-56`
polls `WorkingSet64` every 200 ms and keeps a max). **The escape stage — 60 % of wall time — never exceeds
31 MB.** All ~600 MB is transient scratch inside the epoch loop's graph-build + A* + recovery phase, on a
board whose *committed* copper is only ~70 KB (710 segments × 56 B + 401 vias × 80 B).

## 3. Ablation matrix — peak tracks THREAD COUNT, not the budget

All runs: same board, `--seed 42`, `--max-epochs 2 --timeout 300`, 8 threads unless noted. **[M]**

| run | threads | budget | route_k | hier | wall s | peak WS | peak private |
|---|---|---|---|---|---|---|---|
| `t1` | 1 | 400 | 3 | on | 308.3 | 155.1 | **198.8** |
| `t4` | 4 | 400 | 3 | on | 311.6 | 387.0 | **511.1** |
| `ep2` | 8 | 400 | 3 | on | 253.5 | 427.7 | **634.0** |
| `k1r` | 8 | 400 | **1** | on | 242.6 | 382.3 | 577.9 |
| `bud64` | 8 | **64** | 1 | on | 225.5 | 428.2 | **666.7** |
| `nohier` | 8 | 400 | 3 | **off** | 228.9 | 443.0 | **687.0** |

Three load-bearing conclusions:

1. **The budget is a no-op.** Cutting it 400 → 64 MB (6.25×) *raised* peak private 634 → 667 MB. Direct
   measured proof that `--memory-budget-mb` does not reach the allocator; it moved `route_k` 3→1 and
   `batch_width` 25→4 (`run-bud64/report.json` budget block) and the footprint still grew.
2. **Thread count is the real dial.** 199 → 511 → 634 MB private for 1 → 4 → 8 threads.
3. **Hierarchy is not the hog.** `--no-hierarchy` (verified: `params.hierarchy_enabled=false`,
   `hierarchy_guided_tasks=0`, `guide_ms=0.017`) *saved nothing* and peaked 687 MB — the LevelGrid tables
   (`src/hierarchy.cpp:306,392,396`) are not the peak.

### Thread-scaling fit [E, from the MEASURED points above]
`peak_private ≈ 95 + 104 × n_concurrent` (from 1 and 4 threads: p = 104.1, fixed = 94.7 MB). The 8-thread
prediction would be 928 MB but measurement gives 634 → **effective concurrency 5.2 of 8**, because tasks are
staggered and do not all peak together. Same fit on WS: p = 77.3, fixed = 77.8, effective 4.5.

## 4. Bytes per element — MEASURED with a standalone sizeof probe

`bench/notes/sizeof_probe.cpp` compiles against `include/` only (no build tree, no link to the router), built
with the project's own compiler `C:/Users/Darsh Gupta/gcc/bin/c++.exe`.

| type | B | type | B | type | B | type | B |
|---|---|---|---|---|---|---|---|
| `SparseNode` | 24 | **`SparseRejectedProbe`** | **96** | `CandidateRoute` | 568 | `ImpactScore` | 272 |
| **`SparseEdge`** | **56** | `FrontierBlockerStat` | 104 | `BranchResult` (holds `Board`) | 1328 | `Via` | 80 |
| `TraceSeg` | 56 | `ConnectionTask` | 120 | `MultiPlyBeamNode` | 1360 | `NetInfo` | 368 |
| `vector<T>` (empty) | 24 | `map<LayerId,int>` (empty) | 48 | `RipupMove` | 216 | `Terminal` | 136 |

Measured graph-build size from `stage_timings` on `run-ep2`: `gb_nodes_total=506322`,
`gb_edges_total=31245615`, **`gb_calls=1097`** → **461 nodes / 28 482 edges per build** (~62 edges/node,
consistent with `k_nearest=64`).

## 5. Breakdown of the 663 MB — split by confidence

MEASURED totals: 95 MB fixed floor (1-thread), ~104 MB per concurrently-peaking worker, effective
concurrency ~5 at 8 threads. The *internal* split of the 104 MB is where measurement stops.

| Subsystem | MB | Basis |
|---|---|---|
| Process floor (21 MB image, import, `fixed_traces`/`fixed_vias` copies `src/engine.cpp:420-421`, 1907 `NetInfo`, task/corridor bookkeeping) | **~95** | **[M]** 1-thread floor |
| Per-worker graph build: `adj_` 461 vecs + 28 482 × 56 B ≈ 1.6 MB, ×1.5–2 slack ≈ 2.4–3.2 MB; `blocker_memo` ≤28 482 × 96 B ≈ 2.7 MB (`src/sparse_graph.cpp:533-535`); `obstacles` ~3400 × 176 B + `desc` heap ≈ 0.8 MB (`:416-417`); `ObstacleIndex` 140×70 vecs ≈ 0.24 MB (`:173`) | **~15** | **[E]** measured counts × measured sizeof |
| ✗ **Unattributed per-worker transient** (the remainder) — allocator high-water inside the build (probe ledger `rej_per_node` `:801,953-957`, `bases`/`node_of` maps `:597,749`, A* scratch, fragmentation) | **~85** | **[E]** by subtraction; **not locatable without instrumentation** |
| Portfolio clones: `kPerPortfolioAltBytes`=8 MB declared (`include/router/portfolio.h:58`) but K 3→1 measured −56 MB at ~5 live tasks × 2 clones ≈ **5.6 MB/clone** | **~56 total** | **[M]** route_k ablation |
| Committed copper grows over 14 epochs → per-build scratch grows | unknown | **[E]** mechanism; 634 (2 ep) vs 663 (14 ep) |

Arithmetic: 95 + 5 × 104 = **615 MB** predicted vs **634 MB** measured at 8T (+3 %); at 14 epochs the same
model with a slightly larger per-build term gives **663 MB**. The 400 MB budget appears nowhere in this sum.

## 6. Ranked fixes (MB saved ÷ risk)

Everything marked **pure** leaves routing output byte-identical; anything else trips the exactness gate
(`gb_edges_total` + aligned/knn/via split + board hash) and must be re-baselined on ESC with an
**untruncated** run.

| # | Change | Site | Saves | Behaviour | Slowdown |
|---|---|---|---|---|---|
| 1 | **Make the budget per-thread**: `batch_width = memory_budget_bytes / (per_task_bytes × threads_effective)`, likewise for `route_k`/`beam` | `src/maturity.cpp:217-279` | 400 MB/8T → batch 3 → **407 MB** predicted (from 663) — *nearly* compliant; 300 MB/8T or #2–#5 clears it | **SEMANTIC** — changes which tasks share an epoch | ~0 wall, more epochs/connection |
| 2 | **Destroy the failed graph before the last-resort rebuild** — `graph = SparseRoutingGraph{};` before `build_graph_with(nullptr,0,lr)` so the old adjacency is not alive alongside the new | `src/parallel.cpp:1146-1151` | ~3–10 MB/worker, **~25–50 total [E]** (a last-resort graph at 2048 bases × K=64 has ~131 k edges × 56 B ≈ 7 MB payload, ×1.5–2 slack) | **pure** — resulting graph identical | 0 |
| 3 | **Reduce portfolio clone cost** (share `adj_` via penalty overlay instead of a full copy per alternative) | `src/sparse_graph.cpp:344-356`, `:762` | **~56 total [M]** at K=3/8T (k1r ablation 634.0 → 577.9) | **pure** for the graph; verify A* tie-break | 0–5 % |
| 4 | **Bound `blocker_memo`** — `reserve()` to the expected entry count and cap it; queried by key only, never iterated (build comment `src/sparse_graph.cpp:814-827`) | `src/sparse_graph.cpp:533-535` | ~2–3 MB/worker, **~15 total [E]** | **pure** (eviction only replays the same probe) | +probe work if too tight |
| 5 | **CSR the sparse-graph obstacle buckets** — `cells.assign(nx*ny,{})` creates 9 800 `std::vector` objects per build; use the `head`/`next` int arrays proven in `src/hierarchy.cpp:122-123` | `src/sparse_graph.cpp:160-193` | ~0.25 MB/worker **[E]**, removes 9 800 mallocs/build | **pure** (order-independent OR) | faster |
| 6 | **Store probe evidence only for expanded nodes** — `rej_per_node[from].push_back` copies every rejected probe (≤3/edge, 96 B) for all 28 482 edges | `src/sparse_graph.cpp:801,953-957` | Part of the ~85 MB unattributed; **needs a counter first [E]** | Changes `frontier_blockers` JSON only | 0 |
| 7 | Stop copying `Board` into every `BranchResult` (`include/router/recovery.h:245+`, `src/recovery.cpp:1161`, `kMaxStoredMultiplyNodes=32`) | recovery | ~24–32 MB **[E]**, **only when recovery engages** (it never did in the benchmark) | Diagnostic-only fields | 0 |

Order matters: **#1 is the only lever that reaches the required magnitude**, and it is semantic.
#2–#5 are cheap, exact, and worth **96–121 MB** together — necessary but not sufficient.

## 7. Verdict

**"400 MB budget == 400 MB RSS" is NOT reachable by allocation hygiene alone.** Measured peak is
`95 MB + ~104 MB per concurrently-peaking worker`, and the budget never divides by the thread count
(`threads_effective` is stored at `src/maturity.cpp:331` and printed at `:374`, never used in a bound), so
8 threads spend ~5 × 104 MB against a 400 MB per-process allowance.

Neither lever alone gets under 400. Hygiene items #2–#5 sum to **96–121 MB**; applied alone at 8T they land
663 − (96…121) ≈ **542–567 MB** — real, but not compliant. The semantic change **#1 (budget per-thread)** at
400 MB/8T caps the batch at ~3 workers, predicted **95 + 3×104 ≈ 407 MB**: a 40 % cut, still marginally over
because the 95 MB process floor is below the budget's granularity. **Combined**, hygiene shrinks the
per-worker term from 104 to ~80–85 MB and #1 caps concurrency at 3: **95 + 3×80…85 ≈ 335–350 MB**. That is
the only combination the measurements support for clearing 400 MB.

The cost of #1 is throughput, and it is unmeasured here: graph construction is ~70 % of CPU
(`gb_edges_ms` dominates every run), and a smaller batch means more epochs — hence more graph builds — for
the same connection count. If the batch must stay wide for throughput, the requirement should be restated as
a **per-worker** budget (`95 + n_threads × cap < total`), which is what the current architecture can
actually honour without touching routing behaviour.

## 8. What I could not determine without a rebuild

The ~85 MB per-worker transient is a **residual, not an identified site**. To locate it: (a) a per-thread
peak-allocator counter (wrap `operator new`/`delete` with a thread-local high-water mark), reported per epoch
in `stage_timings` — separates "one big allocation" from "many small ones plus slack"; (b) RSS sampled
**inside** `build_multi` at the ticks already instrumented at `src/sparse_graph.cpp:383,740,808,1355`;
(c) `SparseRoutingGraph::stats_` (`include/router/sparse_graph.h:217-221`) extended with
`nodes_.capacity()`, `adj_.capacity()`, probe count. Run at `--threads 1` first so per-task peaks are not
masked by concurrency.

## 9. Test state at time of writing (this analysis changes no code)

`ctest --test-dir build --parallel 4 -LE campaign` — the green gate named by `README.md:30` —
**33/33 passed, exit 0, 956 s** on the tree as of commit `ab80459`. Two pre-existing caveats:
`test_corpus_complete` **fails by design** (`CMakeLists.txt:86-89` calls it "the open work, red until every
board routes fully"; `README.md:489` lists it as **FAIL (the work list)**) and is excluded from that gate by
its `campaign` label; `test_cli` is **flaky under parallel contention** — failed at `-j 4` once, then passed
three times (41 s, 34.7 s standalone; 54.9 s at `-j 4`), and no check in it is memory-related.

Line numbers re-resolved against `ab80459`; only the `parallel.cpp` citations moved (1133→1146).
