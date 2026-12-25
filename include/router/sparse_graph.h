// Copperline: sparse routing graph.
//
// The principal routing representation is vector geometry, NOT a uniform
// raster. Per connection task we build a small visibility-style graph whose
// nodes are the task endpoints plus clearance-expanded obstacle corners on
// each layer, connected by direct line-of-sight edges at arbitrary angles
// (Euclidean length) with Manhattan straight / single-elbow fallbacks whose
// centerlines keep full electrical clearance. Layer changes are via edges
// gated on via legality. Hard electrical legality is structural: illegal
// edges are never built, so A* cannot choose them no matter the costs.
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "router/board.h"
#include "router/rules.h"

namespace copperline {

// Issue #4: configurable sparse-graph search budgets. The hard caps that
// used to live in build_multi (384 bases culled by proximity to the direct
// src->dst segments, 16 nearest neighbours per node) are now explicit
// parameters so maturity level / route tasks can spend more on dense boards
// while the defaults keep easy boards fast (bit-identical behaviour).
//   max_bases  - cap on candidate base points after dedup (0 = uncapped:
//                keep every base; src + all dsts always survive).
//   k_nearest  - K nearest neighbours tried per node per layer (<=0 =
//                uncapped: try every same-layer node; aligned pairs are
//                always tried regardless).
// Genuinely expanded scale beyond the ordinary budget: the widest finite
// base set we will ever build. A true "uncapped" base set makes the K-NN
// edge pass O(bases^2); on a large board (thousands of pads/traces) that
// turns a single failing task into minutes of CPU, so the last-resort /
// CLOSURE scale is bounded here instead of being unlimited.
inline constexpr std::size_t kLastResortMaxBases = 2048;
// The EPOCH escalation ceiling (kGraphK[3]); see kLastResortRebuildK below for
// the shape an individual unreachable-fallback rebuild actually uses.
inline constexpr int kLastResortKNearest = 64;

// The per-task unreachable fallback REBUILDS the graph, so its shape is paid
// once per failing task per attempt and must be priced in memory and wall
// clock, not just connectivity. Measured on the 33 connections drone-arm main
// leaves unresolved (same tasks, same board, graph + A* end to end):
//
//     shape     solved   total_ms  ms/solved
//     2048/16    29/33     99.4s      3429
//     2048/24    29/33    123.5s      4258
//     2048/32    29/33    152.1s      5246
//     2048/40    29/33    185.4s      6394
//     2048/64    29/33    287.3s      9907
//
// Past k=16 the rebuild buys NOTHING and costs linearly. max_bases is the axis
// that reconnects; k beyond the percolation floor only enlarges the edge set.
// On the dev board (8 layers, 0.5mm-pitch BGA) the same comparison is starker:
// 2048/16 builds 717k edges in 6.3s for 80 MB, while 2048/64 builds 2.28M
// edges in 11.6-23s for 287-339 MB -- and an escape wave fans several of those
// out to 8 workers simultaneously.
inline constexpr int kLastResortRebuildK = 16;

// Issue #35: minimum k_nearest for a CONNECTED exact graph on a real board.
//
// The sparse graph is a random geometric graph over the base set, so its
// connectivity is governed by the mean degree -- which is what k_nearest sets.
// Measured on the 33 connections drone-arm main leaves unresolved (pristine
// board, so no congestion involved), graph + A* end to end, solve count out of
// 33 versus budget:
//
//     128/8    2      128/16   6      128/32  13      128/64  22
//      64/64  17      384/16  12      512/16  14      512/24  16
//    1024/16  21     1024/32  25     2048/16  29     2048/64  29
//
// Two facts drive this table, and they point in OPPOSITE directions:
//
//  A. At a SMALL base count, k must be a large FRACTION of the base count.
//     128 bases is ~11mm mean spacing on a 140x100mm board, so the 16 nearest
//     neighbours of a node only reach a few cells and the graph shatters: A*
//     dies after 3-56 expansions because its source component holds 3-11 nodes
//     out of ~400 while the largest holds 185-291. The recorded
//     `frontier_gap_mm` for those tasks reproduces at {128,8} almost exactly
//     (net 50: recorded 65.675 mm versus 63.375 mm measured). k=8 sits at the
//     2-D percolation threshold. Raising k here costs LINEARLY and reconnects:
//     128/8 -> 128/64 takes 2 to 22 of 33.
//
//  B. At a LARGE base count, k=16 is already enough and MORE K BUYS NOTHING.
//     2048 bases is ~1.7mm spacing, so 16 neighbours already span the board's
//     congestion features. Measured at 2048 bases with the solve count held at
//     29/33 for every k tried -- k=16 99.4s, k=24 123.5s, k=32 152.1s,
//     k=40 185.4s, k=64 287.3s -- i.e. past k=16 the extra edges are pure cost.
//     On the dev board (8 layers, 0.5mm-pitch BGA) the same comparison is
//     starker: 2048/16 builds 717k edges in 6.3s for 80 MB while 2048/64
//     builds 2.28M edges in 11.6-23s for 287-339 MB, and an escape wave fans
//     several of those out to 8 workers simultaneously.
//
// So the floor is a FUNCTION of the base count, not a constant. A flat floor of
// 32 (an earlier fix here) repaired (A) but then made every wide build pay 2-3x
// for edges that changed no outcome -- and worse, it OVERRODE the epoch budget
// on the dev board, whose policy asks for 512/24: the floor raised that to
// 512/32, tripling epoch wall time (2.5s -> 7.3s) and costing 63 routed tasks
// in a 600s run, because on that board escape consumes half the clock and the
// epochs only get what is left.
//
// The floor therefore only intervenes where the graph genuinely SHATTERS, which
// the measurements put at or below ~512 bases: 128/16 solves 6 of 33 and 128/32
// solves 13; 384/16 solves 12 and 384/32 solves 17; 512/16 solves only 14. At
// 2048 bases k=16 already solves 29 and every larger k is pure cost.
//
// The floor must NOT be removed even though a lower k is cheaper per build.
// Measured on the dev board at 400MB, where the whole difference is rebuilt:
// with the floor (512 builds at k=32) the run routed 122 of 754 tasks; with the
// floor dropped so the same builds ran at the budgeted k=24 it routed 39. The
// report shows why: task_calls fell 5 -> 1 and graph builds per task call rose
// 794 -> 2779, i.e. a less-connected graph misses more, and every miss pays a
// full last-resort REBUILD. Per-build cost is the wrong objective; builds
// avoided is the right one.
inline constexpr std::size_t kPercolationSmallBases = 512;
inline constexpr int kPercolationKSmall = 32;
inline constexpr int kPercolationKWide = 16;

constexpr int graph_percolation_k(std::size_t max_bases) {
    return max_bases <= kPercolationSmallBases ? kPercolationKSmall : kPercolationKWide;
}

struct SparseGraphBudget {
    std::size_t max_bases = 384;
    int k_nearest = 16;
    // Wall-clock ceiling for ONE graph build. Issue #34: the via-edge pass is
    // O(bases x layer-pairs) and each pair runs a full ViaBundlePlanner::plan
    // (which scans board copper per barrel), so a single build could consume
    // tens of seconds on a dense board and blow straight through --timeout.
    // Measured on microarch (10 s budget, 4 threads): gb_via_ms 18470 of a
    // 29.3 s overrun. A build that checks this stops adding via edges once the
    // ceiling passes; the partial graph is still legal, just less connected.
    std::chrono::steady_clock::time_point deadline =
        std::chrono::steady_clock::time_point::max();
    // Octilinear output: refuse the direct arbitrary-angle line-of-sight edge
    // (Issue #2/#3) so a diagonal pair is served only by the two L-elbow
    // orders, whose legs are axis-aligned. A* then yields 0/45/90 copper by
    // construction instead of an arbitrary chord. Off by default; carries
    // through defaults()/last_resort()/minimal() only when copied.
    bool octilinear = false;
    static SparseGraphBudget defaults() { return SparseGraphBudget{}; }
    // Genuinely expanded last-resort scale: wide base set, percolation-floor K.
    // Consumed by the unreachable fallback in route_candidate_task /
    // build_portfolio before a task is declared unreachable.
    static SparseGraphBudget last_resort() {
        SparseGraphBudget b;
        b.max_bases = kLastResortMaxBases;
        b.k_nearest = kLastResortRebuildK;
        return b;
    }
    // Smallest useful graph: about one base per corridor node the search
    // actually expands before it gives up. Used when the wall clock, not the
    // board, is the binding constraint.
    static SparseGraphBudget minimal() {
        SparseGraphBudget b;
        b.max_bases = 64;
        b.k_nearest = 6;
        return b;
    }
    // True when a graph at this shape is already the widest base set we build,
    // so rebuilding it at last_resort() scale cannot add anything. Keyed on the
    // REBUILD K (not the epoch escalation ceiling) so a 2048/16 request still
    // counts as last-resort and does not trigger a redundant second build.
    bool is_last_resort() const {
        return max_bases >= kLastResortMaxBases && k_nearest >= kLastResortRebuildK;
    }
};

inline constexpr std::size_t kDefaultMaxBases = 384;
inline constexpr int kDefaultKNearest = 16;

struct SparseNode {
    Point p{};
    LayerId layer = 0;
    int base = -1;  // shared geometric point across layer copies
};

struct SparseEdge {
    int to = -1;
    Coord len_nm = 0;
    int dir1 = 4;   // 0:+x 1:+y 2:-x 3:-y 4:none
    int dir2 = -1;  // second leg direction, -1 when straight
    Point elbow{};  // valid when dir2 >= 0
    bool is_via = false;
    Coord penalty_nm = 0;  // reservations/congestion hook (phase 3); 0 in phase 1
};

struct GraphStats {
    int node_count = 0;
    int edge_count = 0;
    int obstacle_count = 0;
};

// Issue #21: bounded summary of rejected frontier transitions. Aggregated
// per (blocker net, kind, layer) with a deterministic order; memory is
// bounded by top-N truncation (kMaxFrontierStats).
struct GraphFrontierStat {
    NetId blocker_net = -1;  // -1 = keepout / bounds (nothing to rip)
    std::string kind;        // "trace" | "pad" | "via" | "keepout" | "bounds"
    std::string desc;        // "trace:net=X" | "pad:net=..." | "keepout:..." | ...
    LayerId layer = 0;       // query layer the rejection happened on
    Point pos{};             // representative rejection position (first hit)
    int count = 0;           // number of rejected transitions attributed here
};

inline constexpr int kMaxFrontierStats = 8;

// Issue #23: per-transition rejection metadata carried from sparse-graph
// construction. The builder knows exactly which obstacle killed each
// candidate edge, but global construction-time aggregation biases
// dependency/rip-up ranking toward copper in regions A* never reaches.
// So each rejected candidate transition is stored on its source node and
// only accumulated when A* actually expands that node (see
// AStarResult::frontier_stats). One entry per rejected probe; memory is
// bounded by the probe count (nodes * rejected-degree, small: bases are
// capped) and every aggregation truncates to kMaxFrontierStats.
struct SparseRejectedProbe {
    NetId blocker_net = -1;  // -1 = keepout / bounds (nothing to rip)
    std::string kind;        // "trace" | "pad" | "via" | "keepout" | "bounds" | "plane"
    std::string desc;        // "trace:net=X" | "pad:net=..." | "keepout:..." | ...
    LayerId layer = 0;       // query layer the rejection happened on
    Point pos{};             // representative rejection position for this probe
};

struct SparseTarget {
    Point p{};
    LayerId layer = 0;
};

class SparseRoutingGraph {
  public:
    const std::vector<SparseNode>& nodes() const { return nodes_; }
    const std::vector<SparseEdge>& edges(int node) const { return adj_[node]; }
    // Issue #23: rejected candidate transitions out of `node`, one entry per
    // probe (parallel to edges()). Only meaningful aggregated over the nodes
    // A* actually expanded; never aggregate globally for attribution.
    const std::vector<SparseRejectedProbe>& rejected(int node) const { return rejected_[node]; }
    const GraphStats& stats() const { return stats_; }
    // Issue #21 legacy: construction-wide aggregation over ALL candidate
    // probes (reachable or not). Diagnostics only; blocker attribution must
    // use AStarResult::frontier_stats (A*-frontier-only). Computed on demand:
    // production never reads it, so the hot build path no longer pays to
    // aggregate every probe (string-carrying) on every graph.
    std::vector<GraphFrontierStat> frontier_stats() const;
    // Issue #23: aggregate per-node probes over an expanded set only.
    // `expanded` is per-node (nonzero = A* expanded the source node).
    // Deterministic, bounded to kMaxFrontierStats.
    std::vector<GraphFrontierStat> frontier_stats_for_expanded(
        const std::vector<char>& expanded) const;
    // Shared bounded aggregation: (count desc, net, kind, layer, desc).
    // Representative position is the min (x, y) hit per key, so the result
    // is independent of visit/expansion order. Integer-nm throughout.
    static std::vector<GraphFrontierStat> aggregate_probes(
        const std::vector<SparseRejectedProbe>& probes);
    // Same bounded aggregation over per-node probe sets directly (avoids a
    // full copy of every probe). Identical result: per-key counts and the
    // min-(x, y) representative are order-independent.
    static std::vector<GraphFrontierStat> aggregate_probe_sets(
        const std::vector<std::vector<SparseRejectedProbe>>& sets);

    // Builds the graph for one point-to-point task against the CURRENT
    // committed board state (pre-routed + already-routed copper).
    // exempt_net: coupled pair sibling treated as own-net (gap-governed at
    // materialization, not voltage-governed here). -1 disables the exemption.
    static SparseRoutingGraph build(const Board& committed, const RuleResolver& resolver,
                                    NetId net, Point src, Point dst, LayerId src_layer,
                                    LayerId dst_layer, Coord route_width_nm,
                                    const ElectricalContext& ctx,
                                    const SparseGraphBudget& budget = SparseGraphBudget{},
                                    NetId exempt_net = -1);
    // Issue #4: multi-target build. src is the unconnected terminal; dsts
    // are legal contact points on committed same-net copper (+/- the
    // representative pad). A* succeeds when ANY dst node is reached, which
    // is what lets later terminals T-junction mid-copper.
    // Issue #10: optional corridor clip. When clip_path is non-null, base
    // points farther than clip_half_width_nm (Manhattan) from the polyline
    // are dropped before node creation, except src and every dst (always
    // kept). The clipped graph is a strict subset of the full legal graph,
    // so callers retry unclipped on failure and legality is unchanged.
    static SparseRoutingGraph build_multi(const Board& committed, const RuleResolver& resolver,
                                          NetId net, Point src, LayerId src_layer,
                                          const std::vector<SparseTarget>& dsts,
                                          Coord route_width_nm, const ElectricalContext& ctx,
                                          const std::vector<Point>* clip_path = nullptr,
                                          Coord clip_half_width_nm = 0,
                                          const SparseGraphBudget& budget = SparseGraphBudget{},
                                          NetId exempt_net = -1);

    int src_node() const { return src_node_; }
    int dst_node() const { return dst_node_; }
    const std::vector<int>& dst_nodes() const { return dst_nodes_; }

    // Adds soft planning costs to edges (congestion/reservations, Prompt 3).
    // Hard legality is untouched: this only biases A* ordering.
    void add_penalties(const std::function<Coord(const SparseNode&, const SparseEdge&)>& fn);

    // Shallow geometry clone for search-variant exploration: copies nodes,
    // edges, endpoints and stats but NOT the per-node rejected-probe ledger
    // (attribution-only, and potentially very large: one string-carrying
    // probe per rejected candidate leg). The portfolio holds one graph per
    // alternative, so cloning geometry instead of the full graph removes the
    // dominant copy cost. A* still behaves identically; only failure-frontier
    // attribution over a clone is empty (never consumed on that path).
    SparseRoutingGraph clone_for_search() const;

  private:
    std::vector<SparseNode> nodes_;
    std::vector<std::vector<SparseEdge>> adj_;
    std::vector<std::vector<SparseRejectedProbe>> rejected_;
    GraphStats stats_;
    int src_node_ = -1;
    int dst_node_ = -1;
    std::vector<int> dst_nodes_;
};

// Diagnostics: cumulative per-section wall time inside
// SparseRoutingGraph::build_multi (process-wide, summed across threads), plus
// the build call count. For --time-stages profiling only; never affects
// routing. Reset before a measured run.
struct SparseBuildPhases {
    std::int64_t obstacles_ns = 0;
    std::int64_t bases_ns = 0;
    std::int64_t nodes_ns = 0;
    std::int64_t edges_ns = 0;
    std::int64_t via_ns = 0;
    std::int64_t finalize_ns = 0;
    std::int64_t calls = 0;
    std::int64_t nodes_total = 0;    // summed node_count across builds
    std::int64_t edges_total = 0;    // summed edge_count across builds
    std::int64_t aligned_edges = 0;  // edges from the aligned-pair pass
    std::int64_t knn_edges = 0;      // edges from the K-nearest pass
    std::int64_t via_edges = 0;      // edges from via bundles
};
SparseBuildPhases sparse_graph_build_phases();
void sparse_graph_build_phases_reset();

int direction_of(Point from, Point to);  // 0:+x 1:+y 2:-x 3:-y 4:same

}  // namespace copperline
