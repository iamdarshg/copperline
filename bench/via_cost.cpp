// bench/via_cost.cpp -- READ-ONLY probe: where does a single production-budget
// SparseRoutingGraph::build spend its via phase, and what does shrinking the
// budget do to nodes / edges / A* behaviour?
//
// Answers three questions:
//   (1) How many ViaBundlePlanner::plan_with_style calls happen in one build,
//       what is the mean/max time per plan, and is the planning memoised per
//       (base point, layer pair) inside one build?
//   (2) On the SAME task, what do (max_bases,k_nearest) = 384/16, 128/16,
//       64/6 cost in nodes AND edges, and does A* still find a path?
//   (3) Does anything inside build_multi depend on the A* expansion budget?
//
// Nothing here touches src/ or include/. Every measurement comes from the
// public API plus the build_multi phase counters.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <exception>
#include <map>
#include <string>
#include <tuple>
#include <vector>

#include "router/astar.h"
#include "router/board.h"
#include "router/route_tree.h"
#include "router/rules.h"
#include "router/simplify.h"
#include "router/sparse_graph.h"
#include "router/via_bundle.h"

using namespace copperline;
using clk = std::chrono::steady_clock;

static double ms_since(clk::time_point t) {
    return std::chrono::duration<double, std::milli>(clk::now() - t).count();
}

// ---------------------------------------------------------------------------
// Phase counters (identical accessor set to bench/build_cost.cpp)
// ---------------------------------------------------------------------------
struct Phases {
    std::int64_t obstacles = 0, bases = 0, nodes = 0, edges = 0, via = 0, finalize = 0;
    std::int64_t calls = 0, nodes_total = 0, edges_total = 0;
    std::int64_t aligned = 0, knn = 0, via_edges = 0;
};

static Phases snap() {
    const SparseBuildPhases& p = sparse_graph_build_phases();
    Phases r;
    r.obstacles = p.obstacles_ns;
    r.bases = p.bases_ns;
    r.nodes = p.nodes_ns;
    r.edges = p.edges_ns;
    r.via = p.via_ns;
    r.finalize = p.finalize_ns;
    r.calls = static_cast<std::int64_t>(p.calls);
    r.nodes_total = p.nodes_total;
    r.edges_total = p.edges_total;
    r.aligned = p.aligned_edges;
    r.knn = p.knn_edges;
    r.via_edges = p.via_edges;
    return r;
}

static Phases sub(const Phases& b, const Phases& a) {
    Phases r;
    r.obstacles = b.obstacles - a.obstacles;
    r.bases = b.bases - a.bases;
    r.nodes = b.nodes - a.nodes;
    r.edges = b.edges - a.edges;
    r.via = b.via - a.via;
    r.finalize = b.finalize - a.finalize;
    r.calls = b.calls - a.calls;
    r.nodes_total = b.nodes_total - a.nodes_total;
    r.edges_total = b.edges_total - a.edges_total;
    r.aligned = b.aligned - a.aligned;
    r.knn = b.knn - a.knn;
    r.via_edges = b.via_edges - a.via_edges;
    return r;
}

static double ms(std::int64_t ns) { return static_cast<double>(ns) / 1.0e6; }

// ---------------------------------------------------------------------------
// Task resolution, mirroring src/parallel.cpp:904-949 (non-pair branch)
// ---------------------------------------------------------------------------
struct TaskSpec {
    std::string label;
    NetId net = -1;
    Point src{};
    LayerId src_layer = 0;
    std::vector<SparseTarget> dsts;
    Coord width_nm = 0;
    bool plane_target = false;
    Coord span_nm = 0;
};

static std::vector<TaskSpec> make_tasks(const Board& board, const RuleResolver& resolver) {
    std::vector<TaskSpec> all;
    for (const auto& n : board.nets) {
        if (n.terminals.empty()) continue;
        RouteTree tree = build_route_tree(board, n.id);
        for (const auto& task : tree.tasks) {
            TaskSpec s;
            s.net = task.net;
            s.src = task_src_point(board, task);
            s.src_layer = task_src_layer(board, task);
            if (task.has_copper_target) {
                std::vector<TermId> target_comp;
                for (const auto& grp : net_terminal_components(board, task.net)) {
                    if (std::find(grp.begin(), grp.end(), task.b) != grp.end()) {
                        target_comp = grp;
                        break;
                    }
                }
                if (target_comp.empty()) target_comp = {task.b};
                const std::vector<CopperTarget> contacts =
                    copper_contacts_for(board, task.net, task.a, target_comp, 8);
                for (const auto& ct : contacts) s.dsts.push_back({ct.p, ct.layer});
                if (s.dsts.empty()) {
                    if (const Terminal* tb = board.find_terminal(task.b))
                        s.dsts.push_back({tb->pos, tb->layer});
                }
            } else {
                if (const Terminal* tb = board.find_terminal(task.b))
                    s.dsts.push_back({tb->pos, tb->layer});
            }
            if (task.has_plane_target) {
                int pid = -1, island = 0;
                Point entry{};
                LayerId elayer = task.plane_layer;
                if (nearest_plane_target(board, task.net, s.src, s.src_layer, pid, entry,
                                         elayer, island)) {
                    s.dsts.clear();
                    s.dsts.push_back({entry, elayer});
                    s.plane_target = true;
                }
            }
            if (s.dsts.empty()) continue;
            for (const auto& d : s.dsts) s.span_nm = std::max(s.span_nm, manhattan(s.src, d.p));
            const TraceRule rule = resolver.traceRule(s.net, s.src_layer, kAnyRegion);
            s.width_nm =
                rule.pref_width_nm > 0 ? rule.pref_width_nm : board.defaults.trace_width_nm;
            const NetInfo* ni = board.find_net(s.net);
            s.label = std::string(ni ? ni->name : "?") + (s.plane_target ? "->plane" : "->pad");
            all.push_back(std::move(s));
        }
    }
    std::sort(all.begin(), all.end(), [](const TaskSpec& a, const TaskSpec& b) {
        if (a.span_nm != b.span_nm) return a.span_nm > b.span_nm;
        if (a.net != b.net) return a.net < b.net;
        return a.src < b.src;
    });
    return all;
}

// ---------------------------------------------------------------------------
// Via-phase replica
//
// build_multi's via loop (src/sparse_graph.cpp:1341-1363) walks `node_of`, i.e.
// one entry per BASE point (ascending base index), and for each entry walks all
// ORDERED pairs of that base's layer copies (copies is a std::map<LayerId,int>,
// so ascending LayerId). Every pair goes through bundle_for, which memoises on
// (p.x, p.y, min(a,b), max(a,b)). The graph hands us exactly what we need to
// replay it: SparseNode carries `base` and `layer`.
//
// So the replica below is not an approximation of the via phase -- it is the
// same loop over the same points, calling the same planner with the same
// filtered board slice, the same style list and the same shared ClearanceCache.
// We compare its measured total against the graph's own via_ns to prove it.
// ---------------------------------------------------------------------------
struct ViaReplica {
    std::size_t plan_calls = 0;      // ViaBundlePlanner::plan_with_style invocations
    std::size_t memo_entries = 0;    // distinct (point, layer pair) keys
    std::size_t memo_hits = 0;       // bundle_for lookups served from the memo
    std::size_t style_attempts = 0;  // total (style,point,pair) planner attempts
    std::size_t pairs_walked = 0;    // ordered layer-copy pairs visited
    std::size_t feasible = 0;        // pairs that produced a via edge
    double total_ms = 0;             // wall time of the whole via loop
    double plan_ms = 0;              // wall time inside plan_with_style only
    double plan_mean_us = 0;
    double plan_max_us = 0;
    double plan_min_us = 1e18;
    double slice_ms = 0;             // via_board construction
    double styles_ms = 0;            // style list computation
    std::size_t vias_per_base_max = 0;
};

// Corridor exactly as build_multi computes it (src/sparse_graph.cpp:605-613).
static Rect task_corridor(const TaskSpec& t) {
    Coord span = 0;
    Rect corridor{t.src.x, t.src.y, t.src.x, t.src.y};
    for (const auto& d : t.dsts) {
        span = std::max(span, manhattan(t.src, d.p));
        corridor = {std::min(corridor.x1, d.p.x), std::min(corridor.y1, d.p.y),
                    std::max(corridor.x2, d.p.x), std::max(corridor.y2, d.p.y)};
    }
    const Coord margin = std::max(mm_to_nm(6.0), span / 2);
    return corridor.expanded(margin);
}

static Coord max_clear_for(const Board& board, const RuleResolver& resolver, NetId net,
                           const ElectricalContext& ctx) {
    Coord m = 0;
    std::string cs;
    for (const auto& o : board.nets) {
        if (o.id == net) continue;
        m = std::max(m, resolver.requiredClearance(net, o.id, 0, ctx, &cs));
    }
    return m;
}

static ViaReplica replay_via_phase(const Board& board, const RuleResolver& resolver,
                                   const TaskSpec& t, const SparseRoutingGraph& g,
                                   const ElectricalContext& ctx, bool verbose) {
    ViaReplica vr;
    const NetInfo* task_net = board.find_net(t.net);

    // --- via_board slice (src/sparse_graph.cpp:1236-1285) -------------------
    const clk::time_point t_slice = clk::now();
    Coord max_via_outer = 0, max_via_extent = 0;
    if (task_net != nullptr) {
        for (const auto& s : resolver.via_styles()) {
            if (s.outer_nm <= 0) continue;
            ElectricalContext c2 = ctx;
            int need = resolver.current().vias_required(s, *task_net, board.defaults, c2);
            if (need < 1) need = 1;
            const Coord pitch = s.outer_nm + mm_to_nm(0.15);
            const Coord ext = (static_cast<Coord>(need) - 1) * pitch / 2 + s.outer_nm;
            max_via_outer = std::max(max_via_outer, s.outer_nm);
            max_via_extent = std::max(max_via_extent, ext);
        }
    }
    const Coord max_clear = max_clear_for(board, resolver, t.net, ctx);
    const Coord via_reach =
        max_clear + t.width_nm + 2 * max_via_extent + max_via_outer + mm_to_nm(0.5);
    const Rect corridor = task_corridor(t);

    Board via_board;
    const Board* via_scan = &board;
    std::size_t slice_terms = 0, slice_traces = 0, slice_vias = 0, slice_planes = 0;
    if (max_via_extent > 0) {
        const Rect box = corridor.expanded(via_reach);
        auto keep_rect = [&](const Rect& r) { return r.intersects(box); };
        via_board.width_nm = board.width_nm;
        via_board.height_nm = board.height_nm;
        via_board.layers = board.layers;
        via_board.nets = board.nets;
        via_board.defaults = board.defaults;
        via_board.source_format = board.source_format;
        via_board.source_file = board.source_file;
        for (const auto& k : board.keepouts)
            if (keep_rect(k.rect)) via_board.keepouts.push_back(k);
        for (const auto& tm : board.terminals)
            if (keep_rect(tm.pad_rect())) via_board.terminals.push_back(tm);
        for (const auto& tr : board.traces)
            if (keep_rect(tr.segment().bounds().expanded(tr.width_nm / 2)))
                via_board.traces.push_back(tr);
        for (const auto& v : board.vias)
            if (keep_rect(Rect::from_center_size(v.pos, v.outer_d_nm, v.outer_d_nm)))
                via_board.vias.push_back(v);
        for (const auto& z : board.planes)
            if (keep_rect(z.bounds())) via_board.planes.push_back(z);
        via_scan = &via_board;
        slice_terms = via_board.terminals.size();
        slice_traces = via_board.traces.size();
        slice_vias = via_board.vias.size();
        slice_planes = via_board.planes.size();
    }
    vr.slice_ms = ms_since(t_slice);

    ClearanceCache shared_cc(board, resolver, ctx, t.net);
    std::map<std::pair<LayerId, LayerId>, std::vector<std::pair<ViaStyle, int>>> style_cache;
    const clk::time_point t_styles = clk::now();
    auto styles_for = [&](LayerId a, LayerId b)
        -> const std::vector<std::pair<ViaStyle, int>>& {
        auto key = std::make_pair(a, b);
        auto it = style_cache.find(key);
        if (it != style_cache.end()) return it->second;
        std::vector<std::pair<ViaStyle, int>> v;
        if (task_net != nullptr) {
            LayerSpan span{a, b};
            for (const auto& style : ViaBundlePlanner::ordered_styles(resolver, t.net, span)) {
                ElectricalContext c2 = ctx;
                int need =
                    resolver.current().vias_required(style, *task_net, board.defaults, c2);
                v.push_back({style, need});
            }
        }
        return style_cache.emplace(key, std::move(v)).first->second;
    };
    vr.styles_ms = ms_since(t_styles);

    // --- replay the exact loop ---------------------------------------------
    std::map<std::tuple<Coord, Coord, LayerId, LayerId>, ViaBundle> via_memo;
    const clk::time_point t_all = clk::now();
    auto bundle_for = [&](Point p, LayerId a, LayerId b) -> const ViaBundle& {
        LayerId lo = std::min(a, b), hi = std::max(a, b);
        auto key = std::make_tuple(p.x, p.y, lo, hi);
        auto it = via_memo.find(key);
        if (it != via_memo.end()) {
            ++vr.memo_hits;
            return it->second;
        }
        ++vr.memo_entries;
        LayerSpan span{a, b};
        const auto& styles = styles_for(a, b);
        ViaBundle fail;
        fail.reason = "no_via_class";
        ViaBundle chosen;
        bool any = false;
        for (const auto& [style, need] : styles) {
            ++vr.style_attempts;
            const clk::time_point tp0 = clk::now();
            ViaBundle bnd = ViaBundlePlanner::plan_with_style(*via_scan, resolver, t.net, p, span,
                                                              style, need, t.width_nm, ctx,
                                                              shared_cc, /*exempt_net=*/-1);
            const double one = std::chrono::duration<double, std::micro>(clk::now() - tp0).count();
            ++vr.plan_calls;
            vr.plan_ms += one / 1000.0;
            vr.plan_mean_us += one;
            vr.plan_max_us = std::max(vr.plan_max_us, one);
            vr.plan_min_us = std::min(vr.plan_min_us, one);
            any = true;
            if (bnd.feasible) {
                chosen = std::move(bnd);
                break;
            }
            fail = std::move(bnd);
        }
        if (!any) {
            fail.reason = "no_via_class";
            fail.count = 0;
            chosen = fail;
        } else if (!chosen.feasible) {
            chosen = fail;
        }
        return via_memo.emplace(key, std::move(chosen)).first->second;
    };

    if (!board.layers.empty()) {
        // node_of equivalent: base index -> ascending-layer node ids.
        std::map<int, std::vector<std::pair<LayerId, int>>> node_of;
        for (int i = 0; i < static_cast<int>(g.nodes().size()); ++i)
            node_of[g.nodes()[i].base].emplace_back(g.nodes()[i].layer, i);
        for (auto& kv : node_of) {
            std::sort(kv.second.begin(), kv.second.end());
            const std::size_t copies = kv.second.size();
            vr.vias_per_base_max = std::max(vr.vias_per_base_max, copies);
            for (std::size_t i = 0; i < copies; ++i) {
                for (std::size_t j = 0; j < copies; ++j) {
                    if (i == j) continue;
                    Point p = g.nodes()[kv.second[i].second].p;
                    const ViaBundle& bundle =
                        bundle_for(p, kv.second[i].first, kv.second[j].first);
                    ++vr.pairs_walked;
                    if (bundle.feasible) ++vr.feasible;
                }
            }
        }
    }
    vr.total_ms = ms_since(t_all);
    if (vr.plan_calls > 0) vr.plan_mean_us /= static_cast<double>(vr.plan_calls);
    if (verbose) {
        std::printf("      via slice: terminals=%zu traces=%zu vias=%zu planes=%zu "
                    "(largest poly=%zu) via_reach=%.2fmm corridor=%.1fx%.1fmm | slice=%.1fms "
                    "styles=%.2fms\n",
                    slice_terms, slice_traces, slice_vias, slice_planes,
                    via_board.planes.empty() ? 0 : via_board.planes[0].poly.size(),
                    nm_to_mm(via_reach), nm_to_mm(corridor.width()),
                    nm_to_mm(corridor.height()), vr.slice_ms, vr.styles_ms);
    }
    return vr;
}

// ---------------------------------------------------------------------------
// A* probe: identity layer multipliers are what parallel.cpp uses for nets
// without an impedance target (effective_layer_mult returns `base` unchanged).
// ---------------------------------------------------------------------------
struct AStarProbe {
    bool found = false;
    std::int64_t expansions = 0;
    Coord cost_nm = 0;
    double ms = 0;
    std::string fail_reason;
};

static std::vector<double> identity_mult(const Board& b) {
    LayerId hi = 0;
    for (const auto& l : b.layers) hi = std::max(hi, l.id);
    return std::vector<double>(static_cast<std::size_t>(hi) + 1, 1.0);
}

static AStarProbe run_astar(const SparseRoutingGraph& g, const Board& b) {
    AStarConfig cfg;  // defaults: max_expansions 200000, weight 1.0
    AStarProbe r;
    const clk::time_point t0 = clk::now();
    AStarResult res = astar_route(g, identity_mult(b), cfg);
    r.ms = ms_since(t0);
    r.found = res.found;
    r.expansions = res.expansions;
    r.cost_nm = res.cost_nm;
    r.fail_reason = res.fail_reason;
    return r;
}

// ---------------------------------------------------------------------------
int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: %s <board.kicad_pcb> [task_substring]\n", argv[0]);
        return 2;
    }
    ImportResult imp;
    try {
        imp = import_board_auto(argv[1]);
    } catch (const std::exception& e) {
        std::printf("import failed: %s\n", e.what());
        return 2;
    }
    const Board& board = imp.board;
    std::printf("import warnings: %zu | nets=%zu terms=%zu traces=%zu vias=%zu planes=%zu\n",
                imp.warnings.size(), board.nets.size(), board.terminals.size(),
                board.traces.size(), board.vias.size(), board.planes.size());

    std::vector<RuleResolver> store;
    store.push_back(RuleResolver::defaults_for(board));
    RuleResolver& resolver = store.back();
    resolver.warm_clearance_table();
    ElectricalContext ctx;

    const std::vector<TaskSpec> all = make_tasks(board, resolver);
    std::printf("task pool: %zu tasks\n\n", all.size());

    // -----------------------------------------------------------------------
    // (1) VIA PHASE DECOMPOSITION on one representative task
    // -----------------------------------------------------------------------
    std::printf("########## (1) VIA PHASE: plan calls, per-plan time, memoisation ##########\n");
    {
        // Prefer a mid-size task: an ordinary pad->pad route rather than a
        // plane connection (plane tasks have few layer copies per base).
        std::string want = (argc >= 3) ? argv[2] : std::string("GND->pad");
        std::vector<const TaskSpec*> chosen;
        for (const auto& t : all)
            if (t.label.find(want) != std::string::npos) chosen.push_back(&t);
        if (chosen.empty()) {
            // Fall back to the median-span task so the probe always runs.
            chosen.push_back(&all[all.size() / 2]);
        }
        // A handful of representatives, deterministic spread.
        std::vector<const TaskSpec*> pick;
        const std::size_t want_n = std::min<std::size_t>(4, chosen.size());
        for (std::size_t i = 0; i < want_n; ++i)
            pick.push_back(chosen[(i * chosen.size()) / want_n]);

        const SparseGraphBudget budget = SparseGraphBudget::defaults();
        std::printf("%-34s %6s %6s %8s %8s %7s %7s | %6s %6s %6s %6s %7s %8s %8s %8s\n",
                    "task", "nodes", "edges", "via_ms", "replay", "plans", "memo", "pairs",
                    "styles", "hit%", "feas", "meanus", "maxus", "viaedge");
        double sum_graph_via = 0, sum_replay = 0;
        for (const TaskSpec* t : pick) {
            const Phases b0 = snap();
            const clk::time_point tb = clk::now();
            SparseRoutingGraph g = SparseRoutingGraph::build_multi(
                board, resolver, t->net, t->src, t->src_layer, t->dsts, t->width_nm, ctx,
                nullptr, 0, budget, -1);
            const double build_ms = ms_since(tb);
            const Phases d = sub(snap(), b0);
            const ViaReplica vr = replay_via_phase(board, resolver, *t, g, ctx, true);
            sum_graph_via += ms(d.via);
            sum_replay += vr.total_ms;
            const double hit_pct = (vr.memo_entries + vr.memo_hits) > 0
                                       ? 100.0 * static_cast<double>(vr.memo_hits) /
                                             static_cast<double>(vr.memo_entries + vr.memo_hits)
                                       : 0.0;
            std::printf("%-34s %6d %6d %8.1f %8.1f %7zu %7zu | %6zu %6zu %5.0f %6zu %7.1f "
                        "%8.1f %8zu\n",
                        t->label.c_str(), g.stats().node_count, g.stats().edge_count,
                        ms(d.via), vr.total_ms, vr.plan_calls, vr.memo_entries,
                        vr.pairs_walked, vr.style_attempts, hit_pct, vr.feasible,
                        vr.plan_mean_us, vr.plan_max_us, (std::size_t)vr.feasible);
            std::printf("    -> build=%.1fms (obs=%.1f base=%.1f node=%.1f edge=%.1f via=%.1f "
                        "fin=%.1f) | replay=%.1fms of which plan=%.1fms slice=%.1fms "
                        "styles=%.2fms | plan min=%.1fus mean=%.1fus max=%.1fus | "
                        "vias/base max=%zu\n",
                        build_ms, ms(d.obstacles), ms(d.bases), ms(d.nodes), ms(d.edges),
                        ms(d.via), ms(d.finalize), vr.total_ms, vr.plan_ms, vr.slice_ms,
                        vr.styles_ms, vr.plan_min_us == 1e18 ? 0.0 : vr.plan_min_us,
                        vr.plan_mean_us, vr.plan_max_us, vr.vias_per_base_max);
        }
        std::printf("  REPLICA CHECK: graph via_ns total %.1f ms vs replay %.1f ms (ratio %.2fx)\n",
                    sum_graph_via, sum_replay,
                    sum_graph_via > 0 ? sum_replay / sum_graph_via : 0.0);
    }

    // -----------------------------------------------------------------------
    // (2) BUDGET SWEEP on identical tasks: nodes AND edges AND A* behaviour
    // -----------------------------------------------------------------------
    std::printf("\n########## (2) BUDGET SWEEP on the SAME tasks ##########\n");
    {
        struct Cfg {
            const char* tag;
            std::size_t bases;
            int k;
        };
        const Cfg cfgs[] = {{"384/16", 384, 16}, {"128/16", 128, 16}, {"64/8", 64, 8},
                            {"64/6", 64, 6},   {"32/6", 32, 6}};

        // Deterministic spread of 6 tasks across the span range.
        std::vector<const TaskSpec*> pick;
        const std::size_t want_n = std::min<std::size_t>(6, all.size());
        for (std::size_t i = 0; i < want_n; ++i) pick.push_back(&all[(i * all.size()) / want_n]);

        std::printf("%-8s %6s %9s %8s %8s %8s %8s %8s | %6s %9s %9s %6s\n", "budget",
                    "nodes", "edges", "obs_ms", "base_ms", "node_ms", "edge_ms", "via_ms",
                    "astar", "expand", "cost_mm", "found");
        for (const auto& c : cfgs) {
            SparseGraphBudget budget;
            budget.max_bases = c.bases;
            budget.k_nearest = c.k;
            Phases tot;
            std::size_t found = 0, builds = 0;
            std::int64_t expansions = 0;
            double cost_nm = 0, astar_ms = 0;
            for (const TaskSpec* t : pick) {
                const Phases b0 = snap();
                SparseRoutingGraph g = SparseRoutingGraph::build_multi(
                    board, resolver, t->net, t->src, t->src_layer, t->dsts, t->width_nm, ctx,
                    nullptr, 0, budget, -1);
                tot = [&] {
                    const Phases d = sub(snap(), b0);
                    Phases s;
                    s.obstacles = tot.obstacles + d.obstacles;
                    s.bases = tot.bases + d.bases;
                    s.nodes = tot.nodes + d.nodes;
                    s.edges = tot.edges + d.edges;
                    s.via = tot.via + d.via;
                    s.finalize = tot.finalize + d.finalize;
                    s.calls = tot.calls + d.calls;
                    s.nodes_total = tot.nodes_total + d.nodes_total;
                    s.edges_total = tot.edges_total + d.edges_total;
                    return s;
                }();
                const AStarProbe ap = run_astar(g, board);
                astar_ms += ap.ms;
                expansions += ap.expansions;
                cost_nm += static_cast<double>(ap.cost_nm);
                if (ap.found) ++found;
                ++builds;
            }
            const double n = builds > 0 ? static_cast<double>(builds) : 1.0;
            std::printf("%-8s %6.1f %9.1f %8.2f %8.2f %8.2f %8.2f %8.2f | %6.2f %9.0f %9.2f "
                        "%3zu/%zu\n",
                        c.tag, static_cast<double>(tot.nodes_total) / n,
                        static_cast<double>(tot.edges_total) / n, ms(tot.obstacles) / n,
                        ms(tot.bases) / n, ms(tot.nodes) / n, ms(tot.edges) / n,
                        ms(tot.via) / n, astar_ms / n,
                        static_cast<double>(expansions) / n, cost_nm / n / 1.0e6, found,
                        builds);
        }

        // Per-task detail at the two extremes so a quality difference is visible.
        std::printf("\n  per-task nodes/edges and whether A* still connects:\n");
        std::printf("  %-32s %12s %14s %14s | %10s %10s\n", "task", "span_mm",
                    "384/16 n/e", "64/6 n/e", "found 384", "found 64/6");
        for (const TaskSpec* t : pick) {
            SparseGraphBudget b1;
            b1.max_bases = 384;
            b1.k_nearest = 16;
            SparseGraphBudget b2;
            b2.max_bases = 64;
            b2.k_nearest = 6;
            SparseRoutingGraph g1 = SparseRoutingGraph::build_multi(
                board, resolver, t->net, t->src, t->src_layer, t->dsts, t->width_nm, ctx,
                nullptr, 0, b1, -1);
            SparseRoutingGraph g2 = SparseRoutingGraph::build_multi(
                board, resolver, t->net, t->src, t->src_layer, t->dsts, t->width_nm, ctx,
                nullptr, 0, b2, -1);
            const AStarProbe a1 = run_astar(g1, board);
            const AStarProbe a2 = run_astar(g2, board);
            char e1[64], e2[64];
            std::snprintf(e1, sizeof(e1), "%d/%d", g1.stats().node_count, g1.stats().edge_count);
            std::snprintf(e2, sizeof(e2), "%d/%d", g2.stats().node_count, g2.stats().edge_count);
            std::printf("  %-32s %12.2f %14s %14s | %10s %10s\n", t->label.c_str(),
                        nm_to_mm(t->span_nm), e1, e2,
                        a1.found ? "yes" : a1.fail_reason.c_str(),
                        a2.found ? "yes" : a2.fail_reason.c_str());
        }
    }

    // -----------------------------------------------------------------------
    // (3) Does the build depend on the A* expansion budget?
    // -----------------------------------------------------------------------
    std::printf("\n########## (3) BUILD<->A* COUPLING ##########\n");
    {
        const TaskSpec* t = &all[all.size() / 2];
        // Build once at 384/16 and once at 64/6, then run A* with a range of
        // expansion caps on each. If the graph were budget-aware, the same
        // graph would behave differently -- it cannot: build_multi never
        // receives an AStarConfig. We prove the separation by measuring that
        // graph size is identical for every A* cap, and only expansions move.
        struct Cfg {
            const char* tag;
            std::size_t bases;
            int k;
        };
        const Cfg cfgs[] = {{"384/16", 384, 16}, {"64/6", 64, 6}};
        const std::int64_t caps[] = {2000, 20000, 200000};
        for (const auto& c : cfgs) {
            SparseGraphBudget budget;
            budget.max_bases = c.bases;
            budget.k_nearest = c.k;
            SparseRoutingGraph g = SparseRoutingGraph::build_multi(
                board, resolver, t->net, t->src, t->src_layer, t->dsts, t->width_nm, ctx,
                nullptr, 0, budget, -1);
            std::printf("  graph %-7s nodes=%d edges=%d  (built once, reused below)\n", c.tag,
                        g.stats().node_count, g.stats().edge_count);
            for (std::int64_t cap : caps) {
                AStarConfig cfg;
                cfg.max_expansions = cap;
                const clk::time_point t0 = clk::now();
                AStarResult res = astar_route(g, identity_mult(board), cfg);
                std::printf("    max_expansions=%-7lld -> found=%d expansions=%-7lld "
                            "cost=%.2fmm  %.2fms  reason=%s\n",
                            (long long)cap, res.found ? 1 : 0, (long long)res.expansions,
                            static_cast<double>(res.cost_nm) / 1.0e6, ms_since(t0),
                            res.fail_reason.empty() ? "-" : res.fail_reason.c_str());
            }
        }
        std::printf("  note: build_multi's signature has no AStarConfig/deadline parameter; the\n"
                    "        only A*->build feedback is the caller's last-resort rebuild.\n");
    }

    // -----------------------------------------------------------------------
    // (3b) How often does a shrunk graph force the last-resort rebuild?
    //      src/parallel.cpp:1143-1166 rebuilds at 2048/64 whenever A* fails for
    //      a reason other than budget_exhausted.
    // -----------------------------------------------------------------------
    std::printf("\n########## (3b) LAST-RESORT TRIGGER RATE (would rebuild at 2048/64) "
                "##########\n");
    {
        struct Cfg {
            const char* tag;
            std::size_t bases;
            int k;
        };
        const Cfg cfgs[] = {{"384/16", 384, 16}, {"128/16", 128, 16}, {"64/8", 64, 8},
                            {"64/6", 64, 6}};
        const std::size_t n = std::min<std::size_t>(8, all.size());
        std::vector<const TaskSpec*> pick;
        for (std::size_t i = 0; i < n; ++i) pick.push_back(&all[(i * all.size()) / n]);
        std::printf("%-8s %6s %6s %6s %8s %12s %10s\n", "budget", "found", "miss", "budget",
                    "miss%", "extra_build_ms", "nodes@lr");
        for (const auto& c : cfgs) {
            SparseGraphBudget budget;
            budget.max_bases = c.bases;
            budget.k_nearest = c.k;
            std::size_t found = 0, miss = 0, exhausted = 0;
            double extra_ms = 0;
            int lr_nodes = 0;
            for (const TaskSpec* t : pick) {
                SparseRoutingGraph g = SparseRoutingGraph::build_multi(
                    board, resolver, t->net, t->src, t->src_layer, t->dsts, t->width_nm, ctx,
                    nullptr, 0, budget, -1);
                const AStarProbe ap = run_astar(g, board);
                if (ap.found) {
                    ++found;
                    continue;
                }
                if (ap.fail_reason == "budget_exhausted") {
                    ++exhausted;  // no last-resort rebuild in this case
                    continue;
                }
                ++miss;
                // The fallback the caller would take: rebuild at 2048/64.
                const clk::time_point t0 = clk::now();
                SparseRoutingGraph lr = SparseRoutingGraph::build_multi(
                    board, resolver, t->net, t->src, t->src_layer, t->dsts, t->width_nm, ctx,
                    nullptr, 0, SparseGraphBudget::last_resort(), -1);
                extra_ms += ms_since(t0);
                lr_nodes = std::max(lr_nodes, lr.stats().node_count);
            }
            const double np = pick.empty() ? 1.0 : static_cast<double>(pick.size());
            std::printf("%-8s %6zu %6zu %6zu %7.0f%% %12.0f %10d\n", c.tag, found, miss,
                        exhausted, 100.0 * static_cast<double>(miss) / np, extra_ms, lr_nodes);
        }
    }

    std::printf("\ndone.\n");
    return 0;
}