// bench/src_iso.cpp -- READ-ONLY: mechanism test for the zero-degree source node.
//
// Hypothesis: a pad task whose source point sits inside the big foreign pour
// polygon has no legal layer-0 neighbour, so A* dies on expansion 1, which in
// turn triggers the caller's 2048/64 last-resort rebuild (src/parallel.cpp:1143).
// Test: build the SAME tasks on board variants (pours intact / big pours gone /
// all planes gone / pours as 4-vertex bboxes) and report src degree, node count,
// edge count and whether A* finds a path.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#include "router/astar.h"
#include "router/board.h"
#include "router/route_tree.h"
#include "router/rules.h"
#include "router/sparse_graph.h"

using namespace copperline;
using clk = std::chrono::steady_clock;
static double ms_since(clk::time_point t) {
    return std::chrono::duration<double, std::milli>(clk::now() - t).count();
}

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
        return a.net < b.net;
    });
    return all;
}

static Board without_big_pours(const Board& b, std::size_t vert_limit) {
    Board o = b;
    o.planes.clear();
    for (const auto& z : b.planes)
        if (z.poly.size() <= vert_limit) o.planes.push_back(z);
    return o;
}

static Board without_planes(const Board& b) {
    Board o = b;
    o.planes.clear();
    return o;
}

static Board pours_as_bbox(const Board& b, std::size_t big) {
    Board o = b;
    o.planes.clear();
    for (const auto& z : b.planes) {
        PlaneZone c = z;
        if (z.poly.size() > big) {
            const Rect bb = z.bounds();
            c.poly = {Point{bb.x1, bb.y1}, Point{bb.x2, bb.y1}, Point{bb.x2, bb.y2},
                      Point{bb.x1, bb.y2}};
            c.bounds_valid = false;
            c.index.reset();
            c.refresh_bounds();
        }
        o.planes.push_back(std::move(c));
    }
    return o;
}

struct Row {
    int srcdeg = -1;
    int nodes = 0, edges = 0;
    bool found = false;
    std::string reason;
    double build_ms = 0;
    int copies = 0;
};

static Row probe(const Board& board, const RuleResolver& resolver, const TaskSpec& t,
                 const ElectricalContext& ctx) {
    Row r;
    const clk::time_point t0 = clk::now();
    SparseRoutingGraph g = SparseRoutingGraph::build_multi(
        board, resolver, t.net, t.src, t.src_layer, t.dsts, t.width_nm, ctx, nullptr, 0,
        SparseGraphBudget::defaults(), -1);
    r.build_ms = ms_since(t0);
    r.nodes = g.stats().node_count;
    r.edges = g.stats().edge_count;
    const int src = g.src_node();
    if (src >= 0 && src < static_cast<int>(g.nodes().size())) {
        r.srcdeg = static_cast<int>(g.edges(src).size());
        const int base = g.nodes()[src].base;
        for (const auto& n : g.nodes())
            if (n.base == base) ++r.copies;
    }
    LayerId hi = 0;
    for (const auto& l : board.layers) hi = std::max(hi, l.id);
    std::vector<double> mult(static_cast<std::size_t>(hi) + 1, 1.0);
    AStarConfig cfg;
    AStarResult res = astar_route(g, mult, cfg);
    r.found = res.found;
    r.reason = res.found ? "ok" : (res.fail_reason.empty() ? "?" : res.fail_reason);
    return r;
}

int main(int argc, char** argv) {
    if (argc < 2) return 2;
    ImportResult imp;
    try {
        imp = import_board_auto(argv[1]);
    } catch (const std::exception& e) {
        std::printf("import failed: %s\n", e.what());
        return 2;
    }
    const Board& board = imp.board;
    RuleResolver resolver = RuleResolver::defaults_for(board);
    resolver.warm_clearance_table();
    ElectricalContext ctx;
    const std::vector<TaskSpec> all = make_tasks(board, resolver);

    const Board v_nopour = without_big_pours(board, 5000);
    const Board v_noplane = without_planes(board);
    const Board v_bbox = pours_as_bbox(board, 5000);
    struct Variant {
        const char* tag;
        const Board* b;
    };
    const Variant variants[] = {{"pours intact", &board},
                                {">5000v removed", &v_nopour},
                                {"no planes", &v_noplane},
                                {"pours as bbox", &v_bbox}};

    // A deterministic spread plus a few known-isolated ones.
    std::vector<const TaskSpec*> pick;
    for (std::size_t i = 0; i < all.size(); i += 12) pick.push_back(&all[i]);
    std::printf("tasks sampled: %zu\n", pick.size());

    for (const auto& v : variants) {
        std::printf("\n== %s (planes=%zu) ==\n", v.tag, v.b->planes.size());
        std::printf("%-32s %6s %6s %6s %6s %8s %8s %10s\n", "task", "srcdeg", "copies", "nodes",
                    "edges", "found", "build_ms", "reason");
        std::size_t iso = 0, ok = 0;
        double tot_ms = 0;
        for (const TaskSpec* t : pick) {
            const Row r = probe(*v.b, resolver, *t, ctx);
            tot_ms += r.build_ms;
            if (r.srcdeg == 0) ++iso;
            if (r.found) ++ok;
            std::printf("%-32s %6d %6d %6d %6d %8s %8.1f %10s%s\n", t->label.c_str(), r.srcdeg,
                        r.copies, r.nodes, r.edges, r.found ? "yes" : "no", r.build_ms,
                        r.reason.c_str(), r.srcdeg == 0 ? "  <- ISOLATED" : "");
        }
        std::printf("  summary: isolated=%zu/%zu found=%zu/%zu total_build=%.0fms (%.0fms/task)\n",
                    iso, pick.size(), ok, pick.size(), tot_ms,
                    pick.empty() ? 0.0 : tot_ms / static_cast<double>(pick.size()));
    }
    return 0;
}