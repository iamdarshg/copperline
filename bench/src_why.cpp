// bench/src_why.cpp -- READ-ONLY: pin down WHY the source node is isolated.
//
// For each sampled task: is the source point inside a foreign pour polygon on
// its own layer, and how far is it from that polygon's boundary? A pad sitting
// inside a foreign pour is not automatically illegal (the pour is foreign
// copper, so the pad cannot legally launch a trace there) -- but the exact
// predicate decides, so we evaluate it directly instead of guessing.

#include <algorithm>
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

    std::printf("For each sampled task: which POUR polygons on the source layer contain the\n"
                "source point, and how far is the source from each pour boundary.\n\n");
    std::printf("%-30s %5s %6s %6s %6s %8s %10s %10s\n", "task", "layer", "srcdeg",
                "planes", "inside", "min_d_mm", "neares_net", "on_own_net");

    for (std::size_t i = 0; i < all.size(); i += 11) {
        const TaskSpec& t = all[i];
        SparseRoutingGraph g = SparseRoutingGraph::build_multi(
            board, resolver, t.net, t.src, t.src_layer, t.dsts, t.width_nm, ctx, nullptr, 0,
            SparseGraphBudget::defaults(), -1);
        const int src = g.src_node();
        int srcdeg = (src >= 0) ? static_cast<int>(g.edges(src).size()) : -1;

        // Pours on the source layer only: those are the ones that can gate a
        // layer-copy of the source point.
        std::size_t n_on_layer = 0, n_inside = 0;
        __int128 best_d2 = -1;
        std::string nearest_net = "-";
        bool on_own = false;
        for (const auto& z : board.planes) {
            if (z.layer != t.src_layer) continue;
            ++n_on_layer;
            if (z.net == t.net) {
                on_own = true;
                continue;
            }
            const bool inside = plane_poly_contains(z.poly, t.src);
            if (inside) ++n_inside;
            const std::uint64_t d2 = plane_seg_poly_dist2(Segment{t.src, t.src}, z.poly, nullptr);
            if (best_d2 < 0 || static_cast<__int128>(d2) < best_d2) {
                best_d2 = static_cast<__int128>(d2);
                const NetInfo* ni = board.find_net(z.net);
                nearest_net = ni ? ni->name : "?";
            }
        }
        // best_d2 is squared nanometres; sqrt then scale to mm.
        double best_mm = -1.0;
        if (best_d2 >= 0) {
            const long double d = std::sqrt(static_cast<long double>(best_d2));
            best_mm = static_cast<double>(d) / 1.0e6;
        }
        std::printf("%-30s %5d %6d %6zu %6zu %8.3f %10s %10s%s\n", t.label.c_str(),
                    t.src_layer, srcdeg, n_on_layer, n_inside, best_mm, nearest_net.c_str(),
                    on_own ? "yes" : "no", srcdeg == 0 ? "  <- ISOLATED" : "");
    }
    return 0;
}