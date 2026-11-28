// bench/via_diag.cpp -- READ-ONLY diagnostic: why does a raw build_multi call
// leave the source node isolated on most sampled drone-arm tasks?
//
// A* returns expansions=1 / "unreachable" whenever the source node has zero
// out-edges (src.cpp:123-137 pops it, relaxes nothing, queue empties). So this
// probe inspects, per task: src node id, its degree, how many layer-copies its
// base has, whether src survived the `inner` clamp, and how many dst nodes exist.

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

    std::printf("task pool: %zu\n", all.size());
    std::printf("%-32s %6s %6s %6s %6s %7s %6s %8s %8s\n", "task", "nodes", "edges",
                "srcdeg", "srcbase", "dstcnt", "dstdeg", "srcmm", "spanmm");
    std::size_t isolated = 0, total = 0;
    // Spread over the pool plus every plane task.
    for (std::size_t i = 0; i < all.size(); ++i) {
        const TaskSpec& t = all[i];
        if (i % 7 != 0 && !t.plane_target) continue;
        SparseRoutingGraph g = SparseRoutingGraph::build_multi(
            board, resolver, t.net, t.src, t.src_layer, t.dsts, t.width_nm, ctx, nullptr, 0,
            SparseGraphBudget::defaults(), -1);
        const int src = g.src_node();
        const std::vector<int>& dsts = g.dst_nodes();
        const int srcdeg = (src >= 0 && src < static_cast<int>(g.nodes().size()))
                               ? static_cast<int>(g.edges(src).size())
                               : -1;
        int srcbase = -1;
        if (src >= 0 && src < static_cast<int>(g.nodes().size())) srcbase = g.nodes()[src].base;
        int copies_of_src_base = 0;
        if (srcbase >= 0)
            for (const auto& n : g.nodes())
                if (n.base == srcbase) ++copies_of_src_base;
        const int dstdeg = (!dsts.empty() && dsts[0] >= 0) ? static_cast<int>(g.edges(dsts[0]).size())
                                                          : -1;
        std::printf("%-32s %6d %6d %6d %6d %7zu %6d %8.2f %8.2f%s\n", t.label.c_str(),
                    g.stats().node_count, g.stats().edge_count, srcdeg, copies_of_src_base,
                    dsts.size(), dstdeg, nm_to_mm(t.src.x), nm_to_mm(t.span_nm),
                    srcdeg == 0 ? "  <- ISOLATED" : "");
        ++total;
        if (srcdeg == 0) ++isolated;
    }
    std::printf("\nisolated source nodes: %zu of %zu sampled\n", isolated, total);

    // Is the src point inside the board's legal inner region at all?
    std::printf("\nboard %.2f x %.2f mm; layers=%zu\n", nm_to_mm(board.width_nm),
                nm_to_mm(board.height_nm), board.layers.size());
    return 0;
}