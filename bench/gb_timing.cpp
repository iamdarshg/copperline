#include <cstdio>
#include <chrono>
#include <vector>
#include "router/board.h"
#include "router/rules.h"
#include "router/sparse_graph.h"
using namespace copperline;
using clk = std::chrono::steady_clock;
static double ms(clk::time_point a, clk::time_point b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
}
int main(int argc, char** argv) {
    Board b;
    try { b = import_board_auto(argv[1]).board; } catch (const std::exception& e) {
        std::printf("import failed: %s\n", e.what()); return 2; }
    RuleResolver res = RuleResolver::defaults_for(b);
    ElectricalContext ctx;
    sparse_graph_build_phases_reset();
    // Find a real task: two same-net terminals far apart on the same layer.
    int a = -1, c = -1;
    for (std::size_t i = 0; i < b.terminals.size() && a < 0; ++i) {
        for (std::size_t j = i + 1; j < b.terminals.size(); ++j) {
            const auto& t1 = b.terminals[i]; const auto& t2 = b.terminals[j];
            if (t1.net != t2.net || t1.net < 0) continue;
            if (t1.layer != t2.layer) continue;
            Coord d = manhattan(t1.pos, t2.pos);
            if (d > mm_to_nm(20)) { a = (int)i; c = (int)j; break; }
        }
    }
    if (a < 0) { std::printf("no task found\n"); return 2; }
    const Terminal& t1 = b.terminals[a]; const Terminal& t2 = b.terminals[c];
    std::printf("task: net=%s layer=%d span=%.3fmm\n",
                b.find_net(t1.net)->name.c_str(), (int)t1.layer,
                nm_to_mm(manhattan(t1.pos, t2.pos)));
    const SparseGraphBudget budgets[] = {
        SparseGraphBudget{}, // default 384 / 16
        []{ SparseGraphBudget x; x.max_bases = 128; x.k_nearest = 8; return x; }(),
        []{ SparseGraphBudget x; x.max_bases = 64;  x.k_nearest = 6; return x; }(),
    };
    for (const auto& bud : budgets) {
        auto t0 = clk::now();
        SparseRoutingGraph g = SparseRoutingGraph::build(b, res, t1.net, t1.pos, t2.pos,
                                                        t1.layer, t2.layer, mm_to_nm(0.15), ctx, bud);
        auto t1t = clk::now();
        std::printf("bases=%zu k=%d  build=%.1fms nodes=%zu\n", bud.max_bases, bud.k_nearest,
                    ms(t0, t1t), g.nodes().size());
    }
    SparseBuildPhases p = sparse_graph_build_phases();
    std::printf("phases: calls=%lld obs=%.0fms bases=%.0fms nodes=%.0fms edges=%.0fms via=%.0fms final=%.0fms\n",
                (long long)p.calls, p.obstacles_ns/1e6, p.bases_ns/1e6, p.nodes_ns/1e6,
                p.edges_ns/1e6, p.via_ns/1e6, p.finalize_ns/1e6);
    std::printf("totals: nodes=%lld edges=%lld aligned=%lld knn=%lld via=%lld\n",
                (long long)p.nodes_total, (long long)p.edges_total, (long long)p.aligned_edges,
                (long long)p.knn_edges, (long long)p.via_edges);
    return 0;
}

