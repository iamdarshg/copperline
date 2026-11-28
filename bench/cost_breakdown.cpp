#include <cstdio>
#include <chrono>
#include "router/board.h"
#include "router/rules.h"
#include "router/verifier.h"
#include "router/sparse_graph.h"
using namespace copperline;
using clk = std::chrono::steady_clock;
static double ms(clk::time_point a, clk::time_point b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
}
int main(int argc, char** argv) {
    auto t0 = clk::now();
    Board b;
    try { b = import_board_auto(argv[1]).board; } catch (const std::exception& e) {
        std::printf("import failed: %s\n", e.what()); return 2; }
    auto t1 = clk::now();
    std::printf("import=%.1fms terminals=%zu traces=%zu vias=%zu planes=%zu\n", ms(t0,t1),
                b.terminals.size(), b.traces.size(), b.vias.size(), b.planes.size());
    auto t2 = clk::now();
    std::size_t total_verts = 0;
    for (auto& z : b.planes) total_verts += z.poly.size();
    auto t3 = clk::now();
    std::printf("poly_bounds_pass=%.1fms total_verts=%zu\n", ms(t2,t3), total_verts);
    auto t4 = clk::now();
    for (auto& z : b.planes) z.refresh_bounds();
    auto t5 = clk::now();
    std::printf("refresh_bounds+index=%.1fms\n", ms(t4,t5));
    auto t6 = clk::now();
    RuleResolver res = RuleResolver::defaults_for(b);
    auto t7 = clk::now();
    std::printf("defaults_for=%.1fms\n", ms(t6,t7));
    ElectricalContext ctx;
    auto t8 = clk::now();
    BoardVerifier v;
    VerifyResult r = v.verify(b, res, ctx);
    auto t9 = clk::now();
    std::printf("verify=%.1fms unconnected=%zu violations=%zu\n", ms(t8,t9),
                r.unconnected.size(), r.violations.size());
    return 0;
}
