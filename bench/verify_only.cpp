#include <cstdio>
#include <chrono>
#include "router/board.h"
#include "router/rules.h"
#include "router/verifier.h"
using namespace copperline;
using clk = std::chrono::steady_clock;
static double ms(clk::time_point a, clk::time_point b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
}
int main(int argc, char** argv) {
    Board b = import_board_auto(argv[1]).board;
    for (auto& z : b.planes) z.refresh_bounds();
    RuleResolver res = RuleResolver::defaults_for(b);
    ElectricalContext ctx;
    BoardVerifier v;
    for (int k = 0; k < 2; ++k) {
        auto t0 = clk::now();
        VerifyResult r = v.verify(b, res, ctx);
        auto t1 = clk::now();
        std::printf("run%d total=%.1fms unconnected=%zu violations=%zu\n", k, ms(t0,t1),
                    r.unconnected.size(), r.violations.size());
    }
    return 0;
}
