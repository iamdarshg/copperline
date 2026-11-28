#include <cstdio>
#include <map>
#include <vector>
#include <string>
#include "router/board.h"
#include "router/verifier.h"
#include "router/rules.h"
using namespace copperline;
int main(int argc, char** argv) {
    if (argc < 2) { std::printf("usage: %s <board>\n", argv[0]); return 2; }
    Board b;
    try { b = import_board_auto(argv[1]).board; } catch (const std::exception& e) {
        std::printf("import failed: %s\n", e.what()); return 2; }
    RuleResolver res = RuleResolver::defaults_for(b);
    ElectricalContext ctx;
    BoardVerifier v;
    VerifyResult r = v.verify(b, res, ctx);
    std::printf("total_terminals=%zu unconnected=%zu violations=%zu legal=%d connected=%d\n",
                b.terminals.size(), r.unconnected.size(), r.violations.size(),
                (int)r.legal, (int)r.connected);
    // For each unconnected terminal: which layer, is it inside a same-net pour,
    // does it touch any same-net copper at all?
    std::map<LayerId,int> per_layer;
    int inside_own_pour = 0, has_own_pour_on_layer = 0;
    for (const auto& u : r.unconnected) {
        if (u.terminal < 0 || u.terminal >= (int)b.terminals.size()) continue;
        const Terminal& t = b.terminals[u.terminal];
        per_layer[t.layer]++;
        bool any_pour_this_layer = false, inside = false;
        for (const auto& z : b.planes) {
            if (z.layer != t.layer) continue;
            any_pour_this_layer = true;
            if (z.net == t.net && plane_poly_contains(z.poly, t.pos)) { inside = true; break; }
        }
        if (any_pour_this_layer) ++has_own_pour_on_layer;
        if (inside) ++inside_own_pour;
    }
    for (auto& [l, n] : per_layer)
        std::printf("  layer %d: %d unconnected\n", l, n);
    std::printf("  of which: layer has SOME pour=%d, inside a SAME-NET pour=%d\n",
                has_own_pour_on_layer, inside_own_pour);
    // Which nets dominate
    std::map<std::string,int> per_net;
    for (const auto& u : r.unconnected) per_net[u.net_name]++;
    int shown = 0;
    for (auto& [n, c] : per_net) {
        if (shown++ >= 12) break;
        std::printf("  net %-40s %d\n", n.c_str(), c);
    }
    return 0;
}

