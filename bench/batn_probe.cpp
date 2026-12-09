// Why does a pour-only net produce routing work it does not need?
#include <cstdio>
#include <map>
#include "router/board.h"
#include "router/route_tree.h"

using namespace copperline;

int main(int argc, char** argv) {
    if (argc < 3) { std::printf("usage: %s <board> <NET>\n", argv[0]); return 2; }
    ImportResult res = import_board_auto(argv[1]);
    const Board& b = res.board;
    const NetInfo* n = b.find_net_by_name(argv[2]);
    if (!n) { std::printf("net not found\n"); return 2; }
    std::printf("BOARD total traces=%zu vias=%zu planes=%zu nets=%zu format=%s\n",
                b.traces.size(), b.vias.size(), b.planes.size(), b.nets.size(),
                b.source_format.c_str());
    std::printf("net %s id=%d terminals=%zu\n", n->name.c_str(), (int)n->id,
                n->terminals.size());
    int segs = 0, vias = 0, planes = 0;
    for (const auto& t : b.traces) if (t.net == n->id) ++segs;
    for (const auto& v : b.vias) if (v.net == n->id) ++vias;
    for (const auto& z : b.planes) if (z.net == n->id) ++planes;
    std::printf("  traces=%d vias=%d planes=%d\n", segs, vias, planes);

    NetConnectivity nc = net_connectivity(b, n->id);
    std::printf("  connectivity comps=%zu\n", nc.comps.size());
    std::size_t biggest = 0;
    for (const auto& c : nc.comps) if (c.size() > biggest) biggest = c.size();
    std::printf("  largest comp=%zu terminals; islands=%zu\n", biggest, nc.comps.size());

    RouteTree tree = build_route_tree(b, n->id);
    std::printf("  route_tree tasks=%zu\n", tree.tasks.size());
    for (const auto& t : tree.tasks) {
        std::printf("    task a=%d b=%d plane_target=%d plane_id=%d copper_target=%d\n",
                    (int)t.a, (int)t.b, (int)t.has_plane_target, t.plane_id,
                    (int)t.has_copper_target);
    }
    // How many terminals does the router think need work?
    std::size_t need = 0;
    for (const auto& c : nc.comps) {
        if (c.size() == biggest && &c == &nc.comps[0]) continue;
        need += c.size();
    }
    std::printf("  terminals outside the main component: %zu\n", need);
    return 0;
}
