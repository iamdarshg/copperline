// Time the two pre-epoch / per-epoch entry points that regenerate_net hits,
// per net, on the real board. Measured rather than guessed: the arbiter was
// 321 s of a 838 s run and arb_regen_ms was 312 s of that.
#include <chrono>
#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#include "router/board.h"
#include "router/route_tree.h"

using namespace copperline;
using clk = std::chrono::steady_clock;

static double ms_since(clk::time_point t) {
    return std::chrono::duration<double, std::milli>(clk::now() - t).count();
}

int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: %s <board.kicad_pcb>\n", argv[0]);
        return 2;
    }
    ImportResult res;
    try {
        res = import_board_auto(argv[1]);
    } catch (const std::exception& e) {
        std::printf("import failed: %s\n", e.what());
        return 2;
    }
    const Board& board = res.board;
    // Which nets are multi-terminal and plane-backed: exactly the ones
    // regenerate_net does not early-return on.
    std::vector<NetId> multi;
    for (const auto& n : board.nets)
        if (n.terminals.size() > 2) multi.push_back(n.id);
    std::printf("nets=%zu multi=%zu planes=%zu terminals=%zu\n", board.nets.size(),
                multi.size(), board.planes.size(), board.terminals.size());
    // Per-net plane island counts, to show where the O(n*m) touch loop bites.
    for (NetId id : multi) {
        int cnt = 0;
        for (const auto& z : board.planes)
            if (z.net == id) ++cnt;
        const NetInfo* n = board.find_net(id);
        if (cnt > 8)
            std::printf("  net %d %-12s terminals=%zu plane_islands=%d\n", (int)id,
                        n ? n->name.c_str() : "?", n ? n->terminals.size() : 0, cnt);
    }
    double tot_tree = 0, tot_conn = 0, tot_plane = 0;
    for (NetId id : multi) {
        const NetInfo* n = board.find_net(id);
        if (n == nullptr) continue;
        auto t0 = clk::now();
        RouteTree tree = build_route_tree(board, id);
        const double dt = ms_since(t0);
        tot_tree += dt;
        auto t1 = clk::now();
        int connected = 0;
        for (const auto& t : tree.tasks)
            if (task_already_connected(board, t)) ++connected;
        const double dc = ms_since(t1);
        tot_conn += dc;
        auto t2 = clk::now();
        int planar = 0;
        for (TermId tid : n->terminals) {
            const Terminal* term = board.find_terminal(tid);
            if (term == nullptr) continue;
            int pid = -1, isl = 0;
            Point entry{};
            LayerId el = 0;
            if (nearest_plane_target(board, id, term->pos, term->layer, pid, entry, el, isl))
                ++planar;
        }
        const double dp = ms_since(t2);
        tot_plane += dp;
        if (dt + dc + dp > 20.0)
            std::printf("net %d %-12s tree=%.1fms conn=%.1fms plane=%.1fms tasks=%zu planar=%d\n",
                        (int)id, n->name.c_str(), dt, dc, dp, tree.tasks.size(), planar);
    }
    std::printf("TOTAL tree=%.1fms conn=%.1fms plane=%.1fms sum=%.1fms\n", tot_tree,
                tot_conn, tot_plane, tot_tree + tot_conn + tot_plane);
    return 0;
}
