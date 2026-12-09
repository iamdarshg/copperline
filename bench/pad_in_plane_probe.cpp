// Focused probe: for one named pad, is it geometrically inside a same-net
// pour according to the REAL predicates, and does net_connectivity agree?
#include <cstdio>
#include <string>
#include "router/board.h"
#include "router/route_tree.h"

using namespace copperline;


// Board-wide: how many planes have a cached bbox that disagrees with poly?
int bbox_audit(const Board& b) {
    int bad = 0, checked = 0;
    for (const auto& z : b.planes) {
        if (z.poly.empty()) continue;
        ++checked;
        const Rect* bb = z.bbox_ptr();
        if (bb == nullptr) continue;
        const Rect truth = z.compute_bounds();
        if (bb->x1 != truth.x1 || bb->x2 != truth.x2 ||
            bb->y1 != truth.y1 || bb->y2 != truth.y2) {
            ++bad;
            if (bad <= 6)
                std::printf("  STALE plane id=%d cached x[%.2f..%.2f] y[%.2f..%.2f]"
                            "  truth x[%.2f..%.2f] y[%.2f..%.2f]\n",
                            z.id, nm_to_mm(bb->x1), nm_to_mm(bb->x2),
                            nm_to_mm(bb->y1), nm_to_mm(bb->y2),
                            nm_to_mm(truth.x1), nm_to_mm(truth.x2),
                            nm_to_mm(truth.y1), nm_to_mm(truth.y2));
        }
    }
    std::printf("bbox audit: %d of %d planes have a STALE cached bbox\n", bad, checked);
    return bad;
}
int main(int argc, char** argv) {
    if (argc < 4) {
        std::printf("usage: %s <board> <REF> <PIN>\n", argv[0]);
        return 2;
    }
    ImportResult res = import_board_auto(argv[1]);
    const Board& b = res.board;
    const std::string ref = argv[2], pin = argv[3];
    const Terminal* t = nullptr;
    for (const auto& x : b.terminals)
        if (x.component == ref && x.pin == pin) { t = &x; break; }
    if (t == nullptr) { std::printf("pad not found\n"); return 2; }
    const NetInfo* n = b.find_net(t->net);
    std::printf("%s.%s net=%s id=%d layer=%d pos=(%.4f,%.4f) pad=%.3fx%.3f hole=%.3f shape=%d\n",
                ref.c_str(), pin.c_str(), n ? n->name.c_str() : "?", (int)t->net,
                (int)t->layer, nm_to_mm(t->pos.x), nm_to_mm(t->pos.y),
                nm_to_mm(t->pad_w_nm), nm_to_mm(t->pad_h_nm), nm_to_mm(t->hole_d_nm),
                (int)t->shape);
    // Does the pad's own rect hit any same-net plane on its layer?
    const Rect r = t->pad_rect();
    for (const auto& z : b.planes) {
        if (z.net != t->net) continue;
        const bool layer_ok = (z.layer == t->layer);
        const bool centre_in = plane_poly_contains(z.poly, t->pos);
        const Rect* bb = z.bbox_ptr();
        const bool rect_hit_cached = plane_rect_hits_poly(r, z.poly, bb);
        const bool rect_hit_linear = plane_rect_hits_poly(r, z.poly, nullptr);
        int bc = 0, bc_lin = 0;
        Point corners[4] = {{r.x1, r.y1}, {r.x2, r.y1}, {r.x2, r.y2}, {r.x1, r.y2}};
        for (auto c : corners) if (plane_poly_contains(z.poly, c)) ++bc_lin;
        (void)bc;
        if (centre_in || rect_hit_cached || rect_hit_linear)
            std::printf("  plane id=%d layer=%d match=%d centre_inside=%d"
                        " rect_hits_cached=%d rect_hits_linear=%d corners_inside=%d\n",
                        z.id, (int)z.layer, (int)layer_ok, (int)centre_in,
                        (int)rect_hit_cached, (int)rect_hit_linear, bc_lin);
        if (bb != nullptr && layer_ok && centre_in && !rect_hit_cached) {
            std::printf("    !! DISAGREEMENT: centre inside but cached-bbox path says no\n");
            std::printf("       pad rect  x[%lld..%lld] y[%lld..%lld] (nm)\n",
                        (long long)r.x1,(long long)r.x2,(long long)r.y1,(long long)r.y2);
            std::printf("       plane bb  x[%lld..%lld] y[%lld..%lld] (nm)\n",
                        (long long)bb->x1,(long long)bb->x2,(long long)bb->y1,(long long)bb->y2);
        }
    }
    // What does the route tree say?
    NetConnectivity nc = net_connectivity(b, t->net);
    auto it = nc.terminal_root.find(t->id);
    std::printf("  route_tree: comps=%zu terminal_root=%s\n", nc.comps.size(),
                it == nc.terminal_root.end() ? "absent" : std::to_string(it->second).c_str());
    for (std::size_t i = 0; i < nc.comps.size(); ++i) {
        for (TermId m : nc.comps[i]) {
            if (m != t->id) continue;
            std::printf("  route_tree component %zu has %zu terminals:", i, nc.comps[i].size());
            for (TermId q : nc.comps[i]) std::printf(" %d", (int)q);
            std::printf("\n");
        }
    }
    bbox_audit(b);
    return 0;
}
