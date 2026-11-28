#include <cstdio>
#include <map>
#include <algorithm>
#include <vector>
#include "router/board.h"
using namespace copperline;
int main(int argc, char** argv) {
    if (argc < 2) { std::printf("usage: %s <board>\n", argv[0]); return 2; }
    Board b;
    try { b = import_board_auto(argv[1]).board; } catch (const std::exception& e) {
        std::printf("import failed: %s\n", e.what()); return 2; }
    std::printf("planes=%zu board=%.1fx%.1fmm\n", b.planes.size(),
                (double)b.width_nm/1e6, (double)b.height_nm/1e6);
    double board_area = (double)b.width_nm * (double)b.height_nm;
    std::map<int, std::vector<const PlaneZone*>> by_layer;
    for (auto& z : b.planes) by_layer[z.layer].push_back(&z);
    for (auto& [layer, zs] : by_layer) {
        int spanfull = 0; double area_sum = 0; std::size_t maxv = 0;
        for (auto* z : zs) {
            const Rect& r = z->bounds();
            double frac = ((double)r.width() * (double)r.height()) / board_area;
            area_sum += frac; maxv = std::max(maxv, z->poly.size());
            if (frac > 0.5) ++spanfull;
        }
        std::printf("layer %d: islands=%zu verts_max=%zu bbox_frac_sum=%.1f spanfull(>50%%)=%d\n",
                    layer, zs.size(), maxv, area_sum, spanfull);
        std::vector<double> fr;
        for (auto* z : zs) { const Rect& r = z->bounds();
            fr.push_back(((double)r.width()*(double)r.height())/board_area); }
        std::sort(fr.begin(), fr.end());
        if (!fr.empty())
            std::printf("   bbox_frac min=%.5f p50=%.5f p90=%.5f max=%.5f\n",
                        fr.front(), fr[fr.size()/2], fr[fr.size()*9/10], fr.back());
    }
    return 0;
}

