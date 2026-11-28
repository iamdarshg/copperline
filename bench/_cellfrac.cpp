#include "router/board.h"
#include <cstdio>
using namespace copperline;
int main(int argc, char** argv) {
    ImportResult ir = import_board_auto(argv[1]);
    const Board& b = ir.board;
    for (const auto& z : b.planes) {
        const auto& poly = z.poly;
        if (poly.size() < 5000) continue;
        Rect bb = z.bounds();
        const PlaneIndex* idx = z.index_ptr();
        if (!idx) { std::printf("no index\n"); continue; }
        std::printf("verts=%zu box=%lldx%lld cell=%lld nx=%d ny=%d cells=%d\n",
                    poly.size(), (long long)bb.width(), (long long)bb.height(),
                    (long long)idx->cell, idx->nx, idx->ny, idx->nx*idx->ny);
        break;
    }
    return 0;
}
