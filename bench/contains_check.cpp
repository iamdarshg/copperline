// Validate plane_index_contains against plane_poly_contains on the real board's
// pours. Any mismatch means the grid containment is not equivalent, which would
// (and did) silently change routing semantics.
#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#include "router/board.h"

using namespace copperline;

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
    std::printf("planes=%zu terminals=%zu vias=%zu\n", board.planes.size(),
                board.terminals.size(), board.vias.size());

    long long tested = 0, mismatch = 0, indexed_ok = 0, linear_ok = 0;
    std::size_t first_bad_plane = 0;
    Point first_bad_p{0, 0};
    for (std::size_t pi = 0; pi < board.planes.size(); ++pi) {
        const PlaneZone& z = board.planes[pi];
        const PlaneIndex* idx = z.index_ptr();
        if (idx == nullptr) continue;
        auto check = [&](Point p) {
            const bool a = plane_poly_contains(z.poly, p);
            const bool b = plane_index_contains(*idx, z.poly, p);
            ++tested;
            if (a) ++linear_ok;
            if (b) ++indexed_ok;
            if (a != b) {
                if (mismatch == 0) {
                    first_bad_plane = pi;
                    first_bad_p = p;
                }
                ++mismatch;
            }
        };
        for (const auto& t : board.terminals) check(t.pos);
        for (const auto& v : board.vias) check(v.pos);
        const Rect bb = z.bounds();
        for (int i = 0; i <= 40; ++i) {
            for (int j = 0; j <= 40; ++j) {
                check(Point{bb.x1 + (bb.x2 - bb.x1) * i / 40,
                            bb.y1 + (bb.y2 - bb.y1) * j / 40});
            }
        }
    }
    std::printf("tested=%lld mismatch=%lld linear_inside=%lld indexed_inside=%lld\n",
                tested, mismatch, linear_ok, indexed_ok);
    if (mismatch != 0) {
        std::printf("FIRST BAD plane_index=%zu id=%d net=%d layer=%d verts=%zu "
                    "point=(%lld,%lld)\n",
                    first_bad_plane, board.planes[first_bad_plane].id,
                    board.planes[first_bad_plane].net,
                    board.planes[first_bad_plane].layer,
                    board.planes[first_bad_plane].poly.size(),
                    (long long)first_bad_p.x, (long long)first_bad_p.y);
    }
    return mismatch == 0 ? 0 : 1;
}