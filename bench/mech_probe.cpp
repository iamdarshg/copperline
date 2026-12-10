// What does the exporter see for a footprint whose pads are anonymous?
#include <cstdio>
#include <string>
#include "router/board.h"

using namespace copperline;

int main(int argc, char** argv) {
    if (argc < 2) return 2;
    ImportResult r = import_board_auto(argv[1]);
    const Board& b = r.board;
    std::printf("terminals=%zu mechanical=%zu\n", b.terminals.size(), b.mechanical_pads.size());
    for (const char* ref : {"H1", "UBEC"}) {
        int n = 0, m = 0;
        for (const auto& t : b.terminals)
            if (t.component == ref) { ++n; if (n <= 2) std::printf("  TERM %s pin='%s' w=%.3f h=%.3f drill=%.3f\n", ref, t.pin.c_str(), nm_to_mm(t.pad_w_nm), nm_to_mm(t.pad_h_nm), nm_to_mm(t.hole_d_nm)); }
        for (const auto& t : b.mechanical_pads)
            if (t.component == ref) { ++m; if (m <= 2) std::printf("  MECH %s pin='%s' w=%.3f drill=%.3f\n", ref, t.pin.c_str(), nm_to_mm(t.pad_w_nm), nm_to_mm(t.hole_d_nm)); }
        std::printf("%s: terminals=%d mechanical=%d\n", ref, n, m);
    }
    return 0;
}
