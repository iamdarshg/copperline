// Why does component_footprint hold fewer keys than the board has footprints?
#include <cstdio>
#include <map>
#include <string>
#include "router/board.h"

using namespace copperline;

int main(int argc, char** argv) {
    if (argc < 2) { std::printf("usage: %s <board>\n", argv[0]); return 2; }
    ImportResult res = import_board_auto(argv[1]);
    const Board& b = res.board;
    std::map<std::string,int> terms;
    for (const auto& t : b.terminals) if (!t.component.empty()) terms[t.component]++;
    std::printf("terminals=%zu distinct components=%zu footprint_map=%zu\n",
                b.terminals.size(), terms.size(), b.component_footprint.size());
    int shown = 0;
    for (const auto& kv : b.component_footprint) {
        std::printf("  MAP %-10s -> %s\n", kv.first.c_str(), kv.second.c_str());
        if (++shown >= 5) break;
    }
    shown = 0;
    for (const auto& kv : terms) {
        if (b.component_footprint.find(kv.first) == b.component_footprint.end()) {
            std::printf("  TERMINAL-ONLY %-10s (pads=%d)\n", kv.first.c_str(), kv.second);
            if (++shown >= 6) break;
        }
    }
    std::printf("terminals whose component is NOT in the map: ");
    int miss = 0;
    for (const auto& kv : terms)
        if (b.component_footprint.find(kv.first) == b.component_footprint.end()) ++miss;
    std::printf("%d of %zu\n", miss, terms.size());
    return 0;
}
