#include <cstdio>
#include <map>
#include <vector>
#include <string>
#include "router/board.h"
using namespace copperline;
int main(int argc, char** argv) {
    Board b;
    try { b = import_board_auto(argv[1]).board; } catch (const std::exception& e) {
        std::printf("import failed: %s\n", e.what()); return 2; }
    std::printf("terminals=%zu vias=%zu traces=%zu planes=%zu\n",
                b.terminals.size(), b.vias.size(), b.traces.size(), b.planes.size());
    // Group terminals by (pos, net): THT fanout duplicates one pad per layer.
    std::map<std::tuple<long long,long long,int>, std::vector<int>> by_pos;
    for (std::size_t i = 0; i < b.terminals.size(); ++i) {
        const auto& t = b.terminals[i];
        by_pos[{t.pos.x, t.pos.y, (int)t.net}].push_back((int)i);
    }
    std::size_t dup_groups = 0, dup_extra = 0, maxg = 0;
    std::map<int,int> layer_hist;
    for (auto& [k, v] : by_pos) {
        if (v.size() < 2) continue;
        ++dup_groups;
        dup_extra += v.size() - 1;
        if ((int)v.size() > maxg) maxg = (int)v.size();
        layer_hist[(int)v.size()]++;
    }
    std::printf("distinct (pos,net) groups=%zu  dup_groups=%zu  extra_terminals=%zu  max_group=%zu\n",
                by_pos.size(), dup_groups, dup_extra, maxg);
    for (auto& [n, c] : layer_hist)
        std::printf("  group size %d: %d groups\n", n, c);
    // Which layers do duplicated groups span
    std::map<std::string,int> spans;
    for (auto& [k, v] : by_pos) {
        if (v.size() < 2) continue;
        std::vector<int> ls;
        for (int i : v) ls.push_back((int)b.terminals[i].layer);
        std::sort(ls.begin(), ls.end());
        std::string s;
        for (int l : ls) s += std::to_string(l);
        spans[s]++;
    }
    for (auto& [s, c] : spans) std::printf("  layers %s: %d groups\n", s.c_str(), c);
    return 0;
}
