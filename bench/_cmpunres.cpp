#include "router/board.h"
#include "router/json.h"
#include <cstdio>
#include <map>
#include <set>
#include <string>
using namespace copperline;
static std::set<int> load_unres(const char* path) {
    std::set<int> s;
    std::string txt;
    FILE* f = fopen(path, "rb"); if (!f) return s;
    char buf[65536]; size_t n;
    while ((n = fread(buf,1,sizeof buf,f)) > 0) txt.append(buf, n);
    fclose(f);
    JsonValue root = parse_json(txt);
    const JsonValue* esc = root.find("escape");
    const JsonValue* ut = esc->find("unresolved_terminals");
    for (const auto& v : ut->as_array()) s.insert((int)v.as_number());
    return s;
}
int main(int argc, char** argv) {
    ImportResult ir = import_board_auto(argv[1]);
    const Board& b = ir.board;
    std::map<NetId,int> pins;
    for (const auto& t : b.terminals) pins[t.net]++;
    auto a = load_unres(argv[2]);
    auto c = load_unres(argv[3]);
    std::printf("p2 unresolved=%zu  p4 unresolved=%zu  identical=%d\n", a.size(), c.size(), a==c);
    int single = 0;
    for (int id : c) {
        for (const auto& t : b.terminals) if ((int)t.id == id) { if (pins[t.net] <= 1) ++single; break; }
    }
    std::printf("p4 unresolved on single-pin nets=%d\n", single);
    // layer/THT spread of those single-pin unresolved pads
    std::map<int,int> lay;
    std::map<std::string,int> comp;
    for (int id : c) {
        for (const auto& t : b.terminals) if ((int)t.id == id) {
            if (pins[t.net] <= 1) { lay[t.layer]++; comp[t.component]++; }
            break;
        }
    }
    std::printf("by layer:"); for (auto& [k,v] : lay) std::printf(" L%d=%d", k, v); std::printf("\n");
    std::printf("by component:"); for (auto& [k,v] : comp) std::printf(" %s=%d", k.c_str(), v); std::printf("\n");
    return 0;
}
