#include "router/board.h"
#include "router/json.h"
#include <cstdio>
#include <map>
#include <set>
#include <string>
using namespace copperline;
int main(int argc, char** argv) {
    ImportResult ir = import_board_auto(argv[1]);
    const Board& b = ir.board;
    // read unresolved terminal ids from the report
    std::string txt;
    { FILE* f = fopen(argv[2], "rb"); if (!f) return 2; char buf[65536]; size_t n;
      while ((n = fread(buf,1,sizeof buf,f)) > 0) txt.append(buf, n); fclose(f); }
    JsonValue root = parse_json(txt);
    const JsonValue* esc = root.find("escape");
    if (!esc) { std::printf("no escape\n"); return 2; }
    const JsonValue* ut = esc->find("unresolved_terminals");
    if (!ut) { std::printf("no unresolved\n"); return 2; }
    std::map<std::string,int> bynet;
    std::map<std::string,int> seq;
    int total = 0;
    for (const auto& v : ut->as_array()) {
        int id = (int)v.as_number();
        ++total;
        const Terminal* t = nullptr;
        for (const auto& tt : b.terminals) if (tt.id == id) { t = &tt; break; }
        if (!t) { bynet["<missing>"]++; continue; }
        const NetInfo* n = b.find_net(t->net);
        bynet[n ? n->name : "?"]++;
        if (t->component.size()) seq[t->component]++;
    }
    std::printf("unresolved=%d distinct_nets=%zu\n", total, bynet.size());
    for (const auto& [k,v] : bynet) std::printf("  net %-32s %d\n", k.c_str(), v);
    std::printf("--- top components ---\n");
    std::map<int,std::string> top;
    for (const auto& [k,v] : seq) top[v] = k;
    int shown = 0;
    for (auto it = top.rbegin(); it != top.rend() && shown < 15; ++it, ++shown)
        std::printf("  %-16s %d\n", it->second.c_str(), it->first);
    return 0;
}


