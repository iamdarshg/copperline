#include "router/board.h"
#include "router/json.h"
#include <cstdio>
#include <map>
#include <string>
using namespace copperline;
int main(int argc, char** argv) {
    ImportResult ir = import_board_auto(argv[1]);
    const Board& b = ir.board;
    std::map<NetId,int> pins;
    for (const auto& t : b.terminals) pins[t.net]++;
    int nets_single = 0, terms_single = 0, nets_multi = 0, terms_multi = 0;
    for (const auto& [n,c] : pins) { if (c <= 1) { nets_single++; terms_single += c; } else { nets_multi++; terms_multi += c; } }
    std::printf("nets=%zu  single-pin nets=%d (terms=%d)   multi-pin nets=%d (terms=%d)\n",
                pins.size(), nets_single, terms_single, nets_multi, terms_multi);
    // how many single-pin terminals are actually in the pour-covered GND etc
    std::string txt;
    { FILE* f = fopen(argv[2], "rb"); if (!f) return 2; char buf[65536]; size_t n;
      while ((n = fread(buf,1,sizeof buf,f)) > 0) txt.append(buf, n); fclose(f); }
    JsonValue root = parse_json(txt);
    const JsonValue* esc = root.find("escape");
    const JsonValue* ut = esc->find("unresolved_terminals");
    int unres_single = 0, unres_multi = 0, unres_single_terms = 0;
    for (const auto& v : ut->as_array()) {
        int id = (int)v.as_number();
        for (const auto& t : b.terminals) if (t.id == id) {
            if (pins[t.net] <= 1) { unres_single++; unres_single_terms += pins[t.net]; }
            else unres_multi++;
            break;
        }
    }
    std::printf("unresolved=%zu  on single-pin nets=%d  on multi-pin nets=%d\n",
                ut->as_array().size(), unres_single, unres_multi);
    return 0;
}
