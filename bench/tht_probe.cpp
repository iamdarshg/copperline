// Quantify the thru-hole fan-out duplication on a real board.
//
// src/kicad.cpp:386-393 rewrites a thru_hole pad's layer list to EVERY board
// layer and src/kicad.cpp:399-414 emits one Terminal per layer at the SAME
// (x_nm, y_nm). This probe measures how many terminal records that produces
// versus how many distinct physical pad positions exist, and (with --escape)
// how many of them the escape stage actually plans.
//
// Usage: tht_probe <board.kicad_pcb> [--escape]
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "router/board.h"
#include "router/escape.h"
#include "router/route_tree.h"
#include "router/rules.h"

using namespace copperline;

namespace {

// A fanned sibling set: one physical pad == one (position, component, pin,
// net, pad size) key. src/kicad.cpp copies every one of those fields
// verbatim, so this key collapses exactly the records the fan-out duplicated.
struct PadKey {
    Coord x = 0, y = 0;
    std::string component, pin;
    NetId net = -1;
    Coord w = 0, h = 0;
    bool operator<(const PadKey& o) const {
        return std::tie(x, y, component, pin, net, w, h) <
               std::tie(o.x, o.y, o.component, o.pin, o.net, o.w, o.h);
    }
};

struct PosKey {
    Coord x = 0, y = 0;
    bool operator<(const PosKey& o) const { return x < o.x || (x == o.x && y < o.y); }
};

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: %s <board.kicad_pcb> [--escape] [--detail]\n", argv[0]);
        return 2;
    }
    bool run_escape = false;
    bool detail = false;
    int escape_seconds = 180;
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--escape") run_escape = true;
        else if (a == "--detail") detail = true;
        else if (a.rfind("--escape-seconds=", 0) == 0)
            escape_seconds = std::atoi(a.c_str() + 17);
    }

    ImportResult res;
    try {
        res = import_board_auto(argv[1]);
    } catch (const std::exception& e) {
        std::printf("import failed: %s\n", e.what());
        return 2;
    }
    const Board& board = res.board;

    std::printf("board: %s\n", board.source_file.c_str());
    std::printf("layers=%zu nets=%zu terminals=%zu traces=%zu vias=%zu planes=%zu\n",
                board.layers.size(), board.nets.size(), board.terminals.size(),
                board.traces.size(), board.vias.size(), board.planes.size());
    for (const auto& w : res.warnings) std::printf("warning: %s\n", w.c_str());

    // ---- Q2a: terminals per distinct (x_nm, y_nm) position ----
    std::map<PosKey, int> per_pos;
    for (const auto& t : board.terminals) per_pos[{t.pos.x, t.pos.y}]++;
    std::printf("\n== positions ==\n");
    std::printf("total terminals        = %zu\n", board.terminals.size());
    std::printf("distinct (x_nm,y_nm)   = %zu\n", per_pos.size());

    std::map<int, int> hist;  // terminals-per-position -> #positions
    std::size_t at_multi = 0;    // terminals living at a >=2 position
    std::size_t pos_multi = 0;   // positions hosting >=2 terminals
    for (const auto& kv : per_pos) {
        hist[kv.second]++;
        if (kv.second >= 2) {
            pos_multi++;
            at_multi += static_cast<std::size_t>(kv.second);
        }
    }
    std::printf("terminals at >=2/pos   = %zu (%.1f%% of all)\n", at_multi,
                board.terminals.empty()
                    ? 0.0
                    : 100.0 * static_cast<double>(at_multi) /
                          static_cast<double>(board.terminals.size()));
    std::printf("positions with >=2     = %zu\n", pos_multi);
    std::printf("excess records         = %zu (terminals - positions)\n",
                board.terminals.size() - per_pos.size());

    std::printf("\n== terminals-per-position histogram (top 10) ==\n");
    std::vector<std::pair<int, int>> hv(hist.begin(), hist.end());
    std::sort(hv.begin(), hv.end(), [](const auto& a, const auto& b) {
        return a.first > b.first;  // widest fan-out first
    });
    for (std::size_t i = 0; i < hv.size() && i < 10; ++i)
        std::printf("  %2d terminals/pos : %6d positions  (%7d terminals)\n", hv[i].first,
                    hv[i].second, hv[i].first * hv[i].second);

    // ---- Q2b: collapse by the identity the importer actually copied ----
    std::map<PadKey, int> per_pad;
    for (const auto& t : board.terminals)
        per_pad[{t.pos.x, t.pos.y, t.component, t.pin, t.net, t.pad_w_nm, t.pad_h_nm}]++;
    std::printf("\n== physical pads (pos+component+pin+net+size key) ==\n");
    std::printf("physical pads          = %zu\n", per_pad.size());
    std::printf("inflation factor       = %.2fx\n",
                per_pad.empty() ? 0.0
                                : static_cast<double>(board.terminals.size()) /
                                      static_cast<double>(per_pad.size()));
    std::map<int, int> fhist;
    std::size_t fanned = 0;
    for (const auto& kv : per_pad) {
        fhist[kv.second]++;
        if (kv.second >= 2) fanned++;
    }
    std::printf("pads fanned to >=2 layers = %zu\n", fanned);
    std::vector<std::pair<int, int>> fv(fhist.begin(), fhist.end());
    std::sort(fv.begin(), fv.end(), [](const auto& a, const auto& b) {
        return a.first > b.first;
    });
    for (std::size_t i = 0; i < fv.size() && i < 10; ++i)
        std::printf("  %d layer(s)/pad : %6d pads\n", fv[i].first, fv[i].second);

    // ---- Q2c: layer histograms, fanned vs single-layer ----
    std::map<LayerId, int> by_layer;
    for (const auto& t : board.terminals) by_layer[t.layer]++;
    std::printf("\nterminals per layer:");
    for (const auto& kv : by_layer) std::printf(" L%d=%d", kv.first, kv.second);
    std::printf("\nboard.layers.size() = %zu (this is N in the fan-out loop)\n",
                board.layers.size());

    // ---- Q2d: the fan-out groups themselves ----
    // A group is one physical THT pad: identical position, component, pin,
    // net and size, one record per board layer. Anything with exactly
    // board.layers.size() members came from src/kicad.cpp:386-393.
    std::printf("\n== fan-out groups (one physical pad each) ==\n");
    std::size_t group_term = 0, groups_at_n = 0, widest = 0;
    std::map<LayerId, int> fanned_layer;
    int shown = 0;
    std::vector<std::pair<int, const PadKey*>> wide;
    for (const auto& kv : per_pad) {
        if (kv.second < 2) continue;
        group_term += static_cast<std::size_t>(kv.second);
        widest = std::max<std::size_t>(widest, static_cast<std::size_t>(kv.second));
        if (static_cast<std::size_t>(kv.second) == board.layers.size()) groups_at_n++;
        wide.emplace_back(kv.second, &kv.first);
    }
    std::sort(wide.begin(), wide.end(), [](const auto& a, const auto& b) {
        return a.first > b.first;
    });
    for (int i = 0; i < 6 && i < static_cast<int>(wide.size()); ++i) {
        const PadKey& k = *wide[i].second;
        std::printf("  %d records  %-6s %-4s net=%-4d  (%lld,%lld) nm  %.3fx%.3f mm\n",
                    wide[i].first, k.component.c_str(), k.pin.c_str(), k.net,
                    static_cast<long long>(k.x), static_cast<long long>(k.y),
                    nm_to_mm(k.w), nm_to_mm(k.h));
        shown++;
    }
    for (const auto& t : board.terminals)
        if (per_pad.at({t.pos.x, t.pos.y, t.component, t.pin, t.net, t.pad_w_nm,
                        t.pad_h_nm}) >= 2)
            fanned_layer[t.layer]++;
    std::printf("terminals in fan-out groups (>1 record) = %zu\n", group_term);
    std::printf("groups with exactly N=%zu records          = %zu\n", board.layers.size(),
                groups_at_n);
    std::printf("widest group                              = %zu\n", widest);
    std::printf("those terminals per layer:");
    for (const auto& kv : fanned_layer) std::printf(" L%d=%d", kv.first, kv.second);
    std::printf("\n");
    std::printf("excess records created by fan-out         = %zu\n",
                group_term - static_cast<std::size_t>(wide.size()));
    (void)shown;

    // Groups whose record count is NOT exactly N: these are the ones that do
    // not come from the unconditional fan-out loop, so they need naming.
    std::printf("\n== groups with 2..N-1 records (not the plain fan-out shape) ==\n");
    int odd = 0;
    for (const auto& kv : per_pad) {
        if (kv.second < 2 || static_cast<std::size_t>(kv.second) == board.layers.size()) continue;
        const PadKey& k = kv.first;
        std::printf("  %d records  %-6s pin=%-5s net=%-4d (%lld,%lld) %.3fx%.3f mm\n", kv.second,
                    k.component.c_str(), k.pin.c_str(), k.net, static_cast<long long>(k.x),
                    static_cast<long long>(k.y), nm_to_mm(k.w), nm_to_mm(k.h));
        for (const auto& t : board.terminals)
            if (t.pos.x == k.x && t.pos.y == k.y && t.component == k.component &&
                t.pin == k.pin && t.net == k.net && t.pad_w_nm == k.w && t.pad_h_nm == k.h)
                std::printf("        tid=%-4d L%d\n", (int)t.id, t.layer);
        odd++;
    }
    if (odd == 0) std::printf("  (none)\n");

    // ---- Q2e (--detail): every position hosting >=2 terminals ----
    // Separates genuine fan-out (same component+pin, all layers) from
    // coincidental stacking (different pins/pads sharing an (x,y)).
    if (detail) {
        std::printf("\n== every position with >=2 terminals ==\n");
        std::map<PosKey, std::vector<const Terminal*>> by_pos;
        for (const auto& t : board.terminals) by_pos[{t.pos.x, t.pos.y}].push_back(&t);
        int idx = 0;
        for (const auto& kv : by_pos) {
            if (kv.second.size() < 2) continue;
            std::printf("[%2d] (%lld,%lld) n=%zu\n", idx++,
                        static_cast<long long>(kv.first.x),
                        static_cast<long long>(kv.first.y), kv.second.size());
            for (const Terminal* t : kv.second)
                std::printf("      tid=%-4d net=%-4d L%d  %-6s %-5s %.3fx%.3f\n", (int)t->id,
                            (int)t->net, t->layer, t->component.c_str(), t->pin.c_str(),
                            nm_to_mm(t->pad_w_nm), nm_to_mm(t->pad_h_nm));
        }
    }

    // ---- Q3: fine-pitch grouping is per terminal, not per physical pad ----
    RuleResolver resolver = RuleResolver::defaults_for(board);
    ElectricalContext ctx;
    auto t0 = std::chrono::steady_clock::now();
    FinePitchDetector detector;
    std::vector<FinePitchFootprint> fps = detector.detect(board, resolver, ctx);
    const double detect_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::size_t members = 0, member_positions = 0;
    int flagged = 0;
    for (const auto& fp : fps) {
        members += fp.members.size();
        if (fp.is_fine_pitch) flagged++;
        std::map<PosKey, int> pos;
        for (TermId id : fp.members)
            if (const Terminal* t = board.find_terminal(id)) pos[{t->pos.x, t->pos.y}]++;
        member_positions += pos.size();
    }
    std::printf("\n== fine-pitch footprints (FinePitchDetector::detect) ==\n");
    std::printf("footprints=%zu flagged=%d detect=%.1f ms\n", fps.size(), flagged, detect_ms);
    std::printf("sum pad_count (members) = %zu\n", members);
    std::printf("sum distinct positions  = %zu\n", member_positions);
    std::printf("analysis-array inflation = %.2fx\n",
                member_positions == 0
                    ? 0.0
                    : static_cast<double>(members) / static_cast<double>(member_positions));

    // ---- Q3b (optional): run the real planner, bounded ----
    if (run_escape) {
        EscapeOptions eo;
        eo.threads = 0;
        eo.deadline = std::chrono::steady_clock::now() + std::chrono::seconds(escape_seconds);
        EscapePlanner planner(eo);
        auto t1 = std::chrono::steady_clock::now();
        EscapeResult esc = planner.plan(board, resolver, ctx);
        const double plan_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1)
                .count();
        std::size_t planned = 0, planned_pos = 0, viable = 0;
        std::map<PosKey, int> pp;
        for (const auto& fp : esc.footprints)
            for (const auto& p : fp.pads) {
                planned++;
                if (p.has_viable) viable++;
                if (const Terminal* t = board.find_terminal(p.terminal)) pp[{t->pos.x, t->pos.y}]++;
            }
        planned_pos = pp.size();
        std::printf("\n== escape planner (EscapePlanner::plan) ==\n");
        std::printf("plan time = %.1f ms  timed_out=%d\n", plan_ms, esc.timed_out ? 1 : 0);
        std::printf("pads_total=%d pads_escaped=%d pads_infeasible=%d already_poured=%d\n",
                    esc.pads_total, esc.pads_with_candidates, esc.pads_infeasible,
                    esc.pads_already_poured);
        std::printf("PadEscapeResult records = %zu over %zu distinct positions (%.2fx)\n",
                    planned, planned_pos,
                    planned_pos == 0 ? 0.0
                                     : static_cast<double>(planned) /
                                           static_cast<double>(planned_pos));
        std::printf("records with a viable candidate = %zu\n", viable);

        // Q3: are fanned siblings planned as independent escapes, and do they
        // get independent (possibly divergent) outcomes?
        {
            std::map<TermId, const PadEscapeResult*> by_tid;
            for (const auto& fp : esc.footprints)
                for (const auto& p : fp.pads) by_tid[p.terminal] = &p;
            int fo_groups = 0, fo_records = 0, mixed = 0, excess = 0;
            int all_viable = 0, none_viable = 0;
            for (const auto& kv : per_pad) {
                if (static_cast<std::size_t>(kv.second) < 2) continue;
                const PadKey& k = kv.first;
                std::vector<const PadEscapeResult*> rs;
                for (const auto& t : board.terminals)
                    if (t.pos.x == k.x && t.pos.y == k.y && t.component == k.component &&
                        t.pin == k.pin && t.net == k.net && t.pad_w_nm == k.w &&
                        t.pad_h_nm == k.h) {
                        auto it = by_tid.find(t.id);
                        if (it != by_tid.end()) rs.push_back(it->second);
                    }
                if (rs.size() < 2) continue;
                ++fo_groups;
                fo_records += static_cast<int>(rs.size());
                excess += static_cast<int>(rs.size()) - 1;
                int nv = 0;
                for (auto* r : rs) if (r->has_viable) ++nv;
                if (nv == 0) ++none_viable;
                else if (nv == static_cast<int>(rs.size())) ++all_viable;
                else ++mixed;
                if (detail) {
                    std::printf("  %-6s pin=%-5s net=%-4d n=%zu viable=%d/%zu  [",
                                k.component.c_str(), k.pin.c_str(), k.net, rs.size(), nv,
                                rs.size());
                    for (auto* r : rs) std::printf("L%d:%d ", (int)r->terminal, r->has_viable ? 1 : 0);
                    std::printf("]\n");
                }
            }
            std::printf("\n== Q3: fan-out pads in the escape plan ==\n");
            std::printf("fan-out groups planned      = %d  (%d PadEscapeResult records)\n",
                        fo_groups, fo_records);
            std::printf("redundant extra attempts    = %d  (records - physical pads)\n", excess);
            std::printf("groups all-viable=%d  none-viable=%d  MIXED=%d\n", all_viable,
                        none_viable, mixed);

            // How often did the real plan see zero legal exit sectors, split by
            // whether the pad belongs to a fan-out group?
            int fo_empty = 0, fo_n = 0, single_empty = 0, single_n = 0;
            std::map<std::string, int> reason_hist;
            std::set<TermId> fanout_tids;
            for (const auto& kv : per_pad) {
                if (static_cast<std::size_t>(kv.second) < 2) continue;
                const PadKey& k = kv.first;
                for (const auto& t : board.terminals)
                    if (t.pos.x == k.x && t.pos.y == k.y && t.component == k.component &&
                        t.pin == k.pin && t.net == k.net && t.pad_w_nm == k.w &&
                        t.pad_h_nm == k.h)
                        fanout_tids.insert(t.id);
            }
            for (const auto& fp : esc.footprints)
                for (const auto& p : fp.pads) {
                    const bool fo = fanout_tids.count(p.terminal) != 0;
                    if (fo) { ++fo_n; if (p.exit_sectors.empty()) ++fo_empty; }
                    else { ++single_n; if (p.exit_sectors.empty()) ++single_empty; }
                    if (!p.has_viable)
                        reason_hist[p.infeasibility.recorded ? p.infeasibility.reason
                                                             : "(unrecorded)"]++;
                }
            std::printf("fanned siblings with 0 legal exit sectors = %d/%d\n", fo_empty, fo_n);
            std::printf("single pads  with 0 legal exit sectors = %d/%d\n", single_empty,
                        single_n);
            std::printf("infeasibility reasons:\n");
            for (const auto& [r, c] : reason_hist)
                std::printf("    %-20s %d\n", r.c_str(), c);

            // Does the winning candidate for a fanned sibling carry a via, and
            // is that via AT the shared pad position? If so, one such via would
            // satisfy every sibling (see the connectivity result above).
            int cand_total = 0, cand_with_via = 0, via_at_pad = 0, via_elsewhere = 0;
            std::set<std::pair<long long, long long>> distinct_via_sites;
            for (const auto& fp : esc.footprints)
                for (const auto& p : fp.pads) {
                    if (fanout_tids.count(p.terminal) == 0) continue;
                    const Terminal* t = board.find_terminal(p.terminal);
                    for (const auto& c : p.candidates) {
                        ++cand_total;
                        if (c.vias.empty()) continue;
                        ++cand_with_via;
                        for (const auto& v : c.vias) {
                            distinct_via_sites.insert({v.pos.x, v.pos.y});
                            if (t && v.pos.x == t->pos.x && v.pos.y == t->pos.y) ++via_at_pad;
                            else ++via_elsewhere;
                        }
                    }
                }
            std::printf("fanned-sibling candidates = %d, of which carry a via = %d\n",
                        cand_total, cand_with_via);
            std::printf("  vias exactly AT the shared pad centre = %d\n", via_at_pad);
            std::printf("  vias elsewhere                        = %d\n", via_elsewhere);
            std::printf("  distinct via sites across all fanned candidates = %zu\n",
                        distinct_via_sites.size());

            // Do two siblings at the SAME (x,y) each commit a via at that same
            // site? Those are literally duplicated copper.
            {
                std::map<std::pair<long long, long long>, std::set<TermId>> site_terms;
                for (const auto& fp : esc.footprints)
                    for (const auto& p : fp.pads) {
                        if (fanout_tids.count(p.terminal) == 0) continue;
                        for (const auto& c : p.candidates)
                            for (const auto& v : c.vias)
                                site_terms[{v.pos.x, v.pos.y}].insert(p.terminal);
                }
                int sites_multi = 0, extra_dupes = 0;
                for (const auto& [site, terms] : site_terms) {
                    if (terms.size() < 2) continue;
                    ++sites_multi;
                    extra_dupes += static_cast<int>(terms.size()) - 1;
                }
                std::printf("  via sites claimed by >=2 sibling terminals = %d\n",
                            sites_multi);
                std::printf("  totally duplicated via placements         = %d\n",
                            extra_dupes);
            }
        }
    }
    // ---- sibling connectivity experiment (answers Q4 directly) ----
    // For every fan-out group (N records sharing pos+component+pin+net), ask
    // the router's own connectivity model whether the siblings are already in
    // one component, and whether a single all-layer via stub at that (x,y)
    // is what unites them.
    {
        std::printf("\n== sibling connectivity (route_tree::terminals_connected) ==\n");
        int groups = 0, split_groups = 0, via_united = 0;
        for (const auto& kv : per_pad) {
            if (static_cast<std::size_t>(kv.second) < 2) continue;
            const PadKey& k = kv.first;
            std::vector<TermId> sibs;
            for (const auto& t : board.terminals)
                if (t.pos.x == k.x && t.pos.y == k.y && t.component == k.component &&
                    t.pin == k.pin && t.net == k.net && t.pad_w_nm == k.w &&
                    t.pad_h_nm == k.h)
                    sibs.push_back(t.id);
            if (sibs.size() < 2) continue;
            ++groups;
            // Are all siblings already one component?
            bool all_conn = true;
            for (std::size_t i = 1; i < sibs.size(); ++i)
                if (!terminals_connected(board, k.net, sibs[0], sibs[i])) all_conn = false;
            if (!all_conn) ++split_groups;
            // Now add ONE all-layer via at the shared position and re-ask.
            Board probe = board;
            Via v;
            v.net = k.net;
            v.pos = {k.x, k.y};
            v.top_layer = probe.layers.front().id;
            v.bottom_layer = probe.layers.back().id;
            v.outer_d_nm = 600000;
            v.hole_d_nm = 300000;
            probe.vias.push_back(v);
            bool united = true;
            for (std::size_t i = 1; i < sibs.size(); ++i)
                if (!terminals_connected(probe, k.net, sibs[0], sibs[i])) united = false;
            if (united && !all_conn) ++via_united;
            if (detail)
                std::printf("  %-6s pin=%-5s net=%-4d n=%zu  connected_before=%d  "
                            "connected_with_1via=%d\n",
                            k.component.c_str(), k.pin.c_str(), k.net, sibs.size(),
                            all_conn ? 1 : 0, united ? 1 : 0);
        }
        std::printf("fan-out groups checked      = %d\n", groups);
        std::printf("groups NOT already connected = %d  (each needs its own stub)\n",
                    split_groups);
        std::printf("groups a single all-layer via unites = %d\n", via_united);
    }

    // ---- do fanned siblings get DIFFERENT legal-exit geometry? ----
    // legal_exit_sectors is the only per-sibling geometric input that differs by
    // layer, so if siblings diverge here the escape work is genuinely per-sibling.
    {
        std::printf("\n== per-sibling legal_exit_sectors divergence ==\n");
        FinePitchDetector det;
        std::vector<FinePitchFootprint> fps = det.detect(board, resolver, ctx);
        std::map<TermId, const FinePitchFootprint*> fp_of;
        for (const auto& fp : fps)
            for (TermId t : fp.members) fp_of[t] = &fp;
        int grp = 0, same = 0, diff = 0, empty_all = 0;
        for (const auto& kv : per_pad) {
            if (static_cast<std::size_t>(kv.second) < 2) continue;
            const PadKey& k = kv.first;
            std::vector<TermId> sibs;
            for (const auto& t : board.terminals)
                if (t.pos.x == k.x && t.pos.y == k.y && t.component == k.component &&
                    t.pin == k.pin && t.net == k.net && t.pad_w_nm == k.w &&
                    t.pad_h_nm == k.h)
                    sibs.push_back(t.id);
            if (sibs.size() < 2) continue;
            ++grp;
            std::vector<std::vector<int>> got;
            for (TermId tid : sibs) {
                auto it = fp_of.find(tid);
                if (it == fp_of.end()) { got.push_back({}); continue; }
                const Terminal* t = board.find_terminal(tid);
                Coord w = resolver.requiredTraceWidth(t->net, t->layer, ctx, nullptr);
                got.push_back(legal_exit_sectors(board, resolver, ctx, *it->second, tid, w,
                                                 nullptr, nullptr));
            }
            bool all_same = true, all_empty = true;
            for (std::size_t i = 0; i < got.size(); ++i) {
                if (!got[i].empty()) all_empty = false;
                if (i && got[i] != got[0]) all_same = false;
            }
            if (all_empty) ++empty_all;
            if (all_same) ++same; else ++diff;
            if (detail) {
                std::printf("  %-6s pin=%-5s net=%-4d n=%zu identical=%d\n",
                            k.component.c_str(), k.pin.c_str(), k.net, sibs.size(),
                            all_same ? 1 : 0);
                for (std::size_t i = 0; i < sibs.size(); ++i) {
                    std::printf("      tid=%-4d L%d sectors=", (int)sibs[i],
                                (int)board.find_terminal(sibs[i])->layer);
                    for (int s : got[i]) std::printf("%d", s);
                    std::printf("%s\n", got[i].empty() ? "(none)" : "");
                }
            }
        }
        std::printf("groups inspected = %d\n", grp);
        std::printf("  siblings IDENTICAL exit sectors = %d\n", same);
        std::printf("  siblings DIVERGENT exit sectors = %d\n", diff);
        std::printf("  groups where every sibling had zero sectors = %d\n", empty_all);

        // Controlled experiment: same-net clearance and sibling self-blocking.
        {
            std::printf("\n== same-net clearance + sibling self-blocking ==\n");
            std::string src;
            Coord ss = resolver.requiredClearance(55, 55, 0, ctx, &src);
            std::printf("requiredClearance(net55, net55) = %lld nm (%.4f mm) src=%s\n",
                        (long long)ss, nm_to_mm(ss), src.c_str());
            std::string src2;
            Coord sf = resolver.requiredClearance(55, 79, 0, ctx, &src2);
            std::printf("requiredClearance(net55, net79) = %lld nm (%.4f mm) src=%s\n",
                        (long long)sf, nm_to_mm(sf), src2.c_str());

            // Take one fan-out group, plan its sectors on the real board, then on
            // a copy of the board with the OTHER siblings deleted.
            for (const auto& kv : per_pad) {
                if (static_cast<std::size_t>(kv.second) < 2) continue;
                const PadKey& k = kv.first;
                std::vector<TermId> sibs;
                for (const auto& t : board.terminals)
                    if (t.pos.x == k.x && t.pos.y == k.y && t.component == k.component &&
                        t.pin == k.pin && t.net == k.net && t.pad_w_nm == k.w &&
                        t.pad_h_nm == k.h)
                        sibs.push_back(t.id);
                if (sibs.size() < 2) continue;
                Board trimmed;
                {
                    std::vector<TermId> keep = sibs;
                    std::sort(keep.begin(), keep.end());
                    std::map<TermId, TermId> remap;
                    Board b2 = board;
                    b2.terminals.clear();
                    for (TermId old : board.find_net(k.net)->terminals) (void)old;
                    std::set<TermId> drop(sibs.begin(), sibs.end());
                    for (const auto& t : board.terminals) {
                        if (drop.count(t.id) && t.id != keep.front()) continue;
                        b2.terminals.push_back(t);
                    }
                    for (auto& n : b2.nets) {
                        std::vector<TermId> nt;
                        for (TermId x : n.terminals)
                            if (!drop.count(x) || x == keep.front()) nt.push_back(x);
                        n.terminals = nt;
                    }
                    trimmed = std::move(b2);
                }
                RuleResolver r2 = RuleResolver::defaults_for(trimmed);
                FinePitchDetector det2;
                std::vector<FinePitchFootprint> fps2 = det2.detect(trimmed, r2, ctx);
                const FinePitchFootprint* f2 = nullptr;
                for (const auto& f : fps2) {
                    for (TermId t : f.members)
                        if (t == sibs[0]) f2 = &f;
                }
                std::vector<int> before, after;
                {
                    auto it = fp_of.find(sibs[0]);
                    const Terminal* t = board.find_terminal(sibs[0]);
                    Coord w = resolver.requiredTraceWidth(t->net, t->layer, ctx, nullptr);
                    if (it != fp_of.end())
                        before = legal_exit_sectors(board, resolver, ctx, *it->second,
                                                    sibs[0], w, nullptr, nullptr);
                    if (f2) {
                        const Terminal* t2 = trimmed.find_terminal(sibs[0]);
                        Coord w2 = r2.requiredTraceWidth(t2->net, t2->layer, ctx, nullptr);
                        after = legal_exit_sectors(trimmed, r2, ctx, *f2, sibs[0], w2,
                                                   nullptr, nullptr);
                    }
                }
                std::printf("sample group %s pin=%s net=%d (%zu records):\n",
                            k.component.c_str(), k.pin.c_str(), k.net, sibs.size());
                std::printf("  tid=%d alone-on-board-after-trim: sectors=", (int)sibs[0]);
                for (int s : after) std::printf("%d", s);
                std::printf("%s (%zu)\n", after.empty() ? "(none)" : "", after.size());
                std::printf("  tid=%d with all %zu siblings present: sectors=", (int)sibs[0],
                            sibs.size());
                for (int s : before) std::printf("%d", s);
                std::printf("%s (%zu)\n", before.empty() ? "(none)" : "", before.size());
                std::printf("  => siblings %s the sector set\n",
                            before.size() < after.size()
                                ? "SUPPRESS"
                                : (before == after ? "do not change" : "change"));
                break;
            }
        }
    }
    return 0;
}
