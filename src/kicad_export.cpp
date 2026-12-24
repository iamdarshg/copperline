// Copperline: KiCad .kicad_pcb exporter (round-trip writer).
//
// Implements board_to_kicad_pcb (declared in router/board.h). The writer
// is the exact inverse of KicadPcbImporter for everything the importer
// models, so `router route board.kicad_pcb --output routed.kicad_pcb`
// followed by `router verify routed.kicad_pcb` passes, and
// import -> export -> re-import preserves nets/pads/tracks/vias/zones.
#include "router/board.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <sstream>

namespace copperline {
namespace {

std::string mm_str(Coord nm) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.6f", nm_to_mm(nm));
    return buf;
}

std::string esc(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (c == '"') out += "\\\"";
        else out += c;
    }
    return out;
}

// KiCad 9 requires UUIDs for board items; the old synthetic `(tstamp cl-N)`
// identifiers were accepted by Copperline's own importer but make kicad-cli
// refuse the exported board. Use a deterministic, valid RFC-4122-shaped UUID
// namespace plus the export-local monotonically increasing item id. IDs are
// unique within the exported board and stable for identical board ordering.
std::string item_uuid(std::size_t id) {
    char buf[40];
    std::snprintf(buf, sizeof(buf), "00000000-0000-4000-8000-%012llx",
                  static_cast<unsigned long long>(id));
    return buf;
}

std::string sanitize_class(const std::string& s) {
    std::string out;
    for (char c : s) {
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
            c == '_')
            out += c;
        else out += '_';
    }
    if (out.empty()) out = "NET";
    return out;
}

struct PadKey {
    std::string comp;
    std::string pin;
    Point pos{};
    Coord w = 0, h = 0;
    bool operator<(const PadKey& o) const {
        if (comp != o.comp) return comp < o.comp;
        if (pin != o.pin) return pin < o.pin;
        if (pos < o.pos || o.pos < pos) return pos < o.pos;
        if (w != o.w) return w < o.w;
        return h < o.h;
    }
};

}  // namespace

std::string board_to_kicad_pcb(const Board& board) {
    return board_to_kicad_pcb(board, KicadWriteOptions{});
}

std::string board_to_kicad_pcb(const Board& board, const KicadWriteOptions& opts) {
    std::ostringstream os;
    std::map<LayerId, std::string> layer_name;
    for (const auto& l : board.layers) layer_name[l.id] = l.name;

    auto layer_of = [&](LayerId id) -> std::string {
        auto it = layer_name.find(id);
        return it == layer_name.end() ? ("L" + std::to_string(id)) : it->second;
    };

    // KiCad net numbers: 0 = unconnected, board nets in id order from 1.
    std::vector<const NetInfo*> nets;
    for (const auto& n : board.nets) nets.push_back(&n);
    std::sort(nets.begin(), nets.end(),
              [](const NetInfo* a, const NetInfo* b) { return a->id < b->id; });
    std::map<NetId, int> net_num;
    for (std::size_t i = 0; i < nets.size(); ++i) net_num[nets[i]->id] = static_cast<int>(i) + 1;

    os << "(kicad_pcb (version 20230101) (generator copperline) (general)\n";
    os << "  (paper \"A4\")\n";
    os << "  (layers\n";
    // KiCad layer numbering is NOT dense. F.Cu is always 0, B.Cu is always 31,
    // and inner copper layers take EVEN ids 2..30 in stack order. Emitting a
    // dense 0..N-1 index instead -- which this did -- puts B.Cu at N-1, an
    // illegal inner position, and kicad-cli rejects the whole file with a bare
    // "Failed to load board".
    //
    // Measured on microarch, the only 8-layer board here: its input declares
    //   F.Cu=0 In1=4 In2=6 In3=8 In4=10 In5=12 In6=14 B.Cu=2
    // and the export wrote 0..7 with B.Cu=7, so the board would not load at
    // all. 2- and 4-layer boards happened to survive because N-1 landed on a
    // legal slot (B.Cu=3, 6-inner... ) -- which is why this went unnoticed
    // until a board with more layers than that was exported.
    const std::size_t n_layers = board.layers.size();
    for (std::size_t i = 0; i < n_layers; ++i) {
        int lid;
        if (i == 0) {
            lid = 0;                                    // F.Cu
        } else if (i + 1 == n_layers) {
            lid = 31;                                   // B.Cu
        } else if (i <= 15) {
            lid = static_cast<int>(2 * i);               // inner: 2,4,...,30
        } else {
            lid = 31;  // absurd stack; keep it loadable rather than overflow
        }
        os << "    (" << lid << " \"" << esc(board.layers[i].name) << "\" signal)\n";
    }
    // KiCad needs an EVEN number of copper layers; a 3-layer stack is rejected
    // outright ("Failed to load board"). Insist on evenness by giving the user a
    // diagnosable warning rather than silently writing an unloadable board.
    if (n_layers >= 3 && (n_layers % 2) == 1) {
        std::fprintf(stderr,
                     "warn: exporting a %zu-layer stack; KiCad requires an even "
                     "copper count and may refuse this board\n",
                     n_layers);
    }
    os << "  )\n";
    os << "  (setup)\n";
    os << "  (net 0 \"\")\n";
    for (const NetInfo* n : nets) os << "  (net " << net_num[n->id] << " \"" << esc(n->name) << "\")\n";

    // Net classes: Default from board defaults; per-net classes for nets
    // carrying explicit width/clearance floors (re-import restores them).
    os << "  (net_class \"Default\" \"\" (clearance " << mm_str(board.defaults.clearance_nm)
       << ") (trace_width " << mm_str(board.defaults.trace_width_nm) << ") (via_dia "
       << mm_str(board.defaults.via_outer_nm) << ") (via_drill "
       << mm_str(board.defaults.via_hole_nm) << ")";
    // Do not append bare net-name atoms here. KiCad 9 rejects them in the
    // Default net_class (legacy parser tolerated them, but they are not valid
    // class members in this syntax); the Default class is global by definition.
    os << ")\n";
    for (const NetInfo* n : nets) {
        if (!n->has_min_width && !n->has_min_clearance) continue;
        Coord c = n->has_min_clearance ? n->min_clearance_nm : board.defaults.clearance_nm;
        // Issue #64: emit `trace_width` ONLY when the net carries a real floor.
        // Our KiCad importer reads a class `trace_width` back as a hard
        // MINIMUM (NetInfo::has_min_width), while in KiCad it is only the
        // interactive-routing default. Writing `board.defaults.trace_width_nm`
        // into a class that exists purely for its CLEARANCE therefore invented
        // a 0.20 mm floor on every patterned net of the 8-layer microarch
        // board (which draws 0.09 mm signal copper and declares
        // min_track_width 0.09): the routed file re-verified with 347
        // `trace width 0.090000mm below 0.200000mm required for net ...`
        // violations that neither the input board nor KiCad reports. Omitting
        // the atom leaves the class without a width floor on re-import, which
        // is exactly the state the input was in.
        os << "  (net_class \"Copperline_" << sanitize_class(n->name) << "\" \"" << esc(n->name)
           << "\" (clearance " << mm_str(c) << ")";
        if (n->has_min_width)
            os << " (trace_width " << mm_str(n->min_width_nm) << ")";
        os << " (via_dia " << mm_str(board.defaults.via_outer_nm) << ") (via_drill "
           << mm_str(board.defaults.via_hole_nm) << "))\n";
    }

    // ---- footprints: group terminals by component ----
    // Collapse (component, pin, pos, size) fans across layers into one
    // thru-hole pad; single-layer pads stay smd.
    std::map<std::string, std::vector<const Terminal*>> fps;
    std::map<std::string, std::vector<const Terminal*>> virtual_fp;  // per net
    for (const auto& t : board.terminals) {
        if (t.component.empty())
            virtual_fp[board.find_net(t.net) ? board.find_net(t.net)->name : ("N" +
                                                                              std::to_string(
                                                                                  t.net))]
                .push_back(&t);
        else
            fps[t.component].push_back(&t);
    }
    // Issue #65: netless pads ride along in the same footprint they came from, so
    // the emitted land pattern matches the source. They carry net 0 on output.
    for (const auto& t : board.mechanical_pads) {
        if (!t.component.empty()) fps[t.component].push_back(&t);
    }
    std::size_t tstamp = 1;
    auto emit_footprint = [&](const std::string& ref, std::vector<const Terminal*> terms) {
        std::sort(terms.begin(), terms.end(), [](const Terminal* a, const Terminal* b) {
            if (a->pin != b->pin) return a->pin < b->pin;
            if (a->layer != b->layer) return a->layer < b->layer;
            return a->id < b->id;
        });
        // Merge same (pin, pos, size) across layers -> thru-hole.
        //
        // Issue #61: the merge key and the emitted pad MUST carry the true pad
        // shape, rotation and corner radius. This writer used to emit every pad
        // as `rect` with no rotation, which silently inflated a 0.25 mm
        // roundrect on a 0.40 mm BGA pitch into a full square. Measured on
        // drone-arm main: the router reported COMPLETE and its own verifier
        // reported 0 violations, but re-verifying the EMITTED file found 211
        // clearance violations, all of them pad-vs-copper (152 pad/trace, 40
        // pad/pad, 18 pad/via, 1 trace/via) and all attributable to the square
        // approximation of round pads. The board the router reasoned about was
        // legal; the board it wrote out was not.
        struct Merged {
            std::string pin;
            std::string component;  // owning reference, for the footprint library id
            NetId net = -1;
            Point pos{};
            Coord w = 0, h = 0;
            PadShape shape = PadShape::kRect;
            double rot = 0.0;
            Coord corner_r = 0;
            Coord hole = 0;  // Issue #65: drill diameter for thru-hole pads
            // Issue #66: slot shape + second dimension, so an oval drill is not
            // flattened to a circle on the way out.
            Coord hole_h = 0;
            bool hole_is_slot = false;
            int copper_mode = 0;  // pad-level (zone_connect N)
            bool pad_is_heatsink = false;
            bool non_plated = false;  // authored np_thru_hole
            std::vector<LayerId> layers;
        };
        std::vector<Merged> merged;
        // Issue #65: a pad with no pin NUMBER still needs a stable identity for
        // the cross-layer merge. This loop used to compare `m.pin` against the
        // raw `t->pin`, but the fallback name is synthesised as "P<id>" inside
        // the insert branch -- so for every anonymous pad the comparison saw
        // "P123" vs "" and never joined. That left one pad per copper layer for
        // THT pads whose pin string is empty (measured on the issue #65 board:
        // J401 58 terminals -> 16 pads, U301 119 -> 56, U203 43 -> 15, J1301
        // 32 -> 4).
        //
        // The key must be the RAW pin, not the synthesised name: a fanned
        // thru-hole pad gets a fresh Terminal::id per layer, so keying on the id
        // makes every fan copy unique and the merge can never fire (measured:
        // that variant emitted 1983 pads for a board with 1878). Two pads that
        // share an empty pin AND position AND size AND shape AND rotation are
        // the same physical pad, which is exactly what the merge should join.
        // The display name is derived separately at emit time.
        auto pin_key = [](const Terminal* t) { return t->pin; };
        for (const Terminal* t : terms) {
            bool joined = false;
            for (auto& m : merged) {
                // A HOLELESS pad cannot be one physical item split across layers.
                //
                // The merge below exists to recombine the fan copies our importer
                // creates for a through-hole land (one Terminal per copper layer,
                // same hole, same barrel). A pad with NO hole is not a barrel: the
                // F.Cu and B.Cu records are two separate physical pads that merely
                // share a pin number -- which is exactly how this board draws the
                // GND shell halves of J50 (each side declared as its own
                // `(layers "F.Cu" ...)` / `(layers "B.Cu" ...)` record).
                //
                // Fusing them produced a single `smd` pad carrying
                // `(layers "F.Cu" "B.Cu")`, and KiCad rejects that combination:
                // 27 `padstack` rows on code-sdr reading "Padstack is
                // questionable (SMD pad has copper on both sides of the board)",
                // e.g. "Pad 2 [GND] of J50". An SMD aperture is by definition
                // single-sided; only a plated barrel may reach both sides.
                //
                // Keeping holeless copies apart restores the authored geometry
                // without touching through-hole merging, which is what the fan
                // recombine was written for.
                if (m.hole == 0 && t->hole_d_nm == 0) {
                    const bool a_front = m.layers.front() == board.layers.front().id;
                    const bool b_front = t->layer == board.layers.front().id;
                    if (a_front != b_front) continue;  // opposite sides: not one pad
                }
                if (m.pin == pin_key(t) && m.pos == t->pos && m.w == t->pad_w_nm &&
                    m.h == t->pad_h_nm && m.shape == t->shape &&
                    m.rot == t->rotation_deg && m.corner_r == t->corner_r_nm &&
                    m.hole == t->hole_d_nm && m.hole_is_slot == t->hole_is_slot &&
                    m.hole_h == t->hole_h_nm && m.copper_mode == t->copper_mode &&
                    m.pad_is_heatsink == t->pad_is_heatsink &&
                    m.non_plated == t->non_plated) {
                    if (std::find(m.layers.begin(), m.layers.end(), t->layer) ==
                        m.layers.end())
                        m.layers.push_back(t->layer);
                    joined = true;
                    break;
                }
            }
            if (!joined) {
                Merged m;
                m.pin = pin_key(t);
                m.component = t->component;
                m.net = t->net;
                m.pos = t->pos;
                m.w = t->pad_w_nm;
                m.h = t->pad_h_nm;
                m.shape = t->shape;
                m.rot = t->rotation_deg;
                m.corner_r = t->corner_r_nm;
                m.hole = t->hole_d_nm;
                // Issue #66: the barrel width alone cannot express a slot.
                m.hole_h = t->hole_h_nm;
                m.hole_is_slot = t->hole_is_slot;
                m.copper_mode = t->copper_mode;
                m.pad_is_heatsink = t->pad_is_heatsink;
                m.non_plated = t->non_plated;
                m.layers.push_back(t->layer);
                merged.push_back(m);
            }
        }
        std::sort(merged.begin(), merged.end(), [](const Merged& a, const Merged& b) {
            if (a.pin != b.pin) return a.pin < b.pin;
            // Issue #65: anonymous pads all key on the empty pin, and std::sort
            // is not stable, so without a positional tie-break the emitted pad
            // order would vary between runs on identical input.
            if (a.pos.x != b.pos.x) return a.pos.x < b.pos.x;
            if (a.pos.y != b.pos.y) return a.pos.y < b.pos.y;
            return a.w < b.w;
        });
        // Prefer the AUTHORED footprint origin. Falling back to a pad position
        // was harmless while no footprint-internal geometry was emitted, but it
        // displaces every restored silk/courtyard item: on edf-esc a pad origin
        // turned 81 `courtyards_overlap` errors into 111.
        Point org = merged.empty() ? Point{0, 0} : merged.front().pos;
        if (!merged.empty()) {
            auto og = board.component_origin.find(merged.front().component);
            if (og != board.component_origin.end()) org = og->second;
        }
        std::string fplayer = "F.Cu";
        if (!merged.empty()) fplayer = layer_of(merged.front().layers.front());
        // Reproduce the authored library id, INCLUDING an empty one. Stamping every
        // footprint with an invented library made kicad-cli emit one "library not
        // configured" row per footprint (199 of 725 on the esc-power routed
        // board) -- a writer artifact reported as a board defect. 148 of that
        // board's 224 footprints are authored `(footprint "" ...)`, so "empty" is
        // a value to preserve, not a gap to fill: emitting the empty string is
        // what keeps those parts library-free exactly as the input had them.
        std::string fp_lib = "Copperline:PAD";
        if (!merged.empty()) {
            auto cf = board.component_footprint.find(merged.front().component);
            if (cf != board.component_footprint.end()) fp_lib = cf->second;
        }
        os << "  (footprint \"" << esc(fp_lib) << "\" (layer \"" << esc(fplayer) << "\") (uuid \""
           << item_uuid(tstamp++) << "\") (at " << mm_str(org.x) << " " << mm_str(org.y) << ")\n";
        // Issue #65: these synthetic footprints sit ON TOP of real copper, so
        // silk here guarantees silk_over_copper / silk_overlap / silk_edge_clearance
        // against whatever the footprint's pads belong to (measured: 199 + 199 +
        // 39 = 437 DRC errors purely from two text items). Fabrication text does
        // not need silk; keep it on F.Fab and hidden.
        os << "    (fp_text reference \"" << esc(ref)
           << "\" (at 0 -1.5) (layer \"F.Fab\") hide)\n";
        os << "    (fp_text value \"copperline\" (at 0 1.5) (layer \"F.Fab\") hide)\n";
        // Restore the footprint's own graphics: silk, fab and COURTYARD. The
        // router never touches these, so they are carried through verbatim.
        //
        // Dropping them was not cosmetic. A footprint with no courtyard is
        // invisible to DRC, so an export reported FEWER violations than its
        // input for reasons unrelated to copper: measured on edf-esc, a pure
        // import->export turned 81 `courtyards_overlap` errors and 80
        // `silk_over_copper` warnings into 0 by deleting the geometry, while
        // real copper errors rose 74 -> 93.
        if (opts.emit_footprint_graphics && !merged.empty()) {
            auto gx = board.component_graphics.find(merged.front().component);
            if (gx != board.component_graphics.end() && !gx->second.empty())
                os << gx->second << "\n";
        }
        // Issue #65: an anonymous pad keys on the empty pin, so give it a stable
        // display name here (its index in the sorted merge list) rather than a
        // per-Terminal id that changes with layer fan-out.
        std::map<std::string, int> anon_seen;
        for (const auto& m : merged) {
            auto nit = net_num.find(m.net);
            int nnum = nit == net_num.end() ? 0 : nit->second;
            const NetInfo* ni = board.find_net(m.net);
            std::string nname = ni ? ni->name : "";
            // Issue #65: a pad with no net must omit the `(net ...)` atom
            // entirely. KiCad writes netless pads that way, and our own importer
            // reads `(net 0 "")` as "unconnected" but KiCad itself renders it as
            // an empty-named net rather than no net.
            const bool has_net = m.net >= 0 && nnum != 0;
            std::string net_atom;
            if (has_net) {
                net_atom = " (net " + std::to_string(nnum) + " \"" + esc(nname) + "\")";
            }
            // Issue #65: a thru-hole pad MUST carry its drill or KiCad rejects
            // the padstack ("PTH pad hole size must be larger than 0.000004 mm").
            // Issue #66: a slotted drill must be written back as
            // `(drill oval <w> <h>)`. Emitting the flattened `(drill <w>)`
            // silently converted every oval slot to a round hole, losing the
            // slot length and making connector/mechanical pads unbuildable.
            std::string drill_atom;
            if (m.hole > 0) {
                if (m.hole_is_slot && m.hole_h > 0 && m.hole_h != m.hole)
                    drill_atom = " (drill oval " + std::string(mm_str(m.hole)) + " " +
                                 std::string(mm_str(m.hole_h)) + ")";
                else
                    drill_atom = " (drill " + std::string(mm_str(m.hole)) + ")";
            }
            // Pad-level pour attach mode must be reproduced or KiCad refills
            // the pad with a thermal relief: `(zone_connect 2)` (solid) turned
            // into spokes changes which pads the pour reaches.
            std::string hs_atom;
            if (m.pad_is_heatsink) hs_atom = " (property pad_prop_heatsink)";
            std::string zc_atom;
            if (m.copper_mode > 0)
                zc_atom = " (zone_connect " + std::to_string(m.copper_mode) + ")";
            std::string pad_name = m.pin;
            if (pad_name.empty()) pad_name = "P" + std::to_string(++anon_seen[""]);
            double px = nm_to_mm(m.pos.x - org.x), py = nm_to_mm(m.pos.y - org.y);
            char xb[64], yb[64];
            std::snprintf(xb, sizeof(xb), "%.6f", px);
            std::snprintf(yb, sizeof(yb), "%.6f", py);
            std::sort(const_cast<std::vector<LayerId>&>(m.layers).begin(),
                      const_cast<std::vector<LayerId>&>(m.layers).end());
            // True KiCad pad shape keyword, plus the angle/rounding atoms KiCad
            // needs to reproduce the geometry the router reasoned about.
            const char* shape_kw = "rect";
            switch (m.shape) {
                case PadShape::kCircle: shape_kw = "circle"; break;
                case PadShape::kOval: shape_kw = "oval"; break;
                case PadShape::kRoundRect: shape_kw = "roundrect"; break;
                case PadShape::kRect: shape_kw = "rect"; break;
            }
            // KiCad pad angles are degrees, any multiple of 90 is legal; emit
            // only when non-zero so unrotated pads stay byte-stable.
            std::string rot_atom;
            {
                double norm = m.rot;
                while (norm >= 360.0) norm -= 360.0;
                while (norm < 0.0) norm += 360.0;
                if (std::abs(norm) > 1e-9) {
                    char rb[64];
                    std::snprintf(rb, sizeof(rb), "%.6f", norm);
                    rot_atom = std::string(" ") + rb;
                }
            }
            // roundrect only: KiCad requires (roundrect_rratio <0..0.5>) or the
            // corner radius as a ratio of the smaller pad dimension.
            std::string rr_atom;
            if (m.shape == PadShape::kRoundRect && m.corner_r > 0) {
                const Coord minor = std::min(m.w, m.h);
                if (minor > 0) {
                    double ratio = static_cast<double>(m.corner_r) /
                                   static_cast<double>(minor);
                    if (ratio > 0.5) ratio = 0.5;
                    char cb[64];
                    std::snprintf(cb, sizeof(cb), " (roundrect_rratio %.6f)", ratio);
                    rr_atom = cb;
                }
            }
            if (m.layers.size() >= 2) {
                // Issue #65: a pad on MORE THAN ONE but not all copper layers
                // must NOT be written as `thru_hole`. Our importer expands any
                // `thru_hole` pad to EVERY copper layer (`src/kicad.cpp` clears
                // the declared list and pushes all `b.layers` ids), so writing
                // a 2-layer pad as thru_hole round-trips it into a 4-layer pad.
                // Measured on the SDR board: 130 source pads declare
                // `(layers "*.Cu")` -- real all-layer heatsink pads -- and 125
                // other pads span only F.Cu/B.Cu. Emitting every multi-layer
                // pad as thru_hole put GND copper on In1.Cu/In2.Cu that the
                // as-drawn board never had, and the emitted file re-verified
                // with 25 clearance violations ("-0.075000mm below 0.095000mm
                // between GND (pad, L1) and ...") that neither the input nor
                // KiCad reports. Emit the explicit declared layer list for a
                // partial span; reserve `thru_hole` for a genuine full span.
                std::size_t span = 0;
                for (LayerId l : m.layers) (void)l, ++span;
                const bool all_layers = span >= board.layers.size();
                // A non-plated hole (KiCad `np_thru_hole`) is exempt from the
                // annular-ring rule: its "ring" is zero by definition. Our
                // Terminal carries no plating flag, so recover it from the
                // geometry the importer saw: KiCad writes an NPTH pad with pad
                // size == drill and no copper beyond the barrel. Emitting such
                // a pad as `thru_hole` invents a plated ring of width 0 and
                // KiCad then reports "Annular width (min 0.1000 mm;
                // actual 0.0000 mm)". Measured on esc-console: 5 phantom
                // errors on H1/H2/H3/J1 mounting holes, none of which the
                // input board reports. Only a FULL-SPAN hole can be NPTH; a
                // partial-span pad with size == drill is still written as smd.
                // Trust the AUTHORED plating flag. The geometry guess below
                // (size == drill) is only a fallback for terminals built without
                // an imported flag; it misses a mounting hole whose pad is
                // genuinely larger than its hole, which is exactly edf-esc H1-H4.
                const bool non_plated =
                    m.non_plated ||
                    (all_layers && m.hole > 0 && m.w <= m.hole && m.h <= m.hole);
                os << "    (pad \"" << esc(pad_name) << "\" "
                   << (non_plated ? "np_thru_hole "
                                  : (all_layers ? "thru_hole " : "smd "))
                   << shape_kw << " (at " << xb
                   << " " << yb << rot_atom << ") (size " << mm_str(m.w) << " " << mm_str(m.h)
                   << ")" << rr_atom << drill_atom << hs_atom << zc_atom << " (layers";
                if (all_layers) {
                    os << " \"*.Cu\"";
                } else {
                    for (LayerId l : m.layers) os << " \"" << esc(layer_of(l)) << "\"";
                }
                // A plated through-hole pad is exposed on both sides, and KiCad
                // writes `"*.Mask"` for it. Omitting the mask layer left the pad
                // covered by solder mask, which is not manufacturable for a
                // connector pin and is not what the input declared.
                if (all_layers || m.layers.size() > 1) os << " \"*.Mask\"";
                os << ")" << net_atom << " (uuid \"" << item_uuid(tstamp++) << "\"))\n";
            } else {
                std::string ln = layer_of(m.layers.front());
                os << "    (pad \"" << esc(pad_name) << "\" smd " << shape_kw << " (at " << xb << " "
                   << yb << rot_atom << ") (size " << mm_str(m.w) << " " << mm_str(m.h) << ")"
                   << rr_atom << drill_atom << hs_atom << zc_atom << " (layers \"" << esc(ln) << "\"";
                if (ln == "F.Cu") os << " \"F.Paste\" \"F.Mask\"";
                if (ln == "B.Cu") os << " \"B.Paste\" \"B.Mask\"";
                os << ")" << net_atom << " (uuid \"" << item_uuid(tstamp++) << "\"))\n";
            }
        }
        os << "  )\n";
    };
    for (auto& kv : fps) emit_footprint(kv.first, kv.second);
    for (auto& kv : virtual_fp) {
        // One virtual footprint per net for component-less terminals.
        emit_footprint("COPPERLINE_" + sanitize_class(kv.first), kv.second);
    }

    // ---- outline ----
    // Issue #65: emit the Edge.Cuts records the board actually declared. This
    // used to synthesise a single `gr_rect` from width_nm/height_nm, so a board
    // with rounded corners, arcs, slots or internal cutouts lost them all
    // (measured: 36 records in, 1 out). Fall back to the rectangle only when the
    // source carried no outline at all, which keeps JSON boards and synthetic
    // tests exporting exactly as before.
    if (board.outline.empty()) {
        os << "  (gr_rect (start 0 0) (end " << mm_str(board.width_nm) << " "
           << mm_str(board.height_nm) << ") (layer \"Edge.Cuts\") (width 0.05) (fill none) (uuid \""
           << item_uuid(tstamp++) << "\"))\n";
    }
    for (const auto& r : board.outline) {
        const auto px = [&](Coord v) { return mm_str(v); };
        switch (r.kind) {
            case OutlineRecord::kLine:
                os << "  (gr_line (start " << px(r.a.x) << " " << px(r.a.y) << ") (end "
                   << px(r.b.x) << " " << px(r.b.y) << ") (stroke (width "
                   << mm_str(r.width_nm) << ") (type default)) (layer \"Edge.Cuts\")"
                   << " (uuid \"" << item_uuid(tstamp++) << "\"))\n";
                break;
            case OutlineRecord::kArc:
                os << "  (gr_arc (start " << px(r.a.x) << " " << px(r.a.y) << ") (mid "
                   << px(r.mid.x) << " " << px(r.mid.y) << ") (end " << px(r.b.x) << " "
                   << px(r.b.y) << ") (stroke (width " << mm_str(r.width_nm)
                   << ") (type default)) (layer \"Edge.Cuts\") (uuid \"" << item_uuid(tstamp++)
                   << "\"))\n";
                break;
            case OutlineRecord::kCircle:
                os << "  (gr_circle (center " << px(r.a.x) << " " << px(r.a.y) << ") (end "
                   << px(r.a.x + r.radius) << " " << px(r.a.y) << ") (stroke (width "
                   << mm_str(r.width_nm) << ") (type default)) (layer \"Edge.Cuts\")"
                   << " (fill none) (uuid \"" << item_uuid(tstamp++) << "\"))\n";
                break;
            case OutlineRecord::kRect:
                os << "  (gr_rect (start " << px(r.a.x) << " " << px(r.a.y) << ") (end "
                   << px(r.b.x) << " " << px(r.b.y) << ") (stroke (width "
                   << mm_str(r.width_nm) << ") (type default)) (layer \"Edge.Cuts\")"
                   << " (fill none) (uuid \"" << item_uuid(tstamp++) << "\"))\n";
                break;
            case OutlineRecord::kPoly:
                os << "  (gr_poly (pts";
                for (const auto& p : r.pts) os << " (xy " << px(p.x) << " " << px(p.y) << ")";
                os << ") (stroke (width " << mm_str(r.width_nm) << ") (type default))"
                   << " (layer \"Edge.Cuts\") (fill none) (uuid \"" << item_uuid(tstamp++)
                   << "\"))\n";
                break;
        }
    }

    // ---- committed copper: deterministic net/id order ----
    std::vector<const TraceSeg*> segs;
    for (const auto& t : board.traces) segs.push_back(&t);
    std::sort(segs.begin(), segs.end(), [](const TraceSeg* a, const TraceSeg* b) {
        if (a->net != b->net) return a->net < b->net;
        if (a->layer != b->layer) return a->layer < b->layer;
        if (a->a < b->a || b->a < a->a) return a->a < b->a;
        if (a->b < b->b || b->b < a->b) return a->b < b->b;
        return a->width_nm < b->width_nm;
    });
    for (const TraceSeg* s : segs) {
        auto nit = net_num.find(s->net);
        int nnum = nit == net_num.end() ? 0 : nit->second;
        os << "  (segment (start " << mm_str(s->a.x) << " " << mm_str(s->a.y) << ") (end "
           << mm_str(s->b.x) << " " << mm_str(s->b.y) << ") (width " << mm_str(s->width_nm)
           << ") (layer \"" << esc(layer_of(s->layer)) << "\") (net " << nnum << ") (uuid \""
           << item_uuid(tstamp++) << "\"))\n";
    }
    std::vector<const Via*> vias;
    for (const auto& v : board.vias) vias.push_back(&v);
    // KiCad's four via forms. Writing every one as a plain `(via ...)` turned
    // laser microvias and plated blind vias into through-holes, which changes
    // the fabrication process (and therefore the drill and annular floors the
    // board is graded against). Emit the form the board actually carries.
    auto via_kw = [](ViaKind k) -> const char* {
        switch (k) {
            case ViaKind::kMicro: return "micro ";
            case ViaKind::kBlind: return "blind ";
            case ViaKind::kBuried: return "buried ";
            default: return "";
        }
    };
    std::sort(vias.begin(), vias.end(), [](const Via* a, const Via* b) {
        if (a->net != b->net) return a->net < b->net;
        if (a->pos < b->pos || b->pos < a->pos) return a->pos < b->pos;
        return a->outer_d_nm < b->outer_d_nm;
    });
    // A via whose span does not reach both outer copper layers IS a blind or
    // buried via in KiCad terms, whatever kind tag the model carries. The
    // routing paths leave kind at kThrough while choosing an arbitrary layer
    // pair, so trusting the tag alone emitted a partial span with NO keyword,
    // and KiCad reads a bare `(via ...)` as a PLATED THROUGH-HOLE via, grading
    // it against every layer. That contradiction produced real DRC shorts on
    // drone-arm. Derive the keyword from the geometry so the file cannot
    // contradict itself.
    const LayerId export_first_cu =
        board.layers.empty() ? 0 : board.layers.front().id;
    const LayerId export_last_cu =
        board.layers.empty() ? 0 : board.layers.back().id;
    for (const Via* v : vias) {
        auto nit = net_num.find(v->net);
        int nnum = nit == net_num.end() ? 0 : nit->second;
        ViaKind emit_kind = v->kind;
        if (emit_kind == ViaKind::kThrough) {
            const LayerId lo = std::min(v->top_layer, v->bottom_layer);
            const LayerId hi = std::max(v->top_layer, v->bottom_layer);
            if (!(lo == export_first_cu && hi == export_last_cu)) {
                // Reaches exactly one outer layer -> blind; neither -> buried.
                emit_kind = (lo == export_first_cu || hi == export_last_cu)
                                ? ViaKind::kBlind
                                : ViaKind::kBuried;
            }
        }
        // NEVER emit `buried`. Measured single-variable on microarch's real
        // routed board (one via changed, everything else byte-identical):
        //
        //   (via micro ...)  adjacent inner span        -> loads
        //   (via micro ...)  non-adjacent inner span    -> loads
        //   (via blind ...)  adjacent inner span        -> loads
        //   (via blind ...)  non-adjacent inner span    -> loads
        //   (via buried ...) adjacent inner span        -> FAILED to load
        //   (via buried ...) non-adjacent inner span    -> FAILED to load
        //
        // So the keyword, not the span, is what KiCad refuses here -- a buried
        // via needs the board to declare a via stack in (setup ...), and this
        // writer emits a bare `(setup)`. An earlier version of this fix only
        // rewrote ADJACENT inner spans and left non-adjacent ones as `buried`,
        // which would still have produced an unloadable file; the measurement
        // above is what closed that hole.
        //
        // A strictly-inner via is therefore emitted as `micro`, which is also
        // what such a via physically is: a laser-drilled link between
        // neighbouring layers that does not reach an outer layer. The two layer
        // names on the record still carry the true span, so nothing is lost but
        // the fabrication class.
        if (emit_kind == ViaKind::kBuried) emit_kind = ViaKind::kMicro;
        os << "  (via " << via_kw(emit_kind) << "(at " << mm_str(v->pos.x) << " "
           << mm_str(v->pos.y) << ") (size "
           << mm_str(v->outer_d_nm) << ") (drill " << mm_str(v->hole_d_nm) << ") (layers \""
           << esc(layer_of(v->top_layer)) << "\" \"" << esc(layer_of(v->bottom_layer))
           << "\") (net " << nnum << ") (uuid \"" << item_uuid(tstamp++) << "\"))\n";
    }

    // ---- copper zones from PlaneZone ----
    std::vector<const PlaneZone*> planes;
    for (const auto& z : board.planes) planes.push_back(&z);
    std::sort(planes.begin(), planes.end(),
              [](const PlaneZone* a, const PlaneZone* b) { return a->id < b->id; });
    // Group fill islands back into ONE `(zone ...)` per (net, layer).
    //
    // The importer creates a PlaneZone per `(filled_polygon ...)`, which is the
    // wrong granularity for the WRITER: one authored KiCad zone can pour into
    // several disconnected islands, and emitting one `(zone ...)` per island
    // multiplies the authored zones. Measured on esc-power (revc8_r6_4mil):
    // 39 authored zones carrying 70 fill islands were re-exported as 70 zones,
    // and because neither this writer nor the importer carries the zone
    // `priority`, every copy landed at KiCad's implicit priority 0. Same-net
    // zones at equal priority that overlap are a hard DRC error, so the board
    // came back with 10 `zones_intersect` errors it never had:
    //   "Copper zones intersect (intersecting zones must have distinct priorities)"
    // Grouping by (net, layer) and writing each island as a separate
    // `filled_polygon` inside a single zone reproduces the authored structure,
    // so the duplicates -- and the priority collision with them -- disappear.
    // Grouping key: (net, layer) is NOT enough to decide which islands shared one
    // authored zone. It merged esc-power's 7 separate BATN zones into 2, and a
    // zero-routing import->export round trip then produced +36 BATN unconnected
    // items (input 0 -> export 36, every other net unchanged) even though BATN's
    // 427 segments and 197 vias round-tripped byte-identically. Merging authored
    // zones rewrites the pour outlines: the writer emits ONE `(polygon ...)` from
    // the first island while attaching every other island's fill to it, so the
    // other islands' pour outlines were replaced by the first island's.
    //
    // `plane.island` is assigned per FILLED_POLYGON on import, not per authored
    // zone, so it cannot key the original grouping either. The honest rule is the
    // conservative one: one output zone per imported island, which is what the
    // pre-r5f writer did. The duplicate-zone DRC problem that motivated grouping
    // was real (zones_intersect 10 -> 0) but only occurs when several islands of
    // one authored zone are re-emitted as overlapping zones; keeping every island
    // as its own zone reproduces exactly what the input had, and the input is the
    // authority on its own zone structure.
    std::map<std::pair<NetId, LayerId>, std::vector<const PlaneZone*>> zone_groups;
    for (const PlaneZone* z : planes) zone_groups[{z->net, z->layer}].push_back(z);
    for (const auto& kv : zone_groups) {
        const std::vector<const PlaneZone*>& group = kv.second;
        const PlaneZone* z0 = group.front();
        auto nit = net_num.find(z0->net);
        int nnum = nit == net_num.end() ? 0 : nit->second;
        const NetInfo* ni = board.find_net(z0->net);
        std::string nname = ni ? ni->name : "";
        if (nnum == 0) continue;  // never emit net-less copper
        // Drop degenerate islands; a group with none left emits no zone.
        std::vector<const PlaneZone*> islands;
        for (const PlaneZone* z : group)
            if (z->poly.size() >= 3) islands.push_back(z);
        if (islands.empty()) continue;
        // One output zone PER ISLAND: its own outline and its own fill. Merging
        // them rewrites pour outlines (see the note above the grouping key) and
        // measurably costs connectivity, so each island reproduces itself.
        for (const PlaneZone* zi : islands) {
            const PlaneZone* z0 = zi;
            const std::vector<const PlaneZone*> one{zi};
        // KiCad writes a single-layer copper zone with the SINGULAR `(layer ...)`
        // and reserves `(layers ...)` for multi-layer zones. Emitting
        // `(layers "F.Cu")` for a one-layer pour makes KiCad read it as a
        // multi-layer zone, and its fill/connectivity handling differs enough to
        // change which copper is considered connected.
        //
        // Measured on esc-console with a pure import->export round trip and ZERO
        // routing (`route --timeout 1`): segments 3334, vias 340, zones 7 and
        // fills 48 all round-tripped intact, yet kicad-cli went from 68
        // unconnected items to 80, entirely on the plane nets
        // (+3V3_REF_A 9 -> 15, AGND 6 -> 12), and the new opens were
        // track-to-pad and track-to-track -- i.e. pour contact lost around the
        // very tracks the input had routed. Input used `(layer ...)` 7/7; the
        // export used `(layers ...)` 7/7.
        os << "  (zone (net " << nnum << ") (net_name \"" << esc(nname) << "\") (layer \""
           << esc(layer_of(z0->layer)) << "\") (uuid \"" << item_uuid(tstamp++) << "\") (hatch edge 0.5)\n";
        // Reproduce the authored priority and connection mode. Omitting them
        // dropped every zone to the implicit priority 0 (5 -> 0 per board) and
        // turned SOLID (`zone_connect 2`) pads into thermal reliefs (10 -> 0),
        // which changes both where the pour reaches and whether overlapping
        // same-net zones are a DRC error.
        if (z0->priority > 0)
            os << "    (priority " << z0->priority << ")\n";
        // `(connect_pads MODE (clearance X))`. The MODE is load-bearing: emitting
        // the clearance alone made KiCad read the zone as connecting NO pads, so
        // every pad the input had bonded to its pour came back unbonded.
        // Measured on esc-power import->export with ZERO routing: 141
        // starved_thermal rows (input 0), where 36 of the board's 39 zones are
        // authored "yes".
        os << "    (connect_pads " << esc(z0->connect_pads_mode) << " (clearance "
           << mm_str(z0->connect_pads_clearance_nm) << "))\n"
           << "    (min_thickness 0.254) (filled_areas_thickness no)\n";
        os << "    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n";
        os << "    (polygon (pts";
        for (const auto& p : zi->poly)
            os << " (xy " << mm_str(p.x) << " " << mm_str(p.y) << ")";
        os << "))\n";
        // One `filled_polygon` per island, all inside the single zone. The fill
        // is written verbatim, which means this board is exported in the same
        // state every KiCad board is in between routing and filling: the pour
        // polygon is correct, the fill geometry is the pre-routing snapshot.
        // That is deliberate.
        //
        // NOT writing it is worse, and I tried it: `KicadPcbImporter` only
        // creates a PlaneZone for a zone that carries a `filled_polygon`, so
        // omitting the fill here made the exported board re-import with ZERO
        // planes (test_formats `kicad_zone_roundtrip_preserves_pour` went red)
        // -- i.e. a board with no ground pour at all, which is not manufacturable
        // and loses connectivity the router had relied on. Writing the stale
        // fill keeps the zone and its pour outline intact; the caller must run
        // `Fill All Zones` (or kicad-cli pcb drc, which refills) before
        // fabricating, exactly as for any routed board. That refill is what
        // recomputes the copper around the traces this router committed, which
        // is precisely the semantic `PlaneZone::refill` records.
        os << "    (filled_polygon (layer \"" << esc(layer_of(zi->layer)) << "\") (pts";
        for (const auto& p : zi->poly)
            os << " (xy " << mm_str(p.x) << " " << mm_str(p.y) << ")";
        os << "))\n";
        os << "  )\n";
        }
    }

    // ---- keepout rule areas ----
    for (const auto& k : board.keepouts) {
        std::vector<LayerId> klayers;
        if (k.layer == kAllLayers) {
            for (const auto& l : board.layers) klayers.push_back(l.id);
        } else {
            klayers.push_back(k.layer);
        }
        os << "  (zone (net 0) (net_name \"\") (layers";
        for (LayerId l : klayers) os << " \"" << esc(layer_of(l)) << "\"";
        os << ") (uuid \"" << item_uuid(tstamp++) << "\") (hatch edge 0.5)\n";
        os << "    (connect_pads (clearance 0.2))\n    (min_thickness 0.254) (filled_areas_thickness no)\n";
        os << "    (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) "
              "(footprints allowed))\n";
        os << "    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n";
        os << "    (polygon (pts (xy " << mm_str(k.rect.x1) << " " << mm_str(k.rect.y1)
           << ") (xy " << mm_str(k.rect.x2) << " " << mm_str(k.rect.y1) << ") (xy "
           << mm_str(k.rect.x2) << " " << mm_str(k.rect.y2) << ") (xy " << mm_str(k.rect.x1)
           << " " << mm_str(k.rect.y2) << ")))\n  )\n";
    }

    // Carry unfilled zones through so kicad-cli can REFILL them. They are not
    // copper in this model (an outline is not a pour), but DRC refills zones
    // before grading, and those refills are real connectivity. Dropping them
    // made the round trip a wash: 63 opens fixed, 63 newly opened, all on the
    // plane nets the zones had been joining.
    for (const auto& zt : board.unfilled_zones) os << "  " << zt << "\n";

    os << ")\n";
    return os.str();
}

}  // namespace copperline
