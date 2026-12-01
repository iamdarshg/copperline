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
    for (std::size_t i = 0; i < board.layers.size(); ++i) {
        os << "    (" << i << " \"" << esc(board.layers[i].name) << "\" signal)\n";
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
            NetId net = -1;
            Point pos{};
            Coord w = 0, h = 0;
            PadShape shape = PadShape::kRect;
            double rot = 0.0;
            Coord corner_r = 0;
            std::vector<LayerId> layers;
        };
        std::vector<Merged> merged;
        for (const Terminal* t : terms) {
            bool joined = false;
            for (auto& m : merged) {
                if (m.pin == t->pin && m.pos == t->pos && m.w == t->pad_w_nm &&
                    m.h == t->pad_h_nm && m.shape == t->shape &&
                    m.rot == t->rotation_deg && m.corner_r == t->corner_r_nm) {
                    if (std::find(m.layers.begin(), m.layers.end(), t->layer) ==
                        m.layers.end())
                        m.layers.push_back(t->layer);
                    joined = true;
                    break;
                }
            }
            if (!joined) {
                Merged m;
                m.pin = t->pin.empty() ? ("P" + std::to_string(t->id)) : t->pin;
                m.net = t->net;
                m.pos = t->pos;
                m.w = t->pad_w_nm;
                m.h = t->pad_h_nm;
                m.shape = t->shape;
                m.rot = t->rotation_deg;
                m.corner_r = t->corner_r_nm;
                m.layers.push_back(t->layer);
                merged.push_back(m);
            }
        }
        std::sort(merged.begin(), merged.end(),
                  [](const Merged& a, const Merged& b) { return a.pin < b.pin; });
        const Point org = merged.empty() ? Point{0, 0} : merged.front().pos;
        std::string fplayer = "F.Cu";
        if (!merged.empty()) fplayer = layer_of(merged.front().layers.front());
        os << "  (footprint \"Copperline:PAD\" (layer \"" << esc(fplayer) << "\") (uuid \""
           << item_uuid(tstamp++) << "\") (at " << mm_str(org.x) << " " << mm_str(org.y) << ")\n";
        os << "    (fp_text reference \"" << esc(ref) << "\" (at 0 -1.5) (layer \"F.SilkS\"))\n";
        os << "    (fp_text value \"copperline\" (at 0 1.5) (layer \"F.Fab\"))\n";
        for (const auto& m : merged) {
            auto nit = net_num.find(m.net);
            int nnum = nit == net_num.end() ? 0 : nit->second;
            const NetInfo* ni = board.find_net(m.net);
            std::string nname = ni ? ni->name : "";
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
                const bool all_layers = span >= board.layers.size();                os << "    (pad \"" << esc(m.pin) << "\" "
                   << (all_layers ? "thru_hole " : "smd ") << shape_kw << " (at " << xb
                   << " " << yb << rot_atom << ") (size " << mm_str(m.w) << " " << mm_str(m.h)
                   << ")" << rr_atom << " (layers";
                if (all_layers) {
                    os << " \"*.Cu\"";
                } else {
                    for (LayerId l : m.layers) os << " \"" << esc(layer_of(l)) << "\"";
                }
                os << ") (net " << nnum << " \"" << esc(nname) << "\") (uuid \""
                   << item_uuid(tstamp++) << "\"))\n";
            } else {
                std::string ln = layer_of(m.layers.front());
                os << "    (pad \"" << esc(m.pin) << "\" smd " << shape_kw << " (at " << xb << " "
                   << yb << rot_atom << ") (size " << mm_str(m.w) << " " << mm_str(m.h) << ")"
                   << rr_atom << " (layers \"" << esc(ln) << "\"";
                if (ln == "F.Cu") os << " \"F.Paste\" \"F.Mask\"";
                if (ln == "B.Cu") os << " \"B.Paste\" \"B.Mask\"";
                os << ") (net " << nnum << " \"" << esc(nname) << "\") (uuid \""
                   << item_uuid(tstamp++) << "\"))\n";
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
    os << "  (gr_rect (start 0 0) (end " << mm_str(board.width_nm) << " "
       << mm_str(board.height_nm) << ") (layer \"Edge.Cuts\") (width 0.05) (fill none) (uuid \""
       << item_uuid(tstamp++) << "\"))\n";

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
    std::sort(vias.begin(), vias.end(), [](const Via* a, const Via* b) {
        if (a->net != b->net) return a->net < b->net;
        if (a->pos < b->pos || b->pos < a->pos) return a->pos < b->pos;
        return a->outer_d_nm < b->outer_d_nm;
    });
    for (const Via* v : vias) {
        auto nit = net_num.find(v->net);
        int nnum = nit == net_num.end() ? 0 : nit->second;
        os << "  (via (at " << mm_str(v->pos.x) << " " << mm_str(v->pos.y) << ") (size "
           << mm_str(v->outer_d_nm) << ") (drill " << mm_str(v->hole_d_nm) << ") (layers \""
           << esc(layer_of(v->top_layer)) << "\" \"" << esc(layer_of(v->bottom_layer))
           << "\") (net " << nnum << ") (uuid \"" << item_uuid(tstamp++) << "\"))\n";
    }

    // ---- copper zones from PlaneZone ----
    std::vector<const PlaneZone*> planes;
    for (const auto& z : board.planes) planes.push_back(&z);
    std::sort(planes.begin(), planes.end(),
              [](const PlaneZone* a, const PlaneZone* b) { return a->id < b->id; });
    for (const PlaneZone* z : planes) {
        auto nit = net_num.find(z->net);
        int nnum = nit == net_num.end() ? 0 : nit->second;
        const NetInfo* ni = board.find_net(z->net);
        std::string nname = ni ? ni->name : "";
        if (z->poly.size() < 3 || nnum == 0) continue;  // never emit net-less copper
        os << "  (zone (net " << nnum << ") (net_name \"" << esc(nname) << "\") (layers \""
           << esc(layer_of(z->layer)) << "\") (uuid \"" << item_uuid(tstamp++) << "\") (hatch edge 0.5)\n";
        os << "    (connect_pads (clearance 0.2))\n    (min_thickness 0.254) (filled_areas_thickness no)\n";
        os << "    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n";
        os << "    (polygon (pts";
        for (const auto& p : z->poly) os << " (xy " << mm_str(p.x) << " " << mm_str(p.y) << ")";
        os << "))\n";
        // The fill is written verbatim, which means this board is exported in
        // the same state every KiCad board is in between routing and filling:
        // the pour polygon is correct, the fill geometry is the pre-routing
        // snapshot. That is deliberate.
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
        os << "    (filled_polygon (layer \"" << esc(layer_of(z->layer)) << "\") (pts";
        for (const auto& p : z->poly) os << " (xy " << mm_str(p.x) << " " << mm_str(p.y) << ")";
        os << "))\n";
        os << "  )\n";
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

    os << ")\n";
    return os.str();
}

}  // namespace copperline
