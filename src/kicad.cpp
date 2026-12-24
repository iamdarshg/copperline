// Copperline: KiCad .kicad_pcb (s-expression) board ingest.
//
// Phase-1 subset: board outline from Edge.Cuts drawings, copper layers,
// nets + net classes (width/clearance/via rules), footprints + pads
// (rect/circle/oval/trapezoid/roundrect approximated by bounding boxes),
// tracks, vias, keepout rule areas, and copper zones (fills map to
// PlaneZone entries with owning net/layer/polygon/island; unresolvable
// zones warn explicitly, never silently). Everything approximated or
// skipped is reported in ImportResult::warnings.
#include "router/board.h"

#include <cmath>
#include <cstdio>
#include <algorithm>
#include <fstream>
#include <map>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include "router/json.h"
#include "router/sexpr.h"

namespace copperline {

namespace {

bool ends_with_ci(const std::string& s, const std::string& suffix) {
    if (suffix.size() > s.size()) return false;
    for (std::size_t i = 0; i < suffix.size(); ++i) {
        if (std::tolower(s[s.size() - suffix.size() + i]) != std::tolower(suffix[i]))
            return false;
    }
    return true;
}

double num(const std::string& tok, const std::string& ctx) {
    try {
        std::size_t n = 0;
        double v = std::stod(tok, &n);
        if (n != tok.size()) throw std::runtime_error("trailing");
        return v;
    } catch (...) {
        throw BoardError(InputKind::kInvalid, "bad number '" + tok + "' in " + ctx);
    }
}

// Atom children of a list node, skipping the head (children[0]).
std::vector<std::string> tail_atoms(const SexprNode* n) {
    std::vector<std::string> out;
    for (std::size_t i = 1; i < n->children.size(); ++i) {
        if (n->children[i]->is_atom) out.push_back(n->children[i]->atom);
    }
    return out;
}

// Issue #50: is this token a plain integer? KiCad 10 writes a pad's net as
// `(net "GND")` with NO number, where earlier versions wrote
// `(net 12 "GND")`. Probing the token avoids throwing on the name form.
bool is_integer_atom(const std::string& tok) {
    if (tok.empty()) return false;
    std::size_t i = (tok[0] == '-' || tok[0] == '+') ? 1 : 0;
    if (i >= tok.size()) return false;
    for (; i < tok.size(); ++i) {
        if (tok[i] < '0' || tok[i] > '9') return false;
    }
    return true;
}

struct KicadNetClass {
    std::string name;
    double clearance_mm = -1;
    double trace_width_mm = -1;
    double via_dia_mm = -1;
    double via_drill_mm = -1;
    std::vector<std::string> nets;
};

struct PendingPad {
    std::string number;
    std::string type;   // smd | thru_hole | ...
      bool non_plated = false;  // authored np_thru_hole
    std::string shape;  // rect | circle | oval | trapezoid | roundrect | custom
    double dx = 0, dy = 0, rot = 0;
    double sx = 0, sy = 0;  // size
    bool has_net = false;
    int net = -1;
    // Issue #50: KiCad 10 writes `(net "GND")` with no number, so a pad may
    // carry a net NAME only. Both forms are recorded and resolved later.
    bool has_net_name = false;
    std::string net_name;
    std::vector<std::string> layers;
    bool has_size = false;
    // Issue #65: `(drill 0.8)` / `(drill oval 0.8 1.2)`. Without this the writer
    // emitted thru_hole pads with no hole at all.
    double drill_mm = 0.0;
    // Issue #66: `(drill oval w h)` is a SLOT. Keep the second dimension and the
    // shape so the writer reproduces it instead of emitting a circular hole.
    double drill_h_mm = 0.0;
    bool drill_slot = false;
    // Pad-level `(zone_connect N)`; 2 = solid pour attach.
    int copper_mode = 0;
    bool pad_is_heatsink = false;
};

// Memory bound (router <= 2048MB total): copper-zone polygons are capped;
// larger outlines warn and skip instead of buffering unbounded copper.
//
// Raised from 16384 after measuring a real 4-layer board (drone-arm main):
// its largest single filled_polygon island is 17,355 vertices (F.Cu /GND) and
// In1.Cu /3V3 is 16,801 -- both were silently dropped by the old cap, so
// plane-target routing aimed at pours that were never imported. 65536 covers
// the observed maximum with 3.7x headroom while still bounding one polygon to
// ~1 MB of integer points.
constexpr std::size_t kMaxZoneVertices = 65536;

class KicadImport {
  public:
    ImportResult run(const std::string& text, const std::string& path) {
        path_ = path;
        std::unique_ptr<SexprNode> root;
        try {
            root = parse_sexpr(text);
        } catch (const std::exception& e) {
            throw BoardError(InputKind::kInvalid, std::string("bad s-expr: ") + e.what());
        }
        const SexprNode* pcb = nullptr;
        for (const auto& c : root->children) {
            if (!c->is_atom && c->head() == "kicad_pcb") {
                pcb = c.get();
                break;
            }
        }
        if (!pcb) throw BoardError(InputKind::kInvalid, "not a kicad_pcb file");
        result_.board.source_format = "kicad_pcb";
        result_.board.source_file = path;

        parse_layers(pcb);
        parse_nets(pcb);
        parse_net_classes(pcb);
        parse_footprints(pcb);
        parse_tracks_vias(pcb);
        parse_drawings_outline(pcb);
        parse_zones(pcb);
        if (non_manhattan_segments_ > 0) {
            warn("imported " + std::to_string(non_manhattan_segments_) +
                 " non-Manhattan segment(s) as-is (arbitrary-angle copper)");
        }
        finalize_bounds();
        return std::move(result_);
    }
  private:
    std::string path_;
    ImportResult result_;
    std::map<int, LayerId> layer_num_to_id_;     // KiCad layer number -> internal id
    std::map<std::string, LayerId> layer_name_to_id_;  // "F.Cu" -> internal id
    std::map<int, std::string> net_names_;       // kicad net number -> name
    std::map<std::string, NetId> net_name_to_id_;
    std::map<int, NetId> net_num_to_id_;
    std::vector<KicadNetClass> net_classes_;
    // Edge.Cuts extents for the board outline.
    bool have_edge_ = false;
    double edge_x1_ = 0, edge_y1_ = 0, edge_x2_ = 0, edge_y2_ = 0;
    int next_net_id_ = 0;
    // Issue #50: name-only nets (KiCad 10) get descending synthetic numbers so
    // they can never collide with a real, file-supplied net number.
    int next_synthetic_net_ = -100000;
    // KiCad 10 can omit the board-level net table entirely: a net exists only
    // because a pad, segment or via names it. Resolving a name therefore has to
    // be able to CREATE the net, otherwise every named net on such a board
    // reports "unknown net" and its copper is dropped silently.
    NetId ensure_net_name(const std::string& name) {
        if (name.empty()) return -1;
        auto it = net_name_to_id_.find(name);
        if (it != net_name_to_id_.end()) return it->second;
        NetInfo net;
        net.id = next_net_id_++;
        net.name = name;
        result_.board.nets.push_back(net);
        const int number = next_synthetic_net_--;
        net_names_[number] = name;
        net_num_to_id_[number] = net.id;
        net_name_to_id_[name] = net.id;
        return net.id;
    }
    int next_term_id_ = 0;
    int zone_seq_ = 0;  // unique island id per imported copper zone
    bool warned_zone_ = false;
    bool warned_tht_ = false;
    // Counted, not warned per instance: a real board can carry tens of
    // thousands of arbitrary-angle segments, and one warning each turned
    // into 11k lines of stderr costing ~28 s of wall clock in the CLI
    // (measured on devboard: 30.2 s to a file vs 2.4 s to NUL). The fact
    // is still reported, once, with an exact count.
    std::size_t non_manhattan_segments_ = 0;
    void warn(const std::string& w) { result_.warnings.push_back(w); }

    void parse_layers(const SexprNode* pcb) {
        const SexprNode* layers = pcb->find_child("layers");
        Board& b = result_.board;
        if (!layers) {
            // Fall back to a default 2-layer stackup.
            b.layers.push_back({0, "F.Cu"});
            b.layers.push_back({1, "B.Cu"});
            layer_name_to_id_["F.Cu"] = 0;
            layer_name_to_id_["B.Cu"] = 1;
            warn("no (layers) section; assumed F.Cu/B.Cu");
            return;
        }
        for (const auto& c : layers->children) {
            if (c->is_atom) continue;
            auto atoms = tail_atoms(c.get());
            if (c->children.empty() || !c->children[0]->is_atom) continue;
            int layer_num = static_cast<int>(num(c->children[0]->atom, "layers"));
            if (atoms.empty()) continue;
            std::string name = atoms[0];
            std::string type = atoms.size() > 1 ? atoms[1] : "";
            bool copper = (type == "signal") || ends_with_ci(name, ".Cu");
            if (!copper) continue;
            LayerId id = static_cast<LayerId>(b.layers.size());
            b.layers.push_back({id, name});
            layer_num_to_id_[layer_num] = id;
            layer_name_to_id_[name] = id;
        }
        if (b.layers.empty()) throw BoardError(InputKind::kInvalid, "no copper layers found");
    }

    LayerId copper_layer(const std::string& name, bool silent = false) {
        auto it = layer_name_to_id_.find(name);
        if (it == layer_name_to_id_.end()) {
            if (!silent) warn("skipping copper on unknown layer '" + name + "'");
            return -1;
        }
        return it->second;
    }

    void parse_nets(const SexprNode* pcb) {
        Board& b = result_.board;
        for (const SexprNode* n : pcb->find_all("net")) {
            auto atoms = tail_atoms(n);
            if (atoms.size() < 1) continue;
            // Issue #50: KiCad 10 writes the net DECLARATION as `(net "GND")`
            // with no number, so `num(atoms[0], "net")` threw
            // `bad number 'GND' in net` and rejected the whole board. Accept
            // both forms: `(net 12 "GND")` and `(net "GND")`. A name-only net
            // gets a synthetic number that cannot collide with a real one.
            int number;
            std::string name;
            if (is_integer_atom(atoms[0])) {
                number = static_cast<int>(num(atoms[0], "net"));
                name = atoms.size() > 1 ? atoms[1] : "";
            } else {
                name = atoms[0];
                number = next_synthetic_net_--;
            }
            if (!name.empty()) net_names_[number] = name;
            if (number == 0) continue;  // unconnected
            NetInfo net;
            net.id = next_net_id_++;
            net.name = name.empty() ? ("N" + std::to_string(number)) : name;
            b.nets.push_back(net);
            net_num_to_id_[number] = net.id;
            net_name_to_id_[net.name] = net.id;
        }
    }

    void parse_net_classes(const SexprNode* pcb) {
        Board& b = result_.board;
        for (const SexprNode* nc : pcb->find_all("net_class")) {
            KicadNetClass kc;
            auto atoms = tail_atoms(nc);
            if (!atoms.empty()) kc.name = atoms[0];
            // Assigned net names are bare string children after the head.
            for (const auto& c : nc->children) {
                if (c->is_atom && c.get() != &*nc->children.front()) {
                    // tail_atoms already collected; match by position is complex,
                    // so re-derive: bare atoms that are not part of sublists.
                    kc.nets.push_back(c->atom);
                }
            }
            // Remove the class name itself (first bare atom).
            if (!kc.nets.empty() && kc.nets.front() == kc.name) kc.nets.erase(kc.nets.begin());
            if (const SexprNode* c = nc->find_child("clearance"))
                kc.clearance_mm = num(tail_atoms(c).at(0), "net_class clearance");
            if (const SexprNode* c = nc->find_child("trace_width"))
                kc.trace_width_mm = num(tail_atoms(c).at(0), "net_class trace_width");
            if (const SexprNode* c = nc->find_child("via_dia"))
                kc.via_dia_mm = num(tail_atoms(c).at(0), "net_class via_dia");
            if (const SexprNode* c = nc->find_child("via_drill"))
                kc.via_drill_mm = num(tail_atoms(c).at(0), "net_class via_drill");
            net_classes_.push_back(kc);
        }
        // Apply: Default class -> board defaults; named classes -> member nets.
        for (const auto& kc : net_classes_) {
            if (kc.name == "Default") {
                if (kc.trace_width_mm > 0) b.defaults.trace_width_nm = mm_to_nm(kc.trace_width_mm);
                if (kc.clearance_mm > 0) b.defaults.clearance_nm = mm_to_nm(kc.clearance_mm);
                if (kc.via_dia_mm > 0) b.defaults.via_outer_nm = mm_to_nm(kc.via_dia_mm);
                if (kc.via_drill_mm > 0) b.defaults.via_hole_nm = mm_to_nm(kc.via_drill_mm);
                continue;
            }
            for (const auto& name : kc.nets) {
                auto it = net_name_to_id_.find(name);
                if (it == net_name_to_id_.end()) continue;
                NetInfo* net = b.find_net(it->second);
                if (!net) continue;
                if (kc.trace_width_mm > 0) {
                    net->has_min_width = true;
                    net->min_width_nm = mm_to_nm(kc.trace_width_mm);
                }
                if (kc.clearance_mm > 0) {
                    net->has_min_clearance = true;
                    net->min_clearance_nm = mm_to_nm(kc.clearance_mm);
                }
            }
        }
    }

    void parse_footprints(const SexprNode* pcb) {
        for (const SexprNode* fp : pcb->find_all("footprint")) {
            parse_footprint(fp);
        }
    }

    void parse_footprint(const SexprNode* fp) {
        Board& b = result_.board;
        auto atoms = tail_atoms(fp);
        std::string fp_name = atoms.empty() ? "?" : atoms[0];
        double fx = 0, fy = 0, frot = 0;
        if (const SexprNode* at = fp->find_child("at")) {
            auto a = tail_atoms(at);
            if (a.size() > 0) fx = num(a[0], "footprint at");
            if (a.size() > 1) fy = num(a[1], "footprint at");
            if (a.size() > 2) frot = num(a[2], "footprint at");
        }
        std::string ref = fp_name;
        for (const SexprNode* t : fp->find_all("fp_text")) {
            auto a = tail_atoms(t);
            if (a.size() >= 2 && a[0] == "reference") ref = a[1];
        }
        // KiCad 7+ stores the reference as a footprint property, not fp_text.
        for (const SexprNode* p : fp->find_all("property")) {
            auto a = tail_atoms(p);
            if (a.size() >= 2 && a[0] == "Reference" && !a[1].empty()) {
                ref = a[1];
                break;
            }
        }
        bool bottom = false;
        if (const SexprNode* layer = fp->find_child("layer")) {
            auto a = tail_atoms(layer);
            if (!a.empty() && a[0] == "B.Cu") bottom = true;
        }
        // Remember the authored footprint library id so the writer reproduces it
        // instead of stamping every part with an invented library name (that
        // produced 199 "library not configured" DRC rows on esc-power).
        //
        // An EMPTY id is a real, common authored state: 148 of esc-power's 224
        // footprints are `(footprint "" ...)`, i.e. no library reference at all.
        // KiCad accepts that, so it must be recorded verbatim rather than
        // treated as "unknown" and replaced with a library that does not exist.
        if (!ref.empty()) b.component_footprint[ref] = fp_name;
        // Authored origin, so carried-through graphics land where they belong.
        if (!ref.empty())
            b.component_origin[ref] = {mm_to_nm(fx), mm_to_nm(fy)};
        // Keep the footprint's own graphics (silk / fab / COURTYARD) so the
        // writer can put them back. They were never parsed, so exports lost
        // them entirely -- and a footprint with no courtyard is invisible to
        // DRC, which made an exported board look cleaner than its input.
        if (!ref.empty()) {
            std::string gfx;
            for (const char* head : {"fp_line", "fp_rect", "fp_poly", "fp_circle",
                                      "fp_arc", "fp_text"}) {
                for (const SexprNode* g : fp->find_all(head)) {
                    if (!gfx.empty()) gfx += '\n';
                    gfx += "    " + to_sexpr_text(*g);
                }
            }
            if (!gfx.empty()) b.component_graphics[ref] = std::move(gfx);
        }
        for (const SexprNode* pad : fp->find_all("pad")) {
            parse_pad(pad, ref, fx, fy, frot, bottom);
        }
    }

    void parse_pad(const SexprNode* pad, const std::string& ref, double fx, double fy,
                   double frot, bool bottom) {
        Board& b = result_.board;
        auto a = tail_atoms(pad);
        if (a.size() < 3) {
            warn("skipping malformed pad in " + ref);
            return;
        }
        PendingPad p;
        p.number = a[0];
        p.type = a[1];
        p.non_plated = (a[1] == "np_thru_hole");
        p.shape = a[2];
        if (const SexprNode* at = pad->find_child("at")) {
            auto v = tail_atoms(at);
            if (v.size() > 0) p.dx = num(v[0], "pad at");
            if (v.size() > 1) p.dy = num(v[1], "pad at");
            if (v.size() > 2) p.rot = num(v[2], "pad at");
        }
        if (const SexprNode* size = pad->find_child("size")) {
            auto v = tail_atoms(size);
            if (!v.empty()) {
                p.sx = num(v[0], "pad size");
                p.sy = v.size() > 1 ? num(v[1], "pad size") : p.sx;
                p.has_size = true;
            }
        }
        if (const SexprNode* drill = pad->find_child("drill")) {
            auto v = tail_atoms(drill);
            // Issue #66: `(drill 0.8)` is a round hole; `(drill oval 0.8 1.2)`
            // is a SLOT, which the previous code silently flattened to its first
            // dimension. Collect every numeric token and whether the `oval`
            // keyword is present, so the writer can reproduce the slot.
            bool slot = false;
            std::vector<double> dims;
            for (const auto& a : v) {
                if (a == "oval") {
                    slot = true;
                    continue;
                }
                if (is_integer_atom(a) || (!a.empty() && (std::isdigit((unsigned char)a[0]) ||
                                                          a[0] == '-' || a[0] == '.'))) {
                    dims.push_back(num(a, "pad drill"));
                }
            }
            if (!dims.empty()) {
                p.drill_mm = dims[0];
                p.drill_slot = slot && dims.size() > 1 && dims[1] != dims[0];
                p.drill_h_mm = dims.size() > 1 ? dims[1] : dims[0];
            }
        }
        // KiCad pad-level pour attach mode: `(zone_connect 2)` = solid.
        if (const SexprNode* zc = pad->find_child("zone_connect")) {
            auto v = tail_atoms(zc);
            if (!v.empty() && is_integer_atom(v[0]))
                p.copper_mode = static_cast<int>(num(v[0], "pad zone_connect"));
        }
        for (const SexprNode* pr : pad->find_all("property")) {
            auto v = tail_atoms(pr);
            if (!v.empty() && v[0] == "pad_prop_heatsink") p.pad_is_heatsink = true;
        }
        if (const SexprNode* net = pad->find_child("net")) {
            auto v = tail_atoms(net);
            if (!v.empty()) {
                // Issue #50: `(net 12 "GND")` is the classic form; KiCad 10
                // writes `(net "GND")` with no number at all. Calling num() on
                // the name threw `bad number 'GND' in pad net` and rejected the
                // whole board, so probe the token instead.
                if (is_integer_atom(v[0])) {
                    p.net = static_cast<int>(num(v[0], "pad net"));
                    p.has_net = true;
                    if (v.size() > 1) {
                        p.net_name = v[1];
                        p.has_net_name = true;
                    }
                } else {
                    p.net_name = v[0];
                    p.has_net_name = true;
                }
            }
        }
        if (const SexprNode* layers = pad->find_child("layers")) {
            p.layers = tail_atoms(layers);
            // Drop wildcard-only entries.
            std::vector<std::string> keep;
            for (auto& l : p.layers) {
                if (l == "*.Cu" || l == "*.Paste" || l == "*.Mask" || l == "*.SilkS") continue;
                keep.push_back(l);
            }
            if (!keep.empty()) p.layers = keep;
        }
        // Issue #50: resolve by NAME first (KiCad 10 has no numbers), then fall
        // back to the number. A pad with neither is unconnected/mechanical.
        NetId resolved = -1;
        if (p.has_net_name && !p.net_name.empty()) {
            // Issue #50/#67: resolve by NAME, creating the net when the board
            // carries no net table (KiCad 10 often has none).
            resolved = ensure_net_name(p.net_name);
        }
        // Issue #65: a netless pad is still real copper on the board. It must
        // not become a routing endpoint (that would change every solve), but it
        // must survive to the writer or the land pattern is unbuildable. Record
        // it into mechanical_pads instead of dropping it.
        // A pad whose layer set carries NO copper (e.g. `(layers "F.Paste")`)
        // is a stencil aperture, not copper. Recording it as mechanical would
        // be wrong in the direction that matters: the verifier would demand
        // clearance from it and report a short against every pad it sits over.
        // Measured on drone-arm main, whose 4 VQFN thermal pads carry
        // paste-only apertures directly on top of their /GND pad: 77 phantom
        // `clearance 0.000000mm below 0.120000mm between /GND (pad, L0) and ?
        // (pad, L0)` rows, while KiCad's own DRC reports 0 on the same file.
        bool has_copper_layer = false;
        for (const auto& l : p.layers) {
            if (ends_with_ci(l, ".Cu")) { has_copper_layer = true; break; }
        }
        bool mechanical = false;
        if (resolved < 0) {
            if ((!p.has_net || p.net == 0) && has_copper_layer) {
                mechanical = true;  // unconnected / mechanical / keep-out
            } else if (!p.has_net || p.net == 0) {
                return;  // paste/mask-only aperture: no copper, nothing to keep
            } else {
                auto it = net_num_to_id_.find(p.net);
                if (it != net_num_to_id_.end()) resolved = it->second;
            }
        }
        if (resolved < 0 && !mechanical) {
            warn("pad " + ref + ":" + p.number + " on unknown net; skipped");
            return;
        }
        if (!p.has_size) {
            warn("pad " + ref + ":" + p.number + " has no size; using 0.5x0.5mm");
            p.sx = p.sy = 0.5;
        }
        // True pad shape. Keep the real size and rotation; the verifier's
        // shape-aware pad distance handles circles/ovals/roundrects. (The old
        // code baked a rotated bounding box into pad_w/pad_h, which inflated
        // rotated pads and produced false clearance violations.)
        PadShape shape = PadShape::kRect;
        if (p.shape == "circle") shape = PadShape::kCircle;
        else if (p.shape == "oval") shape = PadShape::kOval;
        else if (p.shape == "roundrect") shape = PadShape::kRoundRect;
        // Pad orientation is ABSOLUTE in the file. A `(pad ... (at dx dy ANGLE))`
        // ANGLE already includes the footprint rotation; it is not relative to
        // it, and an omitted ANGLE means 0 (it does not inherit either).
        //
        // Verified against pcbnew on a synthetic board: one pad written at
        // ANGLE=90 inside footprints rotated 0/90/180 all report absolute
        // orientation 90, and a pad written at ANGLE=270 in a 90-degree
        // footprint reports 270. Also verified as a bounding box: for a 4x1 pad
        // at ANGLE=90 inside a 90-degree footprint KiCad's box is 1x4, which
        // only the absolute interpretation reproduces (the old -(frot+ang)
        // form gave 4x1 and so reported overlapping pads at 0.000mm gap).
        //
        // The negated sign puts the angle into the geometry code's frame, where
        // KiCad's Y-down axis is flipped; pad_rect() takes |cos|,|sin| so the
        // box is unaffected, but pad_gap_nm() depends on the correct sign.
        double pad_rot = -p.rot;
        Coord corner_r = 0;
        if (shape == PadShape::kRoundRect) {
            // KiCad stores (roundrect_rratio r) relative to the short side
            // (default 0.25); a literal radius may also be present.
            double rr = 0.25;
            if (const SexprNode* rratio = pad->find_child("roundrect_rratio")) {
                auto v = tail_atoms(rratio);
                if (!v.empty()) rr = num(v[0], "roundrect rratio");
            }
            corner_r = mm_to_nm(rr * std::min(p.sx, p.sy));
        }
        // Rotate the offset by the footprint rotation (negated: KiCad's Y
        // axis points down, see the rotation note above).
        double fr = -frot * std::numbers::pi / 180.0;
        double ox = p.dx * std::cos(fr) - p.dy * std::sin(fr);
        double oy = p.dx * std::sin(fr) + p.dy * std::cos(fr);
        double px = fx + ox, py = fy + oy;

        std::vector<LayerId> copper;
        // KiCad writes a plated-through land as `(layers "*.Cu" "*.Mask")` and a
        // non-plated mounting land identically. `*.Cu` is a WILDCARD, not a
        // layer name, so copper_layer() returned -1 for it and such a pad fell
        // through to the "default: footprint side" branch below -- ONE terminal
        // on F.Cu (or B.Cu) for a hole whose barrel is copper on EVERY layer.
        // The sparse graph then blocked just that one layer, and traces on the
        // rest ran straight through the land. Measured on a real 8-layer board
        // (275 netless pads, 129 of them sitting on a real land): 7
        // `clearance 0.059575mm below 0.070000mm between ? (pad, L0) and
        // I2S0_SCLK (trace, L0)` rows, plus `-0.045000mm` rows on L7 for a land
        // that was modelled on L0 only -- i.e. the trace was inside the barrel.
        bool all_copper = false;
        for (const auto& l : p.layers) {
            if (l == "*.Cu" || l == "F&B.Cu") {
                all_copper = true;
                break;
            }
        }
        for (const auto& l : p.layers) {
            if (!ends_with_ci(l, ".Cu")) continue;
            LayerId id = copper_layer(l, true);
            if (id >= 0) copper.push_back(id);
        }
        if (p.type == "thru_hole" || all_copper) {
            if (!warned_tht_) {
                warn("thru-hole pads fanned to every copper layer (one terminal each)");
                warned_tht_ = true;
            }
            copper.clear();
            for (const auto& l : b.layers) copper.push_back(l.id);
        }
        if (copper.empty()) {
            // Default: footprint side.
            copper.push_back(copper_layer(bottom ? "B.Cu" : "F.Cu", true));
            if (copper.back() < 0) copper.back() = b.layers.front().id;
        }
        for (LayerId lid : copper) {
            Terminal t;
            t.id = next_term_id_++;
            t.net = resolved;
            t.pos = {mm_to_nm(px), mm_to_nm(py)};
            t.layer = lid;
            t.pad_w_nm = mm_to_nm(p.sx);
            t.pad_h_nm = mm_to_nm(p.sy);
            t.shape = shape;
            t.rotation_deg = pad_rot;
            t.corner_r_nm = corner_r;
            t.hole_d_nm = mm_to_nm(p.drill_mm);
            // Issue #66: carry the slot shape and its second dimension so the
            // writer emits `(drill oval w h)` rather than a circular hole.
            t.hole_is_slot = p.drill_slot;
            t.hole_h_nm = p.drill_slot ? mm_to_nm(p.drill_h_mm) : t.hole_d_nm;
            t.copper_mode = p.copper_mode;
            t.pad_is_heatsink = p.pad_is_heatsink;
            t.non_plated = p.non_plated;
            t.component = ref;
            t.pin = p.number;
            if (mechanical) {
                // Issue #65: kept for the writer, never a routing endpoint.
                b.mechanical_pads.push_back(t);
                continue;
            }
            b.terminals.push_back(t);
            if (NetInfo* n = b.find_net(t.net)) n->terminals.push_back(t.id);
        }
    }

    void parse_tracks_vias(const SexprNode* pcb) {
        Board& b = result_.board;
        for (const SexprNode* s : pcb->find_all("segment")) {
            const SexprNode* start = s->find_child("start");
            const SexprNode* end = s->find_child("end");
            const SexprNode* width = s->find_child("width");
            const SexprNode* layer = s->find_child("layer");
            const SexprNode* net = s->find_child("net");
            if (!start || !end || !width || !layer || !net) {
                warn("skipping malformed segment");
                continue;
            }
            auto sa = tail_atoms(start), ea = tail_atoms(end);
            auto la = tail_atoms(layer), na = tail_atoms(net);
            if (sa.size() < 2 || ea.size() < 2 || la.empty() || na.empty()) {
                warn("skipping malformed segment");
                continue;
            }
            LayerId lid = copper_layer(la[0]);
            if (lid < 0) continue;
            // Issue #67 follow-up: KiCad 10 writes `(net "GND")` with no
            // number, so a name here is legal. A name-only net is looked up by
            // NAME (it already carries a synthetic negative number that the
            // number table cannot contain), never parsed as a number. Net 0 is
            // the unconnected net and keeps its old "unknown net" skip.
            NetId segnet = -1;
            if (is_integer_atom(na[0])) {
                const int netnum = static_cast<int>(num(na[0], "segment net"));
                if (netnum != 0) {
                    auto nit = net_num_to_id_.find(netnum);
                    if (nit != net_num_to_id_.end()) segnet = nit->second;
                }
            } else {
                const NetId named = ensure_net_name(na[0]);
                if (named >= 0) segnet = named;
            }
            if (segnet < 0) {
                warn("segment on unknown net; skipped");
                continue;
            }
            TraceSeg t;
            t.net = segnet;
            t.layer = lid;
            t.a = {mm_to_nm(num(sa[0], "segment start")), mm_to_nm(num(sa[1], "segment start"))};
            t.b = {mm_to_nm(num(ea[0], "segment end")), mm_to_nm(num(ea[1], "segment end"))};
            if (!t.segment().axis_aligned()) ++non_manhattan_segments_;
            t.width_nm = mm_to_nm(num(tail_atoms(width).at(0), "segment width"));
            b.traces.push_back(t);
        }
        for (const SexprNode* s : pcb->find_all("via")) {
            const SexprNode* at = s->find_child("at");
            const SexprNode* size = s->find_child("size");
            const SexprNode* layers = s->find_child("layers");
            const SexprNode* net = s->find_child("net");
            if (!at || !size || !layers || !net) {
                warn("skipping malformed via");
                continue;
            }
            auto aa = tail_atoms(at), la = tail_atoms(layers), na = tail_atoms(net);
            if (aa.size() < 2 || la.size() < 2 || na.empty()) {
                warn("skipping malformed via");
                continue;
            }
            LayerId top = copper_layer(la[0]), bot = copper_layer(la[1]);
            if (top < 0 || bot < 0) continue;
            // Same KiCad-10 name-only net form as segments above.
            NetId vianet = -1;
            if (is_integer_atom(na[0])) {
                const int netnum = static_cast<int>(num(na[0], "via net"));
                if (netnum != 0) {
                    auto nit = net_num_to_id_.find(netnum);
                    if (nit != net_num_to_id_.end()) vianet = nit->second;
                }
            } else {
                const NetId named = ensure_net_name(na[0]);
                if (named >= 0) vianet = named;
            }
            if (vianet < 0) {
                warn("via on unknown net; skipped");
                continue;
            }
            Via v;
            v.net = vianet;
            v.pos = {mm_to_nm(num(aa[0], "via at")), mm_to_nm(num(aa[1], "via at"))};
            v.top_layer = top;
            v.bottom_layer = bot;
            v.outer_d_nm = mm_to_nm(num(tail_atoms(size).at(0), "via size"));
            // `(via micro ...)` marks a laser-drilled HDI via. It has its own
            // drill floor, is inert to the through-hole floor, and is exempt
            // from hole-to-hole spacing against another microvia. Dropping the
            // flag exported every microvia back as a plated through-hole.
            for (const auto& k : s->children) {
                if (!k->is_atom) continue;
                if (k->atom == "micro") v.kind = ViaKind::kMicro;
                else if (k->atom == "blind") v.kind = ViaKind::kBlind;
                else if (k->atom == "buried") v.kind = ViaKind::kBuried;
            }
            if (const SexprNode* drill = s->find_child("drill"))
                v.hole_d_nm = mm_to_nm(num(tail_atoms(drill).at(0), "via drill"));
            else
                v.hole_d_nm = v.outer_d_nm / 2;
            b.vias.push_back(v);
        }
        // Adopt the smallest via the design actually uses as the board default.
        // Dense packages (0.4-0.5mm pitch QFN/BGA) are designed with 0.2-0.3mm
        // microvias; planning their escape with a 0.6mm default via leaves no
        // legal site and reports the whole footprint infeasible.
        if (!b.vias.empty()) {
            Coord smallest = 0;
            Coord smallest_hole = 0;
            for (const auto& v : b.vias) {
                if (v.outer_d_nm <= 0) continue;
                if (smallest == 0 || v.outer_d_nm < smallest) {
                    smallest = v.outer_d_nm;
                    smallest_hole = v.hole_d_nm > 0 ? v.hole_d_nm
                                                    : v.outer_d_nm / 2;
                }
            }
            if (smallest > 0 && smallest < b.defaults.via_outer_nm) {
                b.defaults.via_outer_nm = smallest;
                b.defaults.via_hole_nm = smallest_hole;
            }
        }
    }

    // Copper fills become PlaneZone entries (issue #16 machinery): owning
    // net + layer + polygon + own island + routable. Each zone keeps its
    // own island id (no silent stitching across zones); overlapping zones
    // still bridge geometrically in the verifier. Unresolvable zones
    // (no net/layer/polygon) keep an explicit warning, never silent.
    void parse_copper_zone(const SexprNode* z) {
        Board& b = result_.board;
        NetId net = -1;
        if (const SexprNode* nn = z->find_child("net")) {
            auto a = tail_atoms(nn);
            if (!a.empty()) {
                // KiCad 10 writes a zone's net as `(net "VTT")` with no number,
                // exactly as it does for segments and pads. Calling num() on the
                // token threw `bad number 'VTT' in zone net` and rejected the
                // whole board -- the same defect class that was fixed for
                // segment/via/pad nets but missed on this path. A name resolves
                // through ensure_net_name (which mints a synthetic negative id
                // if the net table never declared it); an integer keeps the old
                // number-table lookup and the old net-0-means-unconnected skip.
                if (is_integer_atom(a[0])) {
                    int nnum = static_cast<int>(num(a[0], "zone net"));
                    if (nnum != 0) {
                        auto it = net_num_to_id_.find(nnum);
                        if (it != net_num_to_id_.end()) net = it->second;
                    }
                } else {
                    net = ensure_net_name(a[0]);
                }
            }
        }
        if (net < 0) {
            // Fall back to (net_name "...").
            std::string want;
            if (const SexprNode* nn = z->find_child("net_name")) {
                auto a = tail_atoms(nn);
                if (!a.empty()) want = a[0];
            }
            if (!want.empty()) {
                auto it = net_name_to_id_.find(want);
                if (it != net_name_to_id_.end()) net = it->second;
            }
        }
        // Copper layers listed by the zone (usually exactly one).
        std::vector<std::string> layers;
        if (const SexprNode* l = z->find_child("layers")) layers = tail_atoms(l);
        if (const SexprNode* l = z->find_child("layer")) {
            auto a = tail_atoms(l);
            layers.insert(layers.end(), a.begin(), a.end());
        }
        std::vector<LayerId> copper;
        for (const auto& l : layers) {
            if (!ends_with_ci(l, ".Cu")) continue;
            LayerId id = copper_layer(l, true);
            if (id >= 0) copper.push_back(id);
        }
        // Filled geometry wins when it names the target layer, else the
        // outline polygon. Every filled_polygon block is its OWN island.
        //
        // A zone's fill is not one polygon: KiCad emits one filled_polygon
        // block per disjoint island of copper, so a real GND pour routinely
        // arrives as hundreds of blocks (measured on drone-arm main:
        // In1.Cu /GND = 271 blocks, F.Cu /GND = 5, B.Cu /GND = 1, In2.Cu /1V1
        // = 1, In1.Cu /3V3 = 1 -- 279 blocks in total). Keeping only the LAST
        // block per layer imported that pour as a 51-vertex, 0.69 mm fragment
        // and discarded the other 270 islands, so every plane-target task
        // aimed at a plane that was not really there. Emit one PlaneZone per
        // block, each with its own island id -- which is exactly what
        // PlaneZone::island exists for.
        std::multimap<LayerId, const SexprNode*> fills_by_layer;
        for (const SexprNode* fp : z->find_all("filled_polygon")) {
            if (const SexprNode* l = fp->find_child("layer")) {
                auto a = tail_atoms(l);
                if (!a.empty()) {
                    LayerId id = copper_layer(a[0], true);
                    if (id >= 0) fills_by_layer.emplace(id, fp);
                }
            }
        }
        // Set by zone_pts when the vertex cap (not degeneracy) refused a polygon,
    // so the caller can say which. Reset per polygon.
    bool zone_pts_over_cap_ = false;
    auto zone_pts = [&](const SexprNode* poly) -> std::vector<Point> {
            std::vector<Point> out;
            zone_pts_over_cap_ = false;
            if (!poly) return out;
            const SexprNode* pts = poly->find_child("pts");
            if (!pts) return out;
            for (const SexprNode* xy : pts->find_all("xy")) {
                auto a = tail_atoms(xy);
                if (a.size() < 2) continue;
                out.push_back({mm_to_nm(num(a[0], "zone pts")), mm_to_nm(num(a[1], "zone pts"))});
                if (out.size() > kMaxZoneVertices) {
                    out.clear();
                    zone_pts_over_cap_ = true;
                    return out;  // over cap: caller warns and skips
                }
            }
            return out;
        };
        if (net < 0 || copper.empty()) {
            warn("copper zone ignored with warning: unknown net/layer (no net/layer "
                 "resolved; zones need (net N)/(net_name ..) and a copper layer)");
            return;
        }
        // A zone spanning several layers must be carried ONCE, not once per
        // layer: the loop below visits each layer and would otherwise emit
        // duplicate copies of the same zone block.
        if (fills_by_layer.empty()) {
            result_.board.unfilled_zones.push_back(to_sexpr_text(*z));
            warn("copper zone carried through UNFILLED (not used for routing) on " +
                 std::to_string(copper.size()) + " layer(s)");
            return;
        }
        bool any = false;
        for (LayerId lid : copper) {
            // Only a real copper fill counts as copper. An UNFILLED zone has
            // no filled_polygon -- its (polygon) is just the boundary. Importing
            // that outline as a solid pour makes it overlap every other net
            // inside it and fabricates clearance violations (seen on a KiCad 9
            // ESC board: a 192x39mm DGND outline became a pour and produced
            // ~70 fake "clearance 0.000mm" violations). Never fall back to the
            // outline or to another layer's fill.
            auto range = fills_by_layer.equal_range(lid);
            if (range.first == range.second) {
                warn("copper zone ignored with warning: unfilled zone (no "
                     "filled_polygon) on layer '" +
                     result_.board.layers[lid].name + "'");
                continue;
            }
            for (auto it = range.first; it != range.second; ++it) {
                std::vector<Point> poly = zone_pts(it->second);
                if (poly.size() < 3) {
                    // Distinguish the two reasons: a genuinely degenerate
                    // polygon vs one the vertex cap refused. A dropped pour is
                    // never silent, and it names the layer so the effect on
                    // plane-target tasks is traceable.
                    warn(std::string("copper zone ignored with warning: ") +
                         (zone_pts_over_cap_ ? "over vertex cap (" +
                                                   std::to_string(kMaxZoneVertices) + ")"
                                             : "degenerate polygon") +
                         " on layer '" + result_.board.layers[lid].name + "'");
                    zone_pts_over_cap_ = false;
                    continue;
                }
                PlaneZone plane;
                plane.id = static_cast<int>(b.planes.size());
                plane.net = net;
                plane.layer = lid;
                plane.poly = std::move(poly);
                plane.island = zone_seq_++;
                plane.routable = true;
                // A KiCad fill is recomputed from the zone outline, so it is
                // derived copper that yields to newly placed copper. See the
                // PlaneZone::refill comment for the measurement that makes this
                // the difference between a routeable board and a dead one.
                plane.refill = true;
                // Preserve the authored zone attributes. Both are ignored by
                // routing but change the board KiCad re-fills from, and dropping
                // them was measured as 5 priorities and 10 zone_connect tokens
                // per board collapsing to 0.
                // `(connect_pads yes|no|thru_hole_only (clearance X))`. The
                // MODE is what decides whether the pour bonds to this net pads;
                // a mode-less form reads as "no" and silently unwires them.
                if (const SexprNode* cp = z->find_child("connect_pads")) {
                    auto cpa = tail_atoms(cp);
                    if (!cpa.empty() &&
                        (cpa[0] == "yes" || cpa[0] == "no" || cpa[0] == "thru_hole_only"))
                        plane.connect_pads_mode = cpa[0];
                    if (const SexprNode* cl = cp->find_child("clearance")) {
                        auto cla = tail_atoms(cl);
                        // A clearance is a DECIMAL (0.203), so the integer-only
                        // guard would skip it and silently leave the default.
                        if (!cla.empty() && !cla[0].empty() &&
                            (std::isdigit((unsigned char)cla[0][0]) || cla[0][0] == '.' ||
                             cla[0][0] == '-'))
                            plane.connect_pads_clearance_nm =
                                mm_to_nm(num(cla[0], "zone connect_pads clearance"));
                    }
                }
                if (const SexprNode* pr = z->find_child("priority")) {
                    auto v = tail_atoms(pr);
                    if (!v.empty() && is_integer_atom(v[0]))
                        plane.priority = static_cast<int>(num(v[0], "zone priority"));
                }
                plane.refresh_bounds();  // cache the bbox once the polygon is final
                b.planes.push_back(std::move(plane));
                any = true;
            }
        }
        if (!any && !warned_zone_) {
            warn("copper zone ignored with warning: no usable polygon on any listed layer");
            warned_zone_ = true;
        }
    }

    void note_edge_point(double x, double y) {
        if (!have_edge_) {
            edge_x1_ = edge_x2_ = x;
            edge_y1_ = edge_y2_ = y;
            have_edge_ = true;
            return;
        }
        edge_x1_ = std::min(edge_x1_, x);
        edge_y1_ = std::min(edge_y1_, y);
        edge_x2_ = std::max(edge_x2_, x);
        edge_y2_ = std::max(edge_y2_, y);
    }

    static bool on_edge_cuts(const SexprNode* n) {
        const SexprNode* l = n->find_child("layer");
        if (!l) return false;
        auto a = tail_atoms(l);
        return !a.empty() && a[0] == "Edge.Cuts";
    }

    void parse_drawings_outline(const SexprNode* pcb) {
        // Issue #65: capture the Edge.Cuts geometry itself, not just its extent.
        // The records are translated by the same origin (ox, oy) as everything
        // else in finish_bounds(), so they stay consistent with the copper.
        auto pts_of = [&](const SexprNode* n) {
            std::vector<Point> out;
            const SexprNode* pts = n->find_child("pts");
            if (!pts) return out;
            for (const SexprNode* xy : pts->find_all("xy")) {
                auto a = tail_atoms(xy);
                if (a.size() >= 2)
                    out.push_back({mm_to_nm(num(a[0], "edge pts")), mm_to_nm(num(a[1], "edge pts"))});
            }
            if (const SexprNode* arc = pts->find_child("arc")) {
                std::vector<Point> seg;
                for (const char* k : {"start", "mid", "end"}) {
                    const SexprNode* c = arc->find_child(k);
                    if (!c) continue;
                    auto a = tail_atoms(c);
                    if (a.size() >= 2)
                        seg.push_back({mm_to_nm(num(a[0], "edge arc")),
                                       mm_to_nm(num(a[1], "edge arc"))});
                }
                if (seg.size() == 3) {
                    // Flatten a poly arc into a chord-sampled record chain so the
                    // model needs no arc maths; 16 segments is well inside the
                    // 0.05 mm drawing width for a board-scale radius.
                    const double ax = nm_to_mm(seg[0].x), ay = nm_to_mm(seg[0].y);
                    const double mx = nm_to_mm(seg[1].x), my = nm_to_mm(seg[1].y);
                    const double bx = nm_to_mm(seg[2].x), by = nm_to_mm(seg[2].y);
                    // Circumcentre of the three points.
                    const double d =
                        2.0 * (ax * (my - by) + mx * (by - ay) + bx * (ay - my));
                    if (std::fabs(d) > 1e-12) {
                        const double a2 = ax * ax + ay * ay, m2 = mx * mx + my * my,
                                     b2 = bx * bx + by * by;
                        const double cx = (a2 * (my - by) + m2 * (by - ay) + b2 * (ay - my)) / d;
                        const double cy = (a2 * (bx - mx) + m2 * (ax - bx) + b2 * (mx - ax)) / d;
                        const double r = std::hypot(ax - cx, ay - cy);
                        double t0 = std::atan2(ay - cy, ax - cx);
                        double tm = std::atan2(my - cy, mx - cx);
                        double t1 = std::atan2(by - cy, bx - cx);
                        auto norm = [](double t) {
                            while (t < 0) t += 2 * 3.14159265358979323846;
                            while (t >= 2 * 3.14159265358979323846) t -= 2 * 3.14159265358979323846;
                            return t;
                        };
                        t0 = norm(t0); tm = norm(tm); t1 = norm(t1);
                        double sweep = t1 - t0;
                        if (sweep < 0) sweep += 2 * 3.14159265358979323846;
                        // The mid point tells us which way round we go.
                        double to_mid = tm - t0;
                        if (to_mid < 0) to_mid += 2 * 3.14159265358979323846;
                        if (to_mid > sweep) sweep -= 2 * 3.14159265358979323846;
                        const int steps = 16;
                        for (int i = 1; i <= steps; ++i) {
                            const double t = t0 + sweep * i / steps;
                            out.push_back({mm_to_nm(cx + r * std::cos(t)),
                                           mm_to_nm(cy + r * std::sin(t))});
                        }
                    } else {
                        out.push_back(seg[2]);
                    }
                }
            }
            return out;
        };
        auto width_of = [&](const SexprNode* n) -> Coord {
            if (const SexprNode* st = n->find_child("stroke")) {
                if (const SexprNode* w = st->find_child("width")) {
                    auto a = tail_atoms(w);
                    if (!a.empty()) return mm_to_nm(num(a[0], "edge width"));
                }
            }
            if (const SexprNode* w = n->find_child("width")) {
                auto a = tail_atoms(w);
                if (!a.empty()) return mm_to_nm(num(a[0], "edge width"));
            }
            return mm_to_nm(0.05);
        };
        for (const SexprNode* g : pcb->find_all("gr_line")) {
            if (!on_edge_cuts(g)) continue;
            const SexprNode* s = g->find_child("start");
            const SexprNode* e = g->find_child("end");
            if (!s || !e) continue;
            auto sa = tail_atoms(s), ea = tail_atoms(e);
            if (sa.size() < 2 || ea.size() < 2) continue;
            note_edge_point(num(sa[0], "gr_line"), num(sa[1], "gr_line"));
            note_edge_point(num(ea[0], "gr_line"), num(ea[1], "gr_line"));
            OutlineRecord r;
            r.kind = OutlineRecord::kLine;
            r.a = {mm_to_nm(num(sa[0], "gr_line")), mm_to_nm(num(sa[1], "gr_line"))};
            r.b = {mm_to_nm(num(ea[0], "gr_line")), mm_to_nm(num(ea[1], "gr_line"))};
            r.width_nm = width_of(g);
            result_.board.outline.push_back(r);
        }
        for (const SexprNode* g : pcb->find_all("gr_arc")) {
            if (!on_edge_cuts(g)) continue;
            OutlineRecord r;
            r.kind = OutlineRecord::kArc;
            r.width_nm = width_of(g);
            for (const char* k : {"start", "mid", "end"}) {
                if (const SexprNode* c = g->find_child(k)) {
                    auto a = tail_atoms(c);
                    if (a.size() >= 2) {
                        const Point q{mm_to_nm(num(a[0], "gr_arc")), mm_to_nm(num(a[1], "gr_arc"))};
                        note_edge_point(nm_to_mm(q.x), nm_to_mm(q.y));
                        if (k[0] == 's') r.a = q;
                        else if (k[0] == 'm') r.mid = q;
                        else r.b = q;
                    }
                }
            }
            result_.board.outline.push_back(r);
        }
        for (const SexprNode* g : pcb->find_all("gr_circle")) {
            if (!on_edge_cuts(g)) continue;
            const SexprNode* c = g->find_child("center");
            const SexprNode* e = g->find_child("end");
            if (!c || !e) continue;
            auto ca = tail_atoms(c), ea = tail_atoms(e);
            if (ca.size() < 2 || ea.size() < 2) continue;
            OutlineRecord r;
            r.kind = OutlineRecord::kCircle;
            r.a = {mm_to_nm(num(ca[0], "gr_circle")), mm_to_nm(num(ca[1], "gr_circle"))};
            const Point rim{mm_to_nm(num(ea[0], "gr_circle")), mm_to_nm(num(ea[1], "gr_circle"))};
            r.radius = static_cast<Coord>(std::hypot((double)(rim.x - r.a.x),
                                                    (double)(rim.y - r.a.y)));
            r.width_nm = width_of(g);
            note_edge_point(nm_to_mm(r.a.x - r.radius), nm_to_mm(r.a.y - r.radius));
            note_edge_point(nm_to_mm(r.a.x + r.radius), nm_to_mm(r.a.y + r.radius));
            result_.board.outline.push_back(r);
        }
        for (const SexprNode* g : pcb->find_all("gr_poly")) {
            if (!on_edge_cuts(g)) continue;
            OutlineRecord r;
            r.kind = OutlineRecord::kPoly;
            r.pts = pts_of(g);
            r.width_nm = width_of(g);
            for (const auto& p : r.pts) note_edge_point(nm_to_mm(p.x), nm_to_mm(p.y));
            if (!r.pts.empty()) result_.board.outline.push_back(r);
        }
        for (const SexprNode* g : pcb->find_all("gr_rect")) {
            if (!on_edge_cuts(g)) continue;
            const SexprNode* s = g->find_child("start");
            const SexprNode* e = g->find_child("end");
            if (!s || !e) continue;
            auto sa = tail_atoms(s), ea = tail_atoms(e);
            if (sa.size() < 2 || ea.size() < 2) continue;
            note_edge_point(num(sa[0], "gr_rect"), num(sa[1], "gr_rect"));
            note_edge_point(num(ea[0], "gr_rect"), num(ea[1], "gr_rect"));
            OutlineRecord r;
            r.kind = OutlineRecord::kRect;
            r.a = {mm_to_nm(num(sa[0], "gr_rect")), mm_to_nm(num(sa[1], "gr_rect"))};
            r.b = {mm_to_nm(num(ea[0], "gr_rect")), mm_to_nm(num(ea[1], "gr_rect"))};
            r.width_nm = width_of(g);
            result_.board.outline.push_back(r);
        }
    }

    void parse_zones(const SexprNode* pcb) {
        for (const SexprNode* z : pcb->find_all("zone")) {
            bool is_keepout = z->find_child("keepout") != nullptr;
            if (!is_keepout) {
                parse_copper_zone(z);
                continue;
            }
            // Keepout rule area: bbox of its polygon points, per listed layer.
            std::vector<std::string> layers;
            if (const SexprNode* l = z->find_child("layers")) layers = tail_atoms(l);
            const SexprNode* poly = z->find_child("polygon");
            if (!poly) {
                if (const SexprNode* fill = z->find_child("fill"))
                    if (const SexprNode* island = fill->find_child("polygon")) poly = island;
            }
            const SexprNode* pts = poly ? poly->find_child("pts") : nullptr;
            if (!pts) {
                warn("keepout zone without polygon; skipped");
                continue;
            }
            bool first = true;
            double x1 = 0, y1 = 0, x2 = 0, y2 = 0;
            for (const SexprNode* xy : pts->find_all("xy")) {
                auto a = tail_atoms(xy);
                if (a.size() < 2) continue;
                double x = num(a[0], "zone pts"), y = num(a[1], "zone pts");
                if (first) {
                    x1 = x2 = x;
                    y1 = y2 = y;
                    first = false;
                } else {
                    x1 = std::min(x1, x);
                    y1 = std::min(y1, y);
                    x2 = std::max(x2, x);
                    y2 = std::max(y2, y);
                }
            }
            if (first) continue;
            warn("keepout rule area approximated by bounding box");
            // Issue #63: a KiCad keepout rule area declares WHICH objects it
            // forbids via (tracks|vias|pads|copperpour|footprints) allowed /
            // not_allowed. The importer used to ignore those atoms and record
            // every rule area as KeepoutKind::kAll, i.e. a wall against
            // everything. Measured on the dev board: it carries two
            // SOURCE_BACKED_ANALOG_REPAIR ..._PLANE_KEEPOUT areas whose body is
            // `(tracks allowed) (vias allowed) (pads allowed) (copperpour
            // not_allowed)` -- they forbid only ZONE COPPER, which is a pour
            // constraint, yet we reported 36 `trace enters keepout` violations
            // KiCad's own DRC does not. Read the atoms and skip a rule area
            // that forbids none of the objects this router places.
            auto allowed = [&](const char* key) -> bool {
                const SexprNode* ko = z->find_child("keepout");
                if (ko == nullptr) return true;  // absent atom: KiCad default
                const SexprNode* a = ko->find_child(key);
                if (a == nullptr) return true;
                const std::vector<std::string> t = tail_atoms(a);
                return !t.empty() && t.front() == "allowed";
            };
            const bool blocks_tracks = !allowed("tracks");
            const bool blocks_vias = !allowed("vias");
            const bool blocks_pads = !allowed("pads");
            if (!blocks_tracks && !blocks_vias && !blocks_pads) continue;
            KeepoutKind kk = KeepoutKind::kAll;
            if (!blocks_tracks && blocks_vias) kk = KeepoutKind::kVia;
            else if (blocks_tracks && !blocks_vias) kk = KeepoutKind::kWire;
            else if (!blocks_tracks && !blocks_vias && blocks_pads) kk = KeepoutKind::kPlace;
            for (const auto& l : layers) {
                LayerId lid = copper_layer(l, true);
                if (lid < 0) continue;
                Keepout k;
                k.rect = {mm_to_nm(x1), mm_to_nm(y1), mm_to_nm(x2), mm_to_nm(y2)};
                k.layer = lid;
                k.reason = "kicad-keepout";
                k.kind = kk;
                result_.board.keepouts.push_back(k);
            }
        }
    }

    void finalize_bounds() {
        Board& b = result_.board;
        double x0, y0, x1, y1;
        if (have_edge_) {
            x0 = edge_x1_;
            y0 = edge_y1_;
            x1 = edge_x2_;
            y1 = edge_y2_;
        } else {
            // Fall back to copper bbox + 5mm margin.
            bool first = true;
            x0 = y0 = x1 = y1 = 0;
            auto note = [&](double x, double y) {
                if (first) {
                    x0 = x1 = x;
                    y0 = y1 = y;
                    first = false;
                } else {
                    x0 = std::min(x0, x);
                    y0 = std::min(y0, y);
                    x1 = std::max(x1, x);
                    y1 = std::max(y1, y);
                }
            };
            for (const auto& t : b.terminals) note(nm_to_mm(t.pos.x), nm_to_mm(t.pos.y));
            for (const auto& t : b.traces) {
                note(nm_to_mm(t.a.x), nm_to_mm(t.a.y));
                note(nm_to_mm(t.b.x), nm_to_mm(t.b.y));
            }
            if (first) throw BoardError(InputKind::kInvalid, "empty board: no geometry found");
            x0 -= 5;
            y0 -= 5;
            x1 += 5;
            y1 += 5;
            warn("no Edge.Cuts outline; bounds derived from copper bbox + 5mm");
        }
        double ox = x0, oy = y0;
        // Translate so the board origin is (0,0).
        for (auto& t : b.terminals) {
            t.pos.x -= mm_to_nm(ox);
            t.pos.y -= mm_to_nm(oy);
        }
        for (auto& t : b.mechanical_pads) {
            t.pos.x -= mm_to_nm(ox);
            t.pos.y -= mm_to_nm(oy);
        }
        for (auto& t : b.traces) {
            t.a.x -= mm_to_nm(ox);
            t.a.y -= mm_to_nm(oy);
            t.b.x -= mm_to_nm(ox);
            t.b.y -= mm_to_nm(oy);
        }
        for (auto& v : b.vias) {
            v.pos.x -= mm_to_nm(ox);
            v.pos.y -= mm_to_nm(oy);
        }
        for (auto& k : b.keepouts) {
            k.rect = {k.rect.x1 - mm_to_nm(ox), k.rect.y1 - mm_to_nm(oy),
                      k.rect.x2 - mm_to_nm(ox), k.rect.y2 - mm_to_nm(oy)};
        }
        for (auto& z : b.planes) {
            for (auto& p : z.poly) {
                p.x -= mm_to_nm(ox);
                p.y -= mm_to_nm(oy);
            }
            // The cached bbox AND the edge grid are derived FROM `poly`, so
            // translating the polygon above invalidates both. They were built by
            // refresh_bounds() when the polygon was parsed, i.e. BEFORE this
            // origin shift, which left every plane's cache offset by exactly
            // (ox, oy) from its own geometry.
            //
            // Consequence, measured on esc-console (origin 44.10,14.00) with
            // bench/pad_in_plane_probe: 48 of 48 planes had a stale bbox, e.g.
            // plane 19 cached x[88.74..103.18] y[39.23..49.62] while its real
            // polygon spanned a different region. `copper_touch_generic` uses
            // that box as its EXACT prefilter (`bbox->intersects(r)`, documented
            // as exact precisely because it is assumed to bound the polygon), so
            // a pad sitting inside the true pour was rejected before any vertex
            // test: centre_inside=1 but rect_hits=0. That is why the router
            // reported 185 unconnected terminals (DGND 56) where KiCad reported
            // 68 items (DGND 5) on the same board, and why plane-access tasks
            // timed out instead of resolving.
            z.refresh_bounds();
        }
        // Issue #65: the outline rides the same origin shift as the copper, or
        // the emitted Edge.Cuts would sit offset from the pads it frames.
        const Coord odx = mm_to_nm(ox), ody = mm_to_nm(oy);
        for (auto& r : b.outline) {
            r.a.x -= odx;
            r.a.y -= ody;
            r.b.x -= odx;
            r.b.y -= ody;
            r.mid.x -= odx;
            r.mid.y -= ody;
            for (auto& p : r.pts) {
                p.x -= odx;
                p.y -= ody;
            }
        }
        b.width_nm = mm_to_nm(x1 - x0);
        b.height_nm = mm_to_nm(y1 - y0);
        if (b.width_nm <= 0 || b.height_nm <= 0)
            throw BoardError(InputKind::kInvalid, "degenerate board outline");
    }
};

class KicadPcbImporterImpl : public BoardImporter {
  public:
    std::string format_name() const override { return "kicad_pcb"; }
    bool claims(const std::string& path, const std::string& head_bytes) const override {
        if (ends_with_ci(path, ".kicad_pcb")) return true;
        return head_bytes.find("(kicad_pcb") != std::string::npos;
    }
    ImportResult import_file(const std::string& path) const override {
        std::ifstream f(path, std::ios::binary);
        if (!f) throw BoardError(InputKind::kInvalid, "cannot open file: " + path);
        std::ostringstream ss;
        ss << f.rdbuf();
        ImportResult r = import_text(ss.str(), path);
        // Honour the design's own clearance rule from the sibling project
        // file. KiCad demos with min_clearance 0 are not violated by 0.14mm
        // pad gaps; applying our 0.15mm default would report phantom DRC
        // errors on every one of them.
        apply_project_rules(path, r.board, r.warnings);
        apply_dru_via_rules(path, r.board, r.warnings);
        return r;
    }

    // Read <base>.kicad_dru and adopt the UNCONDITIONAL via constraints it
    // declares. This is the difference between inventing violations and
    // agreeing with KiCad: microarch_8l carries `(constraint annular_width
    // (min 0.05mm))` conditioned only on `A.Type == 'Via'`, which is exactly
    // the board-wide annular floor, and its own comment explains that the
    // 0.20/0.10 laser microvias are legal only because of it. Without this the
    // verifier reported 376 microvia rows where kicad-cli 9.0.7 reported none.
    //
    // Deliberately narrow, because we cannot evaluate KiCad's condition
    // language: a constraint is adopted only when its condition is either
    // absent or matches EVERY object we would apply it to (`A.Type == 'Via'`
    // for via floors). Anything else -- a footprint- or area-scoped rule, an
    // `A.NetClass == ...` rule, a negative `edge_clearance` exception -- is
    // left to KiCad and reported, never silently applied to the whole board.
    static void apply_dru_via_rules(const std::string& board_path, Board& board,
                                    std::vector<std::string>& warnings) {
        const std::size_t dot = board_path.find_last_of('.');
        if (dot == std::string::npos) return;
        const std::string dru = board_path.substr(0, dot) + ".kicad_dru";
        std::ifstream df(dru, std::ios::binary);
        if (!df) return;
        std::ostringstream ds;
        ds << df.rdbuf();
        // A .kicad_dru is a SEQUENCE of top-level forms -- `(version 1)` then
        // one `(rule ...)` per rule -- and is NOT wrapped in a single
        // s-expression. parse_sexpr returns a synthetic root whose CHILDREN are
        // those top-level forms, so the rules live one level down, not at the
        // root. (Reading `root->head()` therefore matched nothing at all, and
        // silently adopted no rule on any board.)
        std::unique_ptr<SexprNode> root;
        try {
            root = parse_sexpr(ds.str());
        } catch (...) {
            return;  // unparseable .dru: keep the project floors
        }
        if (!root) return;
        for (const auto& form : root->children) {
            if (!form || form->is_atom || form->head() != "rule") continue;
            const SexprNode& rule = *form;
            // A rule whose condition we cannot evaluate is skipped entirely,
            // never applied board-wide. See the note above.
            bool adopt = true;
            for (const auto& c : rule.children) {
                if (!c || c->is_atom || c->head() != "condition") continue;
                if (c->children.size() < 2) continue;
                const std::string cond = c->children[1]->atom;
                if (cond.find("Via") == std::string::npos) adopt = false;
            }
            if (!adopt) continue;
            for (const auto& c : rule.children) {
                if (!c || c->is_atom || c->head() != "constraint") continue;
                // `children[0]` is the head atom "constraint"; the constraint
                // KIND is children[1]. Reading children[0] here compared the
                // literal word "constraint" against "annular_width" and
                // adopted nothing on every board.
                if (c->children.size() < 2) continue;
                const std::string kind = c->children[1]->atom;
                // Read the `(min <len>)` operand.
                double min_mm = -1.0;
                for (const auto& op : c->children) {
                    if (!op || op->is_atom) continue;
                    if (op->head() != "min" || op->children.size() < 2) continue;
                    std::string v = op->children[1]->atom;
                    const std::size_t mm = v.find("mm");
                    if (mm != std::string::npos) v = v.substr(0, mm);
                    try {
                        min_mm = std::stod(v);
                    } catch (...) {
                        min_mm = -1.0;
                    }
                }
                if (min_mm < 0.0) continue;
                if (kind == "annular_width") {
                    board.defaults.min_via_annular_nm = mm_to_nm(min_mm);
                    warnings.push_back("dru: annular_width floor " +
                                       std::to_string(min_mm) + "mm adopted");
                } else if (kind == "via_diameter")
                    board.defaults.min_via_diameter_nm = mm_to_nm(min_mm);
                else if (kind == "hole_size")
                    board.defaults.min_through_hole_nm = mm_to_nm(min_mm);
            }
        }
    }

    // Read <base>.kicad_pro next to the board and adopt the design's own rules.
    // Best effort: a missing/malformed project keeps the board defaults and
    // never fails the import.
    //
    // KiCad 9 moved net classes OUT of the .kicad_pcb: `(net_class ...)` blocks
    // are gone (all four real boards in this repo have zero of them) and the
    // classes live in the sibling project file under a **TOP-LEVEL**
    // `net_settings` key, NOT under `board`. The previous version of this
    // function looked them up inside `board`, so no class was ever adopted and
    // every net ran on our built-in 0.15mm/0.2mm defaults. That produced
    // thousands of phantom DRC violations on boards KiCad's own DRC passes
    // (drone-arm main: 376 on the dev board, 9216 on the SDR -- pure width
    // artefacts, since those boards legitimately route 0.09mm and 0.15mm).
    //
    // Four values are adopted, in this precedence order:
    //   1. design_settings.rules.min_track_width  -> a HARD floor for every
    //      net. This is the actual DRC constraint; the net class `track_width`
    //      is only the interactive-routing default and is routinely wider.
    //   2. design_settings.rules.min_clearance    -> board clearance default.
    //   3. net_settings.classes[Default]          -> Default-class clearance
    //      and via geometry (the class `track_width` is deliberately NOT used
    //      as a minimum; see (1)).
    //   4. net_settings.netclass_patterns         -> per-net min width and
    //      min clearance, via KiCad's own pattern matching.
    //
    // Pattern semantics (KiCad 9): a pattern without a '/' is matched against
    // the net name's last path component AND the full name; a pattern with a
    // '/' is matched against the full path. '*' is a wildcard. Explicit
    // per-class `track_width`/`clearance` values apply as net-class minimums
    // only when the class is actually narrower than the board default, so a
    // "Power" class at 0.3mm does not retroactively invalidate a thin signal
    // trace on a DIFFERENT net.
    static void apply_project_rules(const std::string& board_path, Board& board,
                                    std::vector<std::string>& warnings) {
        const std::size_t dot = board_path.find_last_of('.');
        if (dot == std::string::npos) return;
        const std::string proj = board_path.substr(0, dot) + ".kicad_pro";
        std::ifstream pf(proj, std::ios::binary);
        if (!pf) return;
        std::ostringstream ps;
        ps << pf.rdbuf();
        std::string text = ps.str();
        if (text.empty()) return;
        JsonValue j;
        try {
            j = parse_json(text);
        } catch (...) {
            return;
        }
        if (!j.is_object()) return;

        // ---- (1) and (2): the hard DRC constraints. ----
        double hard_min_width_mm = -1.0;
        double min_clearance_mm = -1.0;
        double min_through_hole_mm = -1.0;
        double min_via_dia_mm = -1.0;
        double min_via_annular_mm = -1.0;
        double min_hole_clearance_mm = -1.0;
        double min_hole_to_hole_mm = -1.0;
        double min_copper_edge_mm = -1.0;
        double min_microvia_drill_mm = -1.0;
        double min_microvia_dia_mm = -1.0;
        bool allow_blind_buried_vias = false;
        bool allow_microvias = false;
        if (const JsonValue* b = j.find("board")) {
            if (const JsonValue* ds = b->find("design_settings")) {
                if (const JsonValue* rules = ds->find("rules")) {
                    hard_min_width_mm = rules->get_number("min_track_width", -1.0);
                    min_clearance_mm = rules->get_number("min_clearance", -1.0);
                    min_through_hole_mm = rules->get_number("min_through_hole_diameter", -1.0);
                    min_via_dia_mm = rules->get_number("min_via_diameter", -1.0);
                    min_via_annular_mm = rules->get_number("min_via_annular_width", -1.0);
                    min_hole_clearance_mm = rules->get_number("min_hole_clearance", -1.0);
                    min_hole_to_hole_mm = rules->get_number("min_hole_to_hole", -1.0);
                    min_copper_edge_mm = rules->get_number("min_copper_edge_clearance", -1.0);
                    min_microvia_drill_mm = rules->get_number("min_microvia_drill", -1.0);
                    min_microvia_dia_mm = rules->get_number("min_microvia_diameter", -1.0);
                    // Blind/buried permission. KiCad's default when the key is
                    // absent is through-vias only, so an absent key maps to
                    // false rather than "unknown": every release board on this
                    // machine omits both keys and is in fact through-only.
                    allow_blind_buried_vias = rules->get_bool("allow_blind_buried_vias", false);
                    allow_microvias = rules->get_bool("allow_microvias", false);
                }
            }
        }

        // ---- (3): net classes + patterns. ----
        // DRC acceptance tolerance (design_settings.rules.max_error). See
        // BoardDefaults::max_error_nm: this is the slack KiCad itself allows
        // before reporting a marginal shortfall, not a manufacture floor.
        if (const JsonValue* b2 = j.find("board")) {
            if (const JsonValue* ds2 = b2->find("design_settings")) {
                if (const JsonValue* r2 = ds2->find("rules")) {
                    const double me = r2->get_number("max_error", 0.0);
                    if (me > 0.0) board.defaults.max_error_nm = mm_to_nm(me);
                }
            }
        }

        struct ClassRules {
            double clearance_mm = -1.0;
            double via_dia_mm = -1.0;
            double via_drill_mm = -1.0;
            double track_width_mm = -1.0;
        };
        std::map<std::string, ClassRules> classes;
        struct PatternRule {
            std::string netclass;
            std::string pattern;
        };
        std::vector<PatternRule> patterns;
        if (const JsonValue* ns = j.find("net_settings")) {
            if (const JsonValue* cs = ns->find("classes")) {
                for (const auto& c : cs->as_array()) {
                    const std::string name = c.get_string("name");
                    if (name.empty()) continue;
                    ClassRules r;
                    r.clearance_mm = c.get_number("clearance", -1.0);
                    r.via_dia_mm = c.get_number("via_diameter", -1.0);
                    r.via_drill_mm = c.get_number("via_drill", -1.0);
                    r.track_width_mm = c.get_number("track_width", -1.0);
                    classes[name] = r;
                }
            }
            if (const JsonValue* ps2 = ns->find("netclass_patterns")) {
                for (const auto& p : ps2->as_array()) {
                    PatternRule r;
                    r.netclass = p.get_string("netclass");
                    r.pattern = p.get_string("pattern");
                    if (!r.netclass.empty() && !r.pattern.empty())
                        patterns.push_back(std::move(r));
                }
            }
        }

        if (hard_min_width_mm >= 0.0)
            board.defaults.min_track_width_nm = mm_to_nm(hard_min_width_mm);

        // Issue #62: `min_track_width: 0` is an EXPLICIT "no minimum" in KiCad,
        // not a missing key. The dev board ships exactly that (`min_track_width
        // 0.0`, `min_clearance 0.08`) while drawing both 0.100 mm and 0.127 mm
        // traces, and KiCad's own DRC reports ZERO width violations on it.
        // Reading the 0 as "unset" fell back to our built-in 0.20 mm default;
        // substituting the Default class width instead still reported 442
        // `0.100000mm below 0.127000mm` hits, because the class width is the
        // interactive default, not a floor. The honest reading is that this
        // design imposes no width floor at all, so the verifier must not
        // invent one -- record that state and skip the check.
        if (hard_min_width_mm == 0.0) {
            board.defaults.min_track_width_nm = 0;
            board.defaults.width_floor_absent = true;
        }

        // Resolve the Default class FIRST so its clearance can serve as the
        // board default when design_settings is absent (older project files).
        auto cls = [&](const std::string& n) -> const ClassRules* {
            auto it = classes.find(n);
            return it == classes.end() ? nullptr : &it->second;
        };
        if (min_clearance_mm < 0.0) {
            if (const ClassRules* d = cls("Default")) min_clearance_mm = d->clearance_mm;
        }
        if (min_clearance_mm >= 0.0) board.defaults.clearance_nm = mm_to_nm(min_clearance_mm);
        // Issue #67: a project minimum of 0 is NOT "no clearance" -- it only
        // means design_settings imposes no floor, and the applicable net
        // class's clearance still applies. KiCad enforces the LARGER of the
        // two; measured with kicad-cli 9.0.7 on a real project file:
        //   min_clearance 0.00 + Default 0.20 -> "netclass 'Default'
        //       clearance 0.2000 mm; actual 0.1000 mm"
        //   min_clearance 0.30 + Default 0.20 -> "board minimum clearance
        //       0.3000 mm; actual 0.2500 mm"
        // A netless pad has no class of its own, so the Default class is the
        // one that governs its gap to routed copper (verified: the netless
        // case also reports "netclass 'Default' clearance ...", not a board
        // minimum). Both inputs are kept distinct on BoardDefaults so a caller
        // can report which one bound, while `clearance_nm` holds their max --
        // the value every clearance query actually needs.
        {
            const ClassRules* dflt = cls("Default");
            const double class_mm = dflt ? dflt->clearance_mm : -1.0;
            if (class_mm >= 0.0) board.defaults.default_class_clearance_nm = mm_to_nm(class_mm);
            if (min_clearance_mm >= 0.0)
                board.defaults.project_min_clearance_nm = mm_to_nm(min_clearance_mm);
            const Coord effective = std::max(board.defaults.project_min_clearance_nm,
                                             board.defaults.default_class_clearance_nm);
            // Only raise. A project that declares neither key keeps the
            // importer's own default rather than being torn down to zero.
            if (effective > board.defaults.clearance_nm)
                board.defaults.clearance_nm = effective;
        }
        if (const ClassRules* d = cls("Default")) {
            // Only adopt via geometry when the design actually specifies it;
            // a 0 means "inherit", not "zero-sized via".
            if (d->via_dia_mm > 0.0) board.defaults.via_outer_nm = mm_to_nm(d->via_dia_mm);
            if (d->via_drill_mm > 0.0) board.defaults.via_hole_nm = mm_to_nm(d->via_drill_mm);
            // Issue #62: when the design imposes no width floor, the class
            // `track_width` is still the right PREFERENCE for new copper --
            // routing 0.20 mm on a board drawn at 0.127 mm would needlessly
            // consume corridor space (and looks wrong on the board).
            if (board.defaults.width_floor_absent && d->track_width_mm > 0.0)
                board.defaults.trace_width_nm = mm_to_nm(d->track_width_mm);
        }

        // ---- Hole / via floors (DRC parity) ----
        // KiCad validates five hole constraints that were previously dropped
        // here entirely (`min_through_hole_diameter`, `min_via_diameter`,
        // `min_via_annular_width`, `min_hole_clearance`, `min_hole_to_hole`);
        // none of those keys was read anywhere in src/, so an emitted via could
        // sit below the board's own PTH floor and only KiCad's DRC would say
        // so. Verified with kicad-cli 9.0.7: a 0.200/0.100 via against a
        // min_via_annular_width of 0.100 reports
        //   "Annular width (board setup constraints min annular width 0.1000 mm;
        //    actual 0.0500 mm)".
        //
        // Two of the five are unconditional floors, so honouring them can never
        // make copper illegal and they are clamped UP (never down):
        //   * min_through_hole_diameter -> via_hole_nm
        //   * min_via_diameter          -> via_outer_nm
        // A class value already above the floor is never shrunk.
        //
        // The annular floor is deliberately NOT clamped: a `.kicad_dru` can
        // override it with `(constraint annular_width (min ...))` -- the
        // microarch board relaxes 0.100 mm to 0.050 mm exactly that way, and
        // this importer does not evaluate .kicad_dru conditions. Silently
        // widening every via would override a designer's explicit choice, so
        // the floor is recorded and surfaced instead.
        //
        // The remaining floors constrain PLACEMENT, which the router does not
        // check at all. Per the project goal ("unsupported rules must be
        // surfaced and fail safely") they are recorded AND warned about, so a
        // caller can never mistake silence for compliance.
        if (min_through_hole_mm > 0.0) {
            board.defaults.min_through_hole_nm = mm_to_nm(min_through_hole_mm);
            if (board.defaults.via_hole_nm < board.defaults.min_through_hole_nm)
                board.defaults.via_hole_nm = board.defaults.min_through_hole_nm;
        }
        if (min_via_dia_mm > 0.0) {
            board.defaults.min_via_diameter_nm = mm_to_nm(min_via_dia_mm);
            if (board.defaults.via_outer_nm < board.defaults.min_via_diameter_nm)
                board.defaults.via_outer_nm = board.defaults.min_via_diameter_nm;
        }
        // A floor can never exceed the barrel it surrounds; keep the pairing
        // sane if a project declares a drill wider than its own via diameter.
        if (board.defaults.via_outer_nm < board.defaults.via_hole_nm)
            board.defaults.via_outer_nm = board.defaults.via_hole_nm;

        // These four floors are checked by `router verify` (see the hole and
        // edge blocks in src/verifier.cpp) but are NOT consulted by the path
        // search, so the router can still commit copper that violates them and
        // the run will report the violation instead of avoiding it. The wording
        // says exactly that: an earlier version claimed the rules were not
        // enforced at all, which stopped being true once the verifier learned
        // them, and "not enforced" vs "not avoided while routing" leads a
        // reader to very different conclusions about a clean verdict.
        auto mm_warn = [&](const char* key, double v, const char* note) {
            std::ostringstream w;
            w << "project rule " << key << " = " << v
              << "mm is checked by `router verify` but is not consulted while"
                 " routing"
              << note << "; confirm with KiCad DRC before trusting a clean verdict";
            warnings.push_back(w.str());
        };
        if (min_via_annular_mm > 0.0) {
            board.defaults.min_via_annular_nm = mm_to_nm(min_via_annular_mm);
            mm_warn("min_via_annular_width", min_via_annular_mm,
                    " (and is not clamped: a .kicad_dru may legitimately relax it,"
                    " which the importer does not evaluate)");
        }
        if (min_hole_clearance_mm > 0.0) {
            board.defaults.min_hole_clearance_nm = mm_to_nm(min_hole_clearance_mm);
            mm_warn("min_hole_clearance", min_hole_clearance_mm, "");
        }
        if (min_hole_to_hole_mm > 0.0) {
            board.defaults.min_hole_to_hole_nm = mm_to_nm(min_hole_to_hole_mm);
            mm_warn("min_hole_to_hole", min_hole_to_hole_mm, "");
        }
        if (min_copper_edge_mm > 0.0) {
            board.defaults.min_copper_edge_clearance_nm = mm_to_nm(min_copper_edge_mm);
            mm_warn("min_copper_edge_clearance", min_copper_edge_mm, "");
        }
        // HDI floors. `min_microvia_drill` is a real constraint the verifier
        // enforces: a microvia drill below it reports microvia_drill_out_of_range
        // in KiCad, and the through-hole floor is inert for microvias. It is
        // NOT clamped into the default style, because the default style is the
        // through-hole via the router places, and microvias are inherited copper
        // rather than something the router emits.
        // Via-kind permission. Absent key means through-only (KiCad's own
        // default), which is why this is read unconditionally rather than behind
        // an "is the key present" test.
        board.defaults.allow_blind_buried_vias = allow_blind_buried_vias;
        board.defaults.allow_microvias = allow_microvias;
        if (min_microvia_drill_mm > 0.0) {
            board.defaults.min_microvia_drill_nm = mm_to_nm(min_microvia_drill_mm);
            mm_warn("min_microvia_drill", min_microvia_drill_mm, "");
        }
        // `min_microvia_diameter` is recorded for reporting but deliberately NOT
        // enforced: measured with kicad-cli, one and the same 0.20/0.10 microvia
        // is clean under devboard's and microarch's projects and a violation
        // under drone's and sdr's, and microarch only reaches 0.20 because its
        // .kicad_dru explicitly relaxes the constraint. Firing it would invent
        // violations on a board whose designer permitted the geometry.
        if (min_microvia_dia_mm > 0.0) {
            board.defaults.min_microvia_diameter_nm = mm_to_nm(min_microvia_dia_mm);
            mm_warn("min_microvia_diameter", min_microvia_dia_mm,
                    " (and is not enforced: the effective floor is project- and"
                    " .kicad_dru-dependent, which the importer does not evaluate)");
        }

        if (patterns.empty()) return;

        // KiCad 9 pattern matching. `*` is the only wildcard; matching is
        // case-sensitive on the net PATH, and a pattern without '/' applies to
        // the leaf name (this is why the dev board lists bare names such as
        // "VCC1V8_DVP" alongside full "/sheet/net" paths).
        auto glob_match = [](const char* pat, const char* str) {
            // Iterative wildcard match (no recursion: patterns are short but
            // there are hundreds of nets).
            const char* star = nullptr;
            const char* mark = nullptr;
            while (*str) {
                if (*pat == '*') {
                    star = pat++;
                    mark = str;
                } else if (*pat == *str) {
                    ++pat;
                    ++str;
                } else if (star) {
                    pat = star + 1;
                    str = ++mark;
                } else {
                    return false;
                }
            }
            while (*pat == '*') ++pat;
            return *pat == '\0';
        };
        auto leaf_of = [](const std::string& name) -> std::string {
            const std::size_t s = name.find_last_of('/');
            return s == std::string::npos ? name : name.substr(s + 1);
        };
        for (auto& net : board.nets) {
            const std::string leaf = leaf_of(net.name);
            for (const auto& pr : patterns) {
                const bool has_slash = pr.pattern.find('/') != std::string::npos;
                const bool hit = has_slash
                                     ? glob_match(pr.pattern.c_str(), net.name.c_str())
                                     : (glob_match(pr.pattern.c_str(), leaf.c_str()) ||
                                        glob_match(pr.pattern.c_str(), net.name.c_str()));
                if (!hit) continue;
                const ClassRules* r = cls(pr.netclass);
                // Per-net width floors come from the HARD design rule only;
                // the class track_width is an interactive default. What the
                // class does contribute is its clearance: a class declaring a
                // WIDER clearance than the board default is a real constraint
                // on the nets that belong to it (e.g. RF50 at 0.15mm versus a
                // 0.089mm default on the dev board).
                if (r && r->clearance_mm > 0.0) {
                    const Coord c = mm_to_nm(r->clearance_mm);
                    if (!net.has_min_clearance || c > net.min_clearance_nm) {
                        net.has_min_clearance = true;
                        net.min_clearance_nm = c;
                    }
                }
                break;  // first matching pattern wins, as in KiCad
            }
        }
    }
    ImportResult import_text(const std::string& text, const std::string& path) const {
        return KicadImport().run(text, path);
    }
};

}  // namespace

const BoardImporter& kicad_importer_singleton() {
    static const KicadPcbImporterImpl kInstance;
    return kInstance;
}

bool KicadPcbImporter::claims(const std::string& path, const std::string& head_bytes) const {
    return kicad_importer_singleton().claims(path, head_bytes);
}

ImportResult KicadPcbImporter::import_file(const std::string& path) const {
    return kicad_importer_singleton().import_file(path);
}

ImportResult KicadPcbImporter::import_text(const std::string& text, const std::string& path) const {
    return static_cast<const KicadPcbImporterImpl&>(kicad_importer_singleton())
        .import_text(text, path);
}

}  // namespace copperline

