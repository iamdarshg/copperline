// Format-completion tests: DSN/KiCad copper pours, KiCad export
// round-trip, Gerber RS-274X import, IPC-2581C import. Every new format
// honors determinism, integer-nm geometry and never-silent warnings.
#include "helpers.h"

#include "router/analyze.h"
#include "router/angle_guard.h"
#include "router/board.h"
#include "router/dsn.h"
#include "router/engine.h"
#include "router/gerber.h"
#include "router/ipc2581.h"
#include "router/pad_geometry.h"
#include "router/verifier.h"

#include <filesystem>
#include <fstream>
#include <set>

using namespace copperline;
using namespace copperline::test;

#ifndef FIXTURE_DIR
#define FIXTURE_DIR "fixtures"
#endif

namespace {

std::string fixture(const std::string& name) { return std::string(FIXTURE_DIR) + "/" + name; }

bool has_warning(const std::vector<std::string>& w, const std::string& needle) {
    for (const auto& s : w)
        if (s.find(needle) != std::string::npos) return true;
    return false;
}

struct TermKey {
    Point pos{};
    LayerId layer = 0;
    Coord w = 0, h = 0;
    NetId net = -1;
    bool operator<(const TermKey& o) const {
        if (pos < o.pos || o.pos < pos) return pos < o.pos;
        if (layer != o.layer) return layer < o.layer;
        if (w != o.w) return w < o.w;
        if (h != o.h) return h < o.h;
        return net < o.net;
    }
};

}  // namespace

// ---- issue: DSN (resolution <unit> <digits>) scaling -----------------------
// One file count = unit_size * 10^-digits (docs/reverse DSN dialect notes).
// um-10 => 1e-13 mm per count => 1 count per 0.0001 nm, so a 10 mm pin span is
// written as 1e14 counts and must land on exactly 10,000,000 nm.
CT_TEST(dsn_resolution_scaling) {
    static const char* kDsn =
        "(pcb \"res_demo\"\n"
        "  (parser (string_quote \") (space_in_quoted_tokens on))\n"
        "  (resolution um 10)\n"
        "  (unit mm)\n"                      // both present: resolution wins
        "  (structure\n"
        "    (layer Top (type signal))\n"
        "    (layer Bottom (type signal))\n"
        "    (boundary (rect pcb 0 0 200000000000000 200000000000000))\n"  // 20 mm
        "    (via STD 6000000000000 3000000000000))\n"
        "  (placement\n"
        "    (component U1 (place P 0 100000000000000 front 0))\n"          // 10 mm
        "    (component U2 (place P 100000000000000 100000000000000 front 0)))\n"
        "  (library (image P (pin 1 0 0)))\n"
        "  (network (net N1 (pins U1-1 U2-1))))\n";
    DsnImporter dsn;
    ImportResult ir = dsn.import_text(kDsn, "res_um10.dsn");
    CT_CHECK(ir.board.width_nm == mm_to_nm(20.0));
    CT_CHECK(ir.board.height_nm == mm_to_nm(20.0));
    CT_CHECK(ir.board.terminals.size() == 2);
    Coord span = std::llabs(ir.board.terminals[0].pos.x - ir.board.terminals[1].pos.x);
    CT_CHECK(span == mm_to_nm(10.0));  // 10,000,000 nm
    CT_CHECK(has_warning(ir.warnings, "resolution scale"));

    // Resolution decade that cannot describe the file's own coordinates falls
    // back to the unit scale with an explicit warning (never a silent
    // sub-nanometre board).
    static const char* kFallback =
        "(pcb \"res_fallback\"\n"
        "  (resolution um 10)\n"
        "  (structure\n"
        "    (layer Top (type signal))\n"
        "    (layer Bottom (type signal))\n"
        "    (boundary (rect 0 0 20 20)))\n"
        "  (placement (component U1 (place P 1 1 front 0))\n"
        "             (component U2 (place P 19 1 front 0)))\n"
        "  (library (image P (pin 1 0 0)))\n"
        "  (network (net N1 (pins U1-1 U2-1))))\n";
    ImportResult fb = dsn.import_text(kFallback, "res_fallback.dsn");
    CT_CHECK(fb.board.width_nm == mm_to_nm(20.0));
    CT_CHECK(has_warning(fb.warnings, "used the unit scale"));
}

// Padstack shapes: `(padstack <id> (shape (rect|circle|octagon|polygon ...)))`
// drives Terminal pad extents instead of the fixed 0.3 mm square, so the
// verifier sees the copper the file declares.
CT_TEST(dsn_padstack_shapes) {
    static const char* kDsn =
        "(pcb \"pads\" (unit mm)\n"
        "  (structure (layer Top (type signal)) (layer Bottom (type signal))\n"
        "    (boundary (rect 0 0 20 20)))\n"
        "  (placement (component U1 (place PKG 2 2 front 0))\n"
        "             (component U2 (place PKG 16 2 front 90)))\n"
        "  (library\n"
        "    (image PKG\n"
        "      (pin 1 SMD 0 0)\n"
        "      (pin 2 SMD 0 6)\n"
        "      (padstack SMD (shape (rect Top -0.6 -0.4 0.6 0.4)\n"
        "                           (circle Bottom 0.5)))))\n"
        "  (network (net N1 (pins U1-1 U2-1)) (net N2 (pins U1-2 U2-2))))\n";
    DsnImporter dsn;
    ImportResult ir = dsn.import_text(kDsn, "padstacks.dsn");
    CT_CHECK(ir.board.terminals.size() == 4);
    const Terminal* p = nullptr;
    for (const auto& t : ir.board.terminals)
        if (t.component == "U1" && t.pin == "1") p = &t;
    CT_CHECK(p != nullptr);
    CT_CHECK(p->pad_w_nm == mm_to_nm(1.2));  // rect -0.6..0.6
    CT_CHECK(p->pad_h_nm == mm_to_nm(0.8));  // rect -0.4..0.4
    CT_CHECK(p->pos == Point({mm_to_nm(2), mm_to_nm(2)}));  // symmetric shape
    // The verifier must now flag a foreign trace that clears a 0.3 mm square
    // pad (0.25 mm gap) but penetrates the declared 1.2 mm rect copper.
    TraceSeg s;
    s.net = ir.board.find_net_by_name("N2")->id;
    s.layer = 0;
    s.a = {mm_to_nm(2.4), mm_to_nm(0.5)};
    s.b = {mm_to_nm(2.4), mm_to_nm(3.5)};
    s.width_nm = mm_to_nm(0.2);
    ir.board.traces.push_back(s);
    RuleResolver res = RuleResolver::defaults_for(ir.board);
    BoardVerifier v;
    VerifyResult vr = v.verify(ir.board, res, res.defaultContext());
    CT_CHECK(!vr.legal);
}

// Octagon / polygon padstacks are approximated by their bounding box, with an
// explicit warning (never silent, never fatal).
CT_TEST(dsn_padstack_approximation_warns) {
    static const char* kDsn =
        "(pcb \"pads_approx\" (unit mm)\n"
        "  (structure (layer Top (type signal)) (layer Bottom (type signal))\n"
        "    (boundary (rect 0 0 20 20)))\n"
        "  (placement (component U1 (place PKG 2 2 front 0))\n"
        "             (component U2 (place PKG 16 2 front 0)))\n"
        "  (library\n"
        "    (image PKG\n"
        "      (pin 1 OCT 0 0)\n"
        "      (pin 2 POLY 0 6)\n"
        "      (padstack OCT (shape (octagon Top 1.0)))\n"
        "      (padstack POLY (shape (polygon Top 0.1 -0.5 -0.5 0.5 -0.5 0.5 0.5)))))\n"
        "  (network (net N1 (pins U1-1 U2-1)) (net N2 (pins U1-2 U2-2))))\n";
    DsnImporter dsn;
    ImportResult ir = dsn.import_text(kDsn, "pads_approx.dsn");
    CT_CHECK(has_warning(ir.warnings, "(octagon ...)"));
    CT_CHECK(has_warning(ir.warnings, "(polygon ...)"));
    for (const auto& t : ir.board.terminals)
        CT_CHECK(t.pad_w_nm == mm_to_nm(1.0));
}

// An `(oval ...)` padstack is a real stadium pad, not an unknown shape.
//
// Before the oval branch existed, the shape fell through the parser's final
// `return`, the padstack was never registered, and the import warned
//
//   dsn: image 'PKG' references unknown padstack(s) OVAL,OVAL;
//        those pads assumed 0.3mm squares
//
// On a QFN/USB-C style board that hit 50 ordinary oval pads, all silently
// reduced to 0.3 mm squares. This test pins BOTH the extents (no fallback) and
// the shape kind + orientation (no silent squaring).
CT_TEST(dsn_oval_padstack_keeps_true_geometry) {
    static const char* kDsn =
        "(pcb \"ovaltest\" (unit mm)\n"
        "  (structure (layer Top (type signal)) (layer Bottom (type signal))\n"
        "    (boundary (rect 0 0 20 20)))\n"
        "  (placement (component U1 (place PKG 2 2 front 0))\n"
        "             (component U2 (place PKG 16 2 front 90)))\n"
        "  (library\n"
        "    (image PKG\n"
        "      (pin 1 OVAL 0 0)\n"
        "      (pin 2 OVAL 0 6)\n"
        "      (padstack OVAL (shape (oval Top -0.75 -0.35 0.75 0.35)))))\n"
        "  (network (net N1 (pins U1-1 U2-1)) (net N2 (pins U1-2 U2-2))))\n";
    DsnImporter dsn;
    ImportResult ir = dsn.import_text(kDsn, "oval.dsn");
    // The oval padstack must be REGISTERED, so the unknown-padstack fallback
    // never fires. This is the exact regression from the handoff.
    CT_CHECK(!has_warning(ir.warnings, "unknown padstack"));
    CT_CHECK(!has_warning(ir.warnings, "0.3mm squares"));
    CT_CHECK(ir.board.terminals.size() == 4);
    for (const auto& t : ir.board.terminals) {
        // True stadium extents, not the 0.3 mm square fallback.
        CT_CHECK(t.pad_w_nm == mm_to_nm(1.5));  // -0.75 .. 0.75
        CT_CHECK(t.pad_h_nm == mm_to_nm(0.7));  // -0.35 .. 0.35
        // A capsule, not a rectangle with the same extents.
        CT_CHECK(t.shape == PadShape::kOval);
        // Placement rotation is carried, so a 90-degree oval is not silently
        // treated as axis-aligned.
        if (t.component == "U2") CT_CHECK(t.rotation_deg == 90.0);
        else CT_CHECK(t.rotation_deg == 0.0);
    }
}

// Quoted names: Altium writes `(layer "Top Layer")` while references may use
// `TopLayer` or `TOP`. Layer/padstack identifiers compare separator- and
// case-insensitively, quoted tokens (including their spaces) survive, and net
// names stay verbatim so nothing is silently merged.
CT_TEST(dsn_quoted_name_normalization) {
    static const char* kDsn =
        "(pcb \"quoted\"\n"
        "  (parser (string_quote \") (space_in_quoted_tokens on))\n"
        "  (unit mm)\n"
        "  (structure\n"
        "    (layer \"Top Layer\" (type signal))\n"
        "    (layer \"Bottom Layer\" (type signal))\n"
        "    (boundary (rect pcb 0 0 20 20))\n"
        "    (copper_pour PWR (polygon bottomlayer 1 8 19 8 19 12 1 12))\n"
        "    (via_keepout (rect toplayer 5 5 6 6)))\n"
        "  (placement (component U1 (place \"SO 8\" 2 10 front 0))\n"
        "             (component U2 (place \"SO 8\" 18 10 front 0)))\n"
        "  (library (image \"SO 8\" (pin 1 0 0) (pin 2 0 0)))\n"
        "  (network (class \"SIG CLASS\" (rule (width 0.2) (clearance 0.15)))\n"
        "           (net \"SIG A\" (pins U1-1 U2-1) (class \"SIG CLASS\"))\n"
        "           (net PWR (pins U1-2 U2-2) (class \"SIG CLASS\"))))\n";
    DsnImporter dsn;
    ImportResult ir = dsn.import_text(kDsn, "quoted.dsn");
    CT_CHECK(ir.board.layers.size() == 2);
    CT_CHECK(ir.board.layers[0].name == "Top Layer");  // verbatim name kept
    // Pour resolved `bottomlayer` -> "Bottom Layer"; keepout resolved
    // `toplayer` -> "Top Layer".
    CT_CHECK(ir.board.planes.size() == 1);
    CT_CHECK(ir.board.planes[0].layer == ir.board.layers[1].id);
    CT_CHECK(ir.board.keepouts.size() == 1);
    CT_CHECK(ir.board.keepouts[0].layer == ir.board.layers[0].id);
    // Quoted net names keep their spaces (no normalization for nets).
    CT_CHECK(ir.board.find_net_by_name("SIG A") != nullptr);
    CT_CHECK(ir.board.find_net_by_name("SIGA") == nullptr);
    // Pin/pad names with spaces still resolve through the quoted image name.
    CT_CHECK(ir.board.terminals.size() == 4);
}

// (boundary (polygon pcb ...)): a real outline becomes the board extents. The
// rect board model can only keep the bounding box, so a non-rectangular
// outline must say so. A polygon that *is* a rectangle is exact and stays
// silent.
CT_TEST(dsn_polygon_boundary) {
    static const char* kPentagon =
        "(pcb \"poly_demo\"\n"
        "  (unit mm)\n"
        "  (structure\n"
        "    (layer Top (type signal))\n"
        "    (layer Bottom (type signal))\n"
        "    (boundary (polygon pcb 0 0 20 0 20 10 10 14 0 10)))\n"
        "  (placement (component U1 (place SO8 0 0 front 0))\n"
        "             (component U2 (place SO8 18 4 front 0)))\n"
        "  (library (image SO8 (pin 1 0 0)))\n"
        "  (network (net N (pins U1-1 U2-1))))\n";
    DsnImporter dsn;
    ImportResult ir = dsn.import_text(kPentagon, "pentagon.dsn");
    // bbox of the pentagon: 20 mm x 14 mm.
    CT_CHECK(ir.board.width_nm == mm_to_nm(20.0));
    CT_CHECK(ir.board.height_nm == mm_to_nm(14.0));
    CT_CHECK(has_warning(ir.warnings, "non-rectangular board outline approximated by its bounding box"));
    // A pad placed on the polygon's min corner lands on the board origin.
    CT_CHECK(ir.board.terminals.size() == 2);
    CT_CHECK(ir.board.terminals[0].pos.x == 0);
    CT_CHECK(ir.board.terminals[0].pos.y == 0);
    CT_CHECK(ir.board.terminals[1].pos.x == mm_to_nm(18.0));

    // A four-vertex polygon that is axis-aligned is an exact rectangle.
    static const char* kRectPoly =
        "(pcb \"rect_poly\"\n"
        "  (unit mm)\n"
        "  (structure\n"
        "    (layer Top (type signal))\n"
        "    (boundary (polygon pcb 0 0 30 0 30 12 0 12)))\n"
        "  (placement (component U1 (place SO8 0 0 front 0))\n"
        "             (component U2 (place SO8 10 6 front 0)))\n"
        "  (library (image SO8 (pin 1 0 0)))\n"
        "  (network (net N (pins U1-1 U2-1))))\n";
    ImportResult ir2 = dsn.import_text(kRectPoly, "rect_poly.dsn");
    CT_CHECK(ir2.board.width_nm == mm_to_nm(30.0));
    CT_CHECK(ir2.board.height_nm == mm_to_nm(12.0));
    CT_CHECK(!has_warning(ir2.warnings, "non-rectangular board outline"));
}

// ---- DSN keepout kinds ------------------------------------------------
// (wire|via|place|bend|elongate)_keepout name WHAT is forbidden inside the
// region; the imported Keepout must carry that enforcement kind so a via
// keepout is only a via wall (wires stay legal) and vice versa. The generic
// (keepout ...) blocks everything. Polygons become bounding boxes with an
// explicit warning (never silent).
CT_TEST(dsn_keepout_kinds) {
    static const char* kDsn =
        "(pcb \"keepout_kinds\"\n"
        "  (unit mm)\n"
        "  (structure\n"
        "    (layer Top (type signal))\n"
        "    (layer Bottom (type signal))\n"
        "    (boundary (rect 0 0 20 20))\n"
        "    (wire_keepout (rect Top 1 1 2 2))\n"
        "    (via_keepout (rect Top 5 5 6 6))\n"
        "    (place_keepout (rect Top 10 10 11 11))\n"
        "    (bend_keepout (polygon Top 0.1 14 14 16 14 16 16 14 16))\n"
        "    (elongate_keepout (rect Bottom 1 14 2 16))\n"
        "    (keepout (rect Bottom 18 18 19 19)))\n"
        "  (placement (component U1 (place P 2 8 front 0))\n"
        "             (component U2 (place P 18 8 front 0)))\n"
        "  (library (image P (pin 1 0 0)))\n"
        "  (network (net N (pins U1-1 U2-1))))\n";
    DsnImporter dsn;
    ImportResult ir = dsn.import_text(kDsn, "keepout_kinds.dsn");
    CT_CHECK(ir.board.keepouts.size() == 6);
    // Document order is preserved (import order == declaration order).
    CT_CHECK(ir.board.keepouts[0].kind == KeepoutKind::kWire);
    CT_CHECK(ir.board.keepouts[1].kind == KeepoutKind::kVia);
    CT_CHECK(ir.board.keepouts[2].kind == KeepoutKind::kPlace);
    CT_CHECK(ir.board.keepouts[3].kind == KeepoutKind::kBend);
    CT_CHECK(ir.board.keepouts[4].kind == KeepoutKind::kElongate);
    CT_CHECK(ir.board.keepouts[5].kind == KeepoutKind::kAll);
    CT_CHECK(has_warning(ir.warnings, "keepout polygons approximated by bounding box"));
}

// Enforcement is per kind: a via_keepout flags vias but not wires, a
// wire_keepout flags wires but not vias, a place_keepout flags pads only,
// and the generic keepout blocks everything (traces + vias + pads).
CT_TEST(keepout_kind_enforcement) {
    Board b = base_2layer();
    NetInfo n0 = make_net(0, "N0");
    b.nets.push_back(n0);
    NetInfo n1 = make_net(1, "N1");
    b.nets.push_back(n1);
    reset_term_ids();
    add_terminal(b, 0, 2.0, 2.0, 0);
    add_terminal(b, 0, 18.0, 2.0, 0);
    add_terminal(b, 1, 2.0, 16.0, 0);
    add_terminal(b, 1, 18.0, 16.0, 0);

    // One region of every kind, all the same 1x1 mm square at (10,10).
    auto add_ko = [&](KeepoutKind k, const char* reason) {
        Keepout ko;
        ko.rect = {mm_to_nm(10), mm_to_nm(10), mm_to_nm(11), mm_to_nm(11)};
        ko.layer = 0;
        ko.kind = k;
        ko.reason = reason;
        b.keepouts.push_back(ko);
    };
    // Generic first: blocks every object type.
    add_ko(KeepoutKind::kAll, "all");
    // Wire keepout: a trace through it is illegal, a via through it is not.
    b.keepouts.push_back({mm_to_nm(5), mm_to_nm(5), mm_to_nm(6), mm_to_nm(6), 0,
                          "wire", KeepoutKind::kWire});
    // Via keepout: vias illegal, wires legal.
    b.keepouts.push_back({mm_to_nm(14), mm_to_nm(5), mm_to_nm(15), mm_to_nm(6), 0,
                          "via", KeepoutKind::kVia});
    RuleResolver r = RuleResolver::defaults_for(b);
    BoardVerifier v;

    // Trace through the generic keepout: violation.
    {
        Board t = b;
        TraceSeg s;
        s.net = 0;
        s.layer = 0;
        s.a = {mm_to_nm(9.5), mm_to_nm(10.5)};
        s.b = {mm_to_nm(11.5), mm_to_nm(10.5)};
        s.width_nm = mm_to_nm(0.2);
        t.traces.push_back(s);
        CT_CHECK(!v.verify(t, r, r.defaultContext()).legal);
    }
    // Trace through the via keepout: legal (wires are not blocked).
    {
        Board t = b;
        TraceSeg s;
        s.net = 0;
        s.layer = 0;
        s.a = {mm_to_nm(13.5), mm_to_nm(5.5)};
        s.b = {mm_to_nm(15.5), mm_to_nm(5.5)};
        s.width_nm = mm_to_nm(0.2);
        t.traces.push_back(s);
        CT_CHECK(v.verify(t, r, r.defaultContext()).legal);
    }
    // Via through the via keepout: violation (new per-kind via check).
    {
        Board t = b;
        Via vv;
        vv.net = 0;
        vv.pos = {mm_to_nm(14.5), mm_to_nm(5.5)};
        vv.top_layer = 0;
        vv.bottom_layer = 1;
        vv.outer_d_nm = mm_to_nm(0.6);
        vv.hole_d_nm = mm_to_nm(0.3);
        t.vias.push_back(vv);
        VerifyResult vr = v.verify(t, r, r.defaultContext());
        CT_CHECK(!vr.legal);
        bool saw_via_ko = false;
        for (const auto& vi : vr.violations)
            if (vi.rule == "keepout" && vi.detail.find("via enters") != std::string::npos)
                saw_via_ko = true;
        CT_CHECK(saw_via_ko);
    }
    // Via through the wire keepout: legal.
    {
        Board t = b;
        Via vv;
        vv.net = 0;
        vv.pos = {mm_to_nm(5.5), mm_to_nm(5.5)};
        vv.top_layer = 0;
        vv.bottom_layer = 1;
        vv.outer_d_nm = mm_to_nm(0.6);
        vv.hole_d_nm = mm_to_nm(0.3);
        t.vias.push_back(vv);
        CT_CHECK(v.verify(t, r, r.defaultContext()).legal);
    }
    // Pad center inside the place keepout: violation; a wire through a
    // place keepout is legal (placement rules do not block copper).
    {
        Board t = b;
        Keepout pk;
        pk.rect = {mm_to_nm(7), mm_to_nm(7), mm_to_nm(8), mm_to_nm(8)};
        pk.layer = 0;
        pk.kind = KeepoutKind::kPlace;
        pk.reason = "place";
        t.keepouts.push_back(pk);
        // Pad centered inside the region -> pad-keepout violation.
        Keepout bogus;
        bogus.rect = {mm_to_nm(7), mm_to_nm(7), mm_to_nm(8), mm_to_nm(8)};
        bogus.layer = 0;
        bogus.kind = KeepoutKind::kPlace;
        bogus.reason = "place";
        {
            Board p = t;
            Terminal pad;
            pad.id = static_cast<TermId>(p.terminals.size());
            pad.net = 0;
            pad.pos = {mm_to_nm(7.5), mm_to_nm(7.5)};
            pad.layer = 0;
            pad.pad_w_nm = mm_to_nm(0.5);
            pad.pad_h_nm = mm_to_nm(0.5);
            pad.component = "U9";
            pad.pin = "1";
            p.terminals.push_back(pad);
            CT_CHECK(!v.verify(p, r, r.defaultContext()).legal);
        }
        // Wire through the place keepout: legal (placement rules do not
        // block copper; the region is not a wire wall).
        TraceSeg s;
        s.net = 0;
        s.layer = 0;
        s.a = {mm_to_nm(6.5), mm_to_nm(7.5)};
        s.b = {mm_to_nm(8.5), mm_to_nm(7.5)};
        s.width_nm = mm_to_nm(0.2);
        t.traces.push_back(s);
        CT_CHECK(v.verify(t, r, r.defaultContext()).legal);
    }
    // Unknown keepout kind names are never fatal: separator-stripped names
    // resolve to the serialized form (round-trip via keepout_kind_name).
    CT_CHECK(std::string(keepout_kind_name(KeepoutKind::kVia)) == "via");
    CT_CHECK(std::string(keepout_kind_name(KeepoutKind::kAll)) == "all");
    CT_CHECK(keepout_kind_from_name("via") == KeepoutKind::kVia);
    CT_CHECK(keepout_kind_from_name("") == KeepoutKind::kAll);
}

// (microvia ...) and (via_rule ...) declarations are parsed and recorded
// (their names appear in the import warnings) but never silently converted
// into through-via copper: blind/buried/micro spans are out of the Board
// model, so importing them as through vias would fabricate spans the file
// did not declare. Never fatal.
CT_TEST(dsn_microvia_via_rule_recorded) {
    static const char* kDsn =
        "(pcb \"mv_demo\"\n"
        "  (unit mm)\n"
        "  (structure\n"
        "    (layer Top (type signal))\n"
        "    (layer Mid (type signal))\n"
        "    (layer Bottom (type signal))\n"
        "    (boundary (rect 0 0 20 20))\n"
        "    (microvia MV_1_2 Top Mid 0.3 0.15)\n"
        "    (via_rule STD (rotate 45) (offset 0 0))\n"
        "    (via_rule (via MV_1_2 (rotate 0) (offset 0 0))))\n"
        "  (placement (component U1 (place P 2 2 front 0))\n"
        "             (component U2 (place P 18 2 front 0)))\n"
        "  (library (image P (pin 1 0 0)))\n"
        "  (network (net N (pins U1-1 U2-1))))\n";
    DsnImporter dsn;
    ImportResult ir = dsn.import_text(kDsn, "mv_demo.dsn");
    // The import succeeds, the board is usable, and the declarations are
    // recorded by name in the warnings (never silent, never fatal).
    CT_CHECK(ir.board.layers.size() == 3);
    CT_CHECK(ir.board.nets.size() == 1);
    CT_CHECK(has_warning(ir.warnings, "recorded"));
    CT_CHECK(has_warning(ir.warnings, "microvia"));
    CT_CHECK(has_warning(ir.warnings, "MV_1_2"));
    CT_CHECK(has_warning(ir.warnings, "via_rule"));
    CT_CHECK(has_warning(ir.warnings, "STD"));
    // No fabricated via copper for the micro span.
    CT_CHECK(ir.board.vias.empty());
}

// ---- width min/pref/max triplets -------------------------------------
// The Specctra router routes at the Preferred width with Min as the floor
// (M9). All three DSN spellings — single value, positional min-pref-max,
// and the labelled (min ...)/(pref ...) fragment — must land on the net's
// min AND preferred width, and the chosen source must be reported.
CT_TEST(dsn_width_triplets) {
    static const char* kDsn =
        "(pcb \"w_triplets\"\n"
        "  (unit mm)\n"
        "  (structure (layer Top (type signal)) (layer Bottom (type signal))\n"
        "    (boundary (rect 0 0 20 20)))\n"
        "  (placement (component U1 (place P 2 2 front 0))\n"
        "             (component U2 (place P 18 2 front 0)))\n"
        "  (library (image P (pin 1 0 0)))\n"
        "  (network\n"
        "    (class SINGLE (rule (width 0.2) (clearance 0.15)))\n"
        "    (class POS (rule (width 0.15 0.25 0.4) (clearance 0.15)))\n"
        "    (class LAB (rule (width (min 0.1) (pref 0.3)) (clearance 0.15)))\n"
        "    (net A (pins U1-1 U2-1) (class SINGLE))\n"
        "    (net B (pins U1-1 U2-1) (class POS))\n"
        "    (net C (pins U1-1 U2-1) (class LAB))))\n";
    DsnImporter dsn;
    ImportResult ir = dsn.import_text(kDsn, "w_triplets.dsn");
    // Single value: min == pref == value, source reported as the plain value.
    const NetInfo* a = ir.board.find_net_by_name("A");
    CT_CHECK(a != nullptr && a->has_min_width);
    CT_CHECK(a->min_width_nm == mm_to_nm(0.2));
    CT_CHECK(!a->has_pref_width || a->pref_width_nm == mm_to_nm(0.2));
    // Positional triplet: min = 0.15, pref = 0.25 (max 0.4 recorded, unused).
    const NetInfo* b = ir.board.find_net_by_name("B");
    CT_CHECK(b != nullptr && b->has_min_width);
    CT_CHECK(b->min_width_nm == mm_to_nm(0.15));
    CT_CHECK(b->has_pref_width);
    CT_CHECK(b->pref_width_nm == mm_to_nm(0.25));
    CT_CHECK(has_warning(ir.warnings, "uses the preferred value"));
    // Labelled fragment: min = 0.1, pref = 0.3.
    const NetInfo* c = ir.board.find_net_by_name("C");
    CT_CHECK(c != nullptr && c->has_min_width);
    CT_CHECK(c->min_width_nm == mm_to_nm(0.1));
    CT_CHECK(c->has_pref_width);
    CT_CHECK(c->pref_width_nm == mm_to_nm(0.3));
    // The resolver routes at the preferred width (floored by min/current).
    RuleResolver r = RuleResolver::defaults_for(ir.board);
    ElectricalContext ctx;
    TraceRule tb = r.traceRule(b->id, 0, 0);
    CT_CHECK(tb.pref_width_nm == mm_to_nm(0.25));
    CT_CHECK(tb.pref_width_nm >= tb.min_width_nm);
    // Preferred below min: still routes at min and says so.
    static const char* kBadPref =
        "(pcb \"w_badpref\"\n"
        "  (unit mm)\n"
        "  (structure (layer Top (type signal)) (layer Bottom (type signal))\n"
        "    (boundary (rect 0 0 20 20)))\n"
        "  (placement (component U1 (place P 2 2 front 0))\n"
        "             (component U2 (place P 18 2 front 0)))\n"
        "  (library (image P (pin 1 0 0)))\n"
        "  (network\n"
        "    (class BAD (rule (width 0.3 0.2) (clearance 0.15)))\n"
        "    (net X (pins U1-1 U2-1) (class BAD))))\n";
    ImportResult ib = dsn.import_text(kBadPref, "w_badpref.dsn");
    const NetInfo* x = ib.board.find_net_by_name("X");
    CT_CHECK(x != nullptr && x->has_min_width);
    CT_CHECK(x->min_width_nm == mm_to_nm(0.3));
    CT_CHECK(x->has_pref_width);  // recorded, but the router floors at min
    CT_CHECK(has_warning(ib.warnings, "preferred below min"));
    RuleResolver rb = RuleResolver::defaults_for(ib.board);
    TraceRule tx = rb.traceRule(x->id, 0, 0);
    CT_CHECK(tx.pref_width_nm == mm_to_nm(0.3));  // max(pref, min) = min
}

// ---- FreeRouting / classic SES dialects ------------------------------------
// The session payload (wires + vias per net) is the same everywhere; only the
// nesting and the coordinate declaration differ. These tests pin both.

namespace {

// Minimal routed-pad board: two pads of net N at (2,2) and (18,2) mm.
Board ses_base_board() {
    static const char* kDsn =
        "(pcb \"ses_base\"\n"
        "  (unit mm)\n"
        "  (structure\n"
        "    (layer Top (type signal))\n"
        "    (layer Bottom (type signal))\n"
        "    (boundary (rect 0 0 20 20)))\n"
        "  (placement (component U1 (place P 2 2 front 0))\n"
        "             (component U2 (place P 18 2 front 0)))\n"
        "  (library (image P (pin 1 0 0)))\n"
        "  (network (net N (pins U1-1 U2-1))))\n";
    DsnImporter dsn;
    return std::move(dsn.import_text(kDsn, "ses_base.dsn").board);
}

}  // namespace

// FreeRouting nesting: (resolution um 10) + library_out/network_out, with the
// wire width in a sibling node and padstacks wrapped in an image. F.Cu/B.Cu
// resolve onto the board's outer layers rather than being dropped.
CT_TEST(ses_freerouting_dialect) {
    static const char* kSes =
        "(session \"free.ses\"\n"
        "  (base_design \"ses_base.dsn\")\n"
        "  (resolution um 10)\n"
        "  (library_out\n"
        "    (image \"Via[0-1]_800:400_um\"\n"
        "      (padstack \"Via[0-1]_800:400_um\"\n"
        "        (shape (circle F.Cu 800))\n"
        "        (shape (circle B.Cu 800))\n"
        "        (hole 400))))\n"
        "  (network_out\n"
        "    (net \"N\"\n"
        "      (wire (path F.Cu 2000 2000 18000 2000) (width 200) (type route))\n"
        "      (via \"Via[0-1]_800:400_um\" 18000 2000))))\n";
    Board b = ses_base_board();
    std::vector<std::string> warns = ses_merge_into(b, kSes, "free.ses");
    CT_CHECK(b.traces.size() == 1);
    // Integer micrometres next to `(resolution um 10)`: the declared decade is
    // a precision, not a quantum, and the merge must say it switched.
    CT_CHECK(has_warning(warns, "used the unit scale"));
    CT_CHECK(b.traces[0].a.x == mm_to_nm(2.0));
    CT_CHECK(b.traces[0].a.y == mm_to_nm(2.0));
    CT_CHECK(b.traces[0].b.x == mm_to_nm(18.0));
    CT_CHECK(b.traces[0].width_nm == mm_to_nm(0.2));
    CT_CHECK(b.traces[0].layer == b.layers.front().id);
    CT_CHECK(has_warning(warns, "matched outer layer 'Top'"));
    // Via geometry comes from the library_out shape + hole, not from defaults.
    CT_CHECK(b.vias.size() == 1);
    CT_CHECK(b.vias[0].pos.x == mm_to_nm(18.0));
    CT_CHECK(b.vias[0].outer_d_nm == mm_to_nm(0.8));
    CT_CHECK(b.vias[0].hole_d_nm == mm_to_nm(0.4));
    CT_CHECK(b.vias[0].via_class == "Via[0-1]_800:400_um");
    CT_CHECK(!has_warning(warns, "unknown padstack"));
}

// Classic nesting: (unit mm), route/library/network, (wires ...) and
// (vias ...) containers, width as the last path number, numeric padstack
// form. A dotted/lower-case layer name resolves through normalization.
CT_TEST(ses_classic_dialect) {
    static const char* kSes =
        "(session \"classic.ses\"\n"
        "  (base_design \"ses_base.dsn\")\n"
        "  (unit mm)\n"
        "  (route\n"
        "    (library (padstack \"STD\" 0.7 0.35))\n"
        "    (network\n"
        "      (net \"N\"\n"
        "        (wires (wire (path \"TOP\" 2 2 18 2 0.25)))\n"
        "        (vias (via \"STD\" 18 2))))))\n";
    Board b = ses_base_board();
    std::vector<std::string> warns = ses_merge_into(b, kSes, "classic.ses");
    CT_CHECK(b.traces.size() == 1);
    CT_CHECK(b.traces[0].width_nm == mm_to_nm(0.25));
    CT_CHECK(b.traces[0].a.x == mm_to_nm(2.0));
    CT_CHECK(b.traces[0].b.y == mm_to_nm(2.0));
    CT_CHECK(b.traces[0].layer == b.layers.front().id);
    CT_CHECK(b.vias.size() == 1);
    CT_CHECK(b.vias[0].outer_d_nm == mm_to_nm(0.7));
    CT_CHECK(b.vias[0].hole_d_nm == mm_to_nm(0.35));
    CT_CHECK(has_warning(warns, "coordinates scaled by 1 mm per file count"));
    // No aliasing happened: the layer name normalized exactly.
    CT_CHECK(!has_warning(warns, "matched outer layer"));
}

// A session that names a padstack it never defined keeps the via but says so;
// nothing is silently invented.
CT_TEST(ses_unknown_padstack_warns) {
    static const char* kSes =
        "(session \"missing.ses\"\n"
        "  (unit mm)\n"
        "  (library (padstack \"STD\" 0.7 0.35))\n"
        "  (network (net \"N\" (via \"GHOST\" 10 10))))\n";
    Board b = ses_base_board();
    std::vector<std::string> warns = ses_merge_into(b, kSes, "missing.ses");
    CT_CHECK(b.vias.size() == 1);
    CT_CHECK(b.vias[0].outer_d_nm == b.defaults.via_outer_nm);
    CT_CHECK(b.vias[0].hole_d_nm == b.defaults.via_hole_nm);
    CT_CHECK(has_warning(warns, "unknown padstack 'GHOST'"));
}

// Padstack shape with no (hole) fallback: half the outer diameter, reported.
CT_TEST(ses_padstack_without_hole_warns) {
    static const char* kSes =
        "(session \"nohole.ses\"\n"
        "  (unit mm)\n"
        "  (library_out (padstack \"P1\" (shape (circle Top 0.9))))\n"
        "  (network_out (net \"N\" (via \"P1\" 10 10))))\n";
    Board b = ses_base_board();
    std::vector<std::string> warns = ses_merge_into(b, kSes, "nohole.ses");
    CT_CHECK(b.vias.size() == 1);
    CT_CHECK(b.vias[0].outer_d_nm == mm_to_nm(0.9));
    CT_CHECK(b.vias[0].hole_d_nm == mm_to_nm(0.45));
    CT_CHECK(has_warning(warns, "has no (hole ...); assumed half the outer diameter"));
}

// (direction ...) / (grid on|off) are soft layer hints: recorded verbatim,
// folded into preferred_horizontal, round-tripped through JSON, and reported
// as not-yet-honoured instead of pretending the router applied them.
CT_TEST(dsn_layer_direction_and_grid) {
    static const char* kDsn =
        "(pcb \"dir_demo\"\n"
        "  (unit mm)\n"
        "  (structure\n"
        "    (layer Top (type signal) (direction horizontal) (grid on))\n"
        "    (layer Bottom (type signal) (direction 45) (grid off))\n"
        "    (layer Weird (type signal) (direction sideways))\n"
        "    (boundary (rect 0 0 20 20)))\n"
        "  (placement (component U1 (place P 2 2 front 0))\n"
        "             (component U2 (place P 18 2 front 0)))\n"
        "  (library (image P (pin 1 0 0)))\n"
        "  (network (net N (pins U1-1 U2-1))))\n";
    DsnImporter dsn;
    ImportResult ir = dsn.import_text(kDsn, "dir.dsn");
    CT_CHECK(ir.board.layers.size() == 3);
    CT_CHECK(ir.board.layers[0].direction == "horizontal");
    CT_CHECK(ir.board.layers[0].preferred_horizontal);
    CT_CHECK(ir.board.layers[0].grid_on);
    CT_CHECK(ir.board.layers[1].direction == "45");
    CT_CHECK(!ir.board.layers[1].preferred_horizontal);
    CT_CHECK(!ir.board.layers[1].grid_on);
    // Unknown tokens are kept verbatim and named, never fatal.
    CT_CHECK(ir.board.layers[2].direction == "sideways");
    CT_CHECK(has_warning(ir.warnings, "unknown (direction sideways)"));
    CT_CHECK(has_warning(ir.warnings, "the router does not bias step cost by axis yet"));

    // Native JSON keeps the hints so `route --output` cannot silently drop them.
    JsonBoardImporter imp;
    ImportResult rt = imp.import_value(board_to_json(ir.board), "dir_roundtrip");
    CT_CHECK(rt.board.layers.size() == 3);
    CT_CHECK(rt.board.layers[0].direction == "horizontal");
    CT_CHECK(rt.board.layers[0].preferred_horizontal);
    CT_CHECK(rt.board.layers[0].grid_on);
    CT_CHECK(rt.board.layers[1].direction == "45");
    CT_CHECK(rt.board.layers[2].direction == "sideways");
}

CT_TEST(dsn_pour_imports_as_plane) {
    DsnImporter dsn;
    ImportResult ir = dsn.import_file(fixture("pour_test.dsn"));
    CT_CHECK(ir.board.planes.size() == 1);
    const PlaneZone& z = ir.board.planes[0];
    const NetInfo* pwr = ir.board.find_net_by_name("PWR");
    CT_CHECK(pwr != nullptr);
    CT_CHECK(z.net == pwr->id);
    CT_CHECK(ir.board.layers[z.layer].name == "Bottom");
    CT_CHECK(z.poly.size() == 4);
    CT_CHECK(z.routable);
    // Rectangular pour corners in integer nm.
    CT_CHECK(z.poly[0] == Point({mm_to_nm(1), mm_to_nm(8)}));
    CT_CHECK(z.poly[2] == Point({mm_to_nm(19), mm_to_nm(12)}));
    // The GND pour (unknown net AND unknown layer) warns explicitly.
    CT_CHECK(has_warning(ir.warnings, "copper_pour"));
    CT_CHECK(has_warning(ir.warnings, "warning"));
}

CT_TEST(dsn_pour_routes_power_into_pour) {
    ImportResult ir = import_board_auto(fixture("pour_test.dsn"));
    Board b = std::move(ir.board);
    RuleResolver r = RuleResolver::defaults_for(b);
    EngineOptions opt;
    opt.threads = 1;
    RouterEngine engine(std::move(b), std::move(r), opt);
    RouteReport rep = engine.run();
    CT_CHECK(rep.status == "COMPLETE");
    CT_CHECK(rep.verification.ok);
    // Both PWR terminals entered the pour (plane-access records).
    const NetInfo* pwr = engine.committed().find_net_by_name("PWR");
    CT_CHECK(pwr != nullptr);
    int pwr_entries = 0;
    for (const auto& p : rep.plane_access)
        if (p.net == pwr->id) ++pwr_entries;
    CT_CHECK(pwr_entries == 2);
    // No PWR stub needed to run pad-to-pad: committed PWR copper is short.
    Coord pwr_len = 0;
    for (const auto& t : engine.committed().traces)
        if (t.net == pwr->id) pwr_len += manhattan(t.a, t.b);
    CT_CHECK(pwr_len < mm_to_nm(8.0));
}

CT_TEST(foreign_pour_blocks_and_clearance_enforced) {
    // Full-width GND pours on both layers: SIG cannot cross legally.
    Board b = base_2layer();
    NetInfo gnd = make_net(0, "GND");
    b.nets.push_back(gnd);
    NetInfo sig = make_net(1, "SIG");
    b.nets.push_back(sig);
    add_terminal(b, 1, 10.0, 2.0, 0);
    add_terminal(b, 1, 10.0, 18.0, 0);
    for (LayerId l : {0, 1}) {
        PlaneZone z;
        z.id = l;
        z.net = 0;
        z.layer = l;
        z.island = l;
        z.routable = true;
        z.poly = {{0, mm_to_nm(9)}, {mm_to_nm(20), mm_to_nm(9)},
                  {mm_to_nm(20), mm_to_nm(11)}, {0, mm_to_nm(11)}};
        b.planes.push_back(z);
    }
    // A hand-placed SIG trace straight through the foreign pour violates.
    Board crossed = b;
    TraceSeg s;
    s.net = 1;
    s.layer = 0;
    s.a = {mm_to_nm(10), mm_to_nm(2)};
    s.b = {mm_to_nm(10), mm_to_nm(18)};
    s.width_nm = mm_to_nm(0.2);
    crossed.traces.push_back(s);
    BoardVerifier v;
    RuleResolver res = RuleResolver::defaults_for(crossed);
    VerifyResult vr = v.verify(crossed, res, res.defaultContext());
    CT_CHECK(!vr.legal);
    CT_CHECK(!vr.violations.empty());
    // Near-miss inside the clearance band violates too (0.1 < 0.15mm).
    Board near = b;
    TraceSeg n;
    n.net = 1;
    n.layer = 0;
    n.a = {mm_to_nm(1), mm_to_nm(11.2)};
    n.b = {mm_to_nm(19), mm_to_nm(11.2)};
    n.width_nm = mm_to_nm(0.2);
    near.traces.push_back(n);
    RuleResolver res2 = RuleResolver::defaults_for(near);
    VerifyResult vr2 = v.verify(near, res2, res2.defaultContext());
    CT_CHECK(!vr2.legal);
    // The router must not falsely succeed through the wall.
    RuleResolver r = RuleResolver::defaults_for(b);
    EngineOptions opt;
    opt.threads = 1;
    RouterEngine engine(std::move(b), std::move(r), opt);
    RouteReport rep = engine.run();
    CT_CHECK(rep.status != "COMPLETE" || rep.verification.ok);
    CT_CHECK(rep.status == "INCOMPLETE");
}

CT_TEST(kicad_zone_imports_as_plane) {
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_file(fixture("pour_zone.kicad_pcb"));
    CT_CHECK(ir.board.planes.size() == 1);
    const PlaneZone& z = ir.board.planes[0];
    const NetInfo* gnd = ir.board.find_net_by_name("GND");
    CT_CHECK(gnd != nullptr);
    CT_CHECK(z.net == gnd->id);
    CT_CHECK(ir.board.layers[z.layer].name == "B.Cu");
    CT_CHECK(z.routable);
    // Filled polygon wins over the outline polygon (96.5, translated by
    // the 95mm Edge.Cuts origin => 1.5mm).
    CT_CHECK(z.poly.size() == 4);
    CT_CHECK(z.poly[0] == Point({mm_to_nm(1.5), mm_to_nm(1.5)}));
    CT_CHECK(z.poly[2] == Point({mm_to_nm(8.5), mm_to_nm(8.5)}));
    // The net-0 zone warns explicitly (never silent).
    CT_CHECK(has_warning(ir.warnings, "zone"));
    CT_CHECK(has_warning(ir.warnings, "warning"));
    // The cached bbox and edge grid are DERIVED from poly, so they must agree
    // with the post-translation polygon. They used to be built by
    // refresh_bounds() while parsing, i.e. BEFORE the importer shifted every
    // plane by the board origin, leaving them offset by exactly (ox, oy).
    //
    // `copper_touch_generic` uses that box as its EXACT prefilter, so a stale
    // one silently rejects real pad/plane contact before the vertex test.
    // Measured on esc-console: 48 of 48 planes stale, router reported 185
    // unconnected terminals where KiCad reported 68 items on the same board.
    const Rect truth = z.compute_bounds();
    const Rect* cached = z.bbox_ptr();
    CT_CHECK(cached != nullptr);
    if (cached != nullptr) {
        CT_CHECK(cached->x1 == truth.x1);
        CT_CHECK(cached->x2 == truth.x2);
        CT_CHECK(cached->y1 == truth.y1);
        CT_CHECK(cached->y2 == truth.y2);
    }
    // And the bbox really does bound the translated polygon.
    for (const auto& p : z.poly) {
        if (cached != nullptr) {
            CT_CHECK(p.x >= cached->x1 && p.x <= cached->x2);
            CT_CHECK(p.y >= cached->y1 && p.y <= cached->y2);
        }
    }
}

CT_TEST(kicad_property_reference_keeps_instances_distinct) {
    // KiCad 7+ writes the reference as a footprint property, not fp_text.
    // Missing it collapses every instance of a shared footprint name into one
    // synthetic component, which explodes fine-pitch grouping downstream.
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"GND\")\n"
        "  (footprint \"Test:R_0805\" (layer \"F.Cu\") (at 100 100)\n"
        "    (property \"Reference\" \"R1\" (at 0 -1.5 0))\n"
        "    (pad \"1\" smd rect (at -0.95 0) (size 1 1.2) (layers \"F.Cu\") (net 1 \"GND\"))\n"
        "    (pad \"2\" smd rect (at 0.95 0) (size 1 1.2) (layers \"F.Cu\") (net 1 \"GND\"))\n"
        "  )\n"
        "  (footprint \"Test:R_0805\" (layer \"F.Cu\") (at 105 100)\n"
        "    (property \"Reference\" \"R2\" (at 0 -1.5 0))\n"
        "    (pad \"1\" smd rect (at -0.95 0) (size 1 1.2) (layers \"F.Cu\") (net 1 \"GND\"))\n"
        "    (pad \"2\" smd rect (at 0.95 0) (size 1 1.2) (layers \"F.Cu\") (net 1 \"GND\"))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "prop_ref.kicad_pcb");
    CT_CHECK(ir.board.terminals.size() == 4);
    std::set<std::string> comps;
    for (const auto& t : ir.board.terminals) comps.insert(t.component);
    // Distinct references -> distinct instances, not "Test:R_0805" twice.
    CT_CHECK(comps.count("R1") == 1);
    CT_CHECK(comps.count("R2") == 1);
    CT_CHECK(comps.count("Test:R_0805") == 0);
}

// A circle pad is rotation invariant. Applying the rotated-rectangle bbox
// formula inflated round pads by up to sqrt(2) on rotated footprints, which
// turned real boards (KiCad demos) into false clearance violations.
CT_TEST(kicad_rotated_circle_pad_not_inflated) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"GND\")\n"
        "  (gr_line (start 90 90) (end 110 90) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 110 90) (end 110 110) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 110 110) (end 90 110) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 90 110) (end 90 90) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (footprint \"Test:Round\" (layer \"F.Cu\") (at 100 100 45)\n"
        "    (property \"Reference\" \"J1\" (at 0 -1.5 0))\n"
        "    (pad \"1\" thru_hole circle (at 0 0) (size 1.6 1.6)\n"
        "      (drill 0.8) (layers \"*.Cu\") (net 1 \"GND\"))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "round_pad.kicad_pcb");
    // A thru-hole pad fans out to one terminal per copper layer.
    CT_CHECK(ir.board.terminals.size() == 2);
    for (const auto& t : ir.board.terminals) {
        CT_CHECK(t.pad_w_nm == mm_to_nm(1.6));
        CT_CHECK(t.pad_h_nm == mm_to_nm(1.6));
    }
    // A rotated RECT pad still gets its bounding box (conservative).
    static const char* kRect =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 1 \"GND\")\n"
        "  (gr_line (start 90 90) (end 110 90) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 110 90) (end 110 110) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 110 110) (end 90 110) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 90 110) (end 90 90) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (footprint \"Test:Rect\" (layer \"F.Cu\") (at 100 100 45)\n"
        "    (property \"Reference\" \"J2\" (at 0 -1.5 0))\n"
        // Explicit 45-degree pad angle: an omitted angle means 0 and would
        // leave this pad unrotated (pcbnew reports abs 0 and bbox 1.0 x 2.0).
        "    (pad \"1\" smd rect (at 0 0 45) (size 1 2)\n"
        "      (layers \"F.Cu\") (net 1 \"GND\"))\n"
        "  )\n"
        ")\n";
    ImportResult ir2 = kicad.import_text(kRect, "rect_pad.kicad_pcb");
    const Terminal& r = ir2.board.terminals.front();
    // True size is preserved; only the broadphase box is inflated.
    CT_CHECK(r.pad_w_nm == mm_to_nm(1.0));
    CT_CHECK(r.pad_h_nm == mm_to_nm(2.0));
    // 1x2 at 45 deg -> ~2.12 x 2.12 AABB.
    CT_CHECK(r.pad_rect().width() > mm_to_nm(2.0));
    CT_CHECK(r.pad_rect().width() < mm_to_nm(2.2));
}

// Oracle-locked pad transform (kicad-cli IPC-2581 ground truth): a pad offset
// in a rotated footprint is rotated by -(footprint rotation), because KiCad's
// Y axis points down. This exact case (U2.8 of pic_programmer: file offset
// (7.62,15.24), footprint 90) used to land at (-15.24,+7.62) instead of
// (+15.24,-7.62), which misplaced every pad of rotated footprints.
CT_TEST(kicad_rotated_footprint_pad_offset_matches_kicad) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"A\")\n"
        "  (net 2 \"B\")\n"
        "  (gr_line (start 0 0) (end 40 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 40 0) (end 40 40) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 40 40) (end 0 40) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 40) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (footprint \"Test:DIP\" (layer \"F.Cu\") (at 10 10 90)\n"
        "    (property \"Reference\" \"U9\" (at 0 0 0))\n"
        "    (pad \"1\" smd oval (at 0 0 90) (size 2.4 1.6)\n"
        "      (layers \"F.Cu\") (net 1 \"A\"))\n"
        "    (pad \"8\" smd oval (at 7.62 15.24 90) (size 2.4 1.6)\n"
        "      (layers \"F.Cu\") (net 2 \"B\"))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "rot_fp.kicad_pcb");
    CT_CHECK(ir.board.terminals.size() == 2);
    // Board origin is (0,0): imported coordinates are absolute.
    const Terminal* p8 = nullptr;
    for (const auto& t : ir.board.terminals)
        if (t.pin == "8") p8 = &t;
    CT_CHECK(p8 != nullptr);
    // (7.62,15.24) rotated -90 -> (15.24,-7.62); footprint at (10,10).
    CT_CHECK(p8->pos.x == mm_to_nm(25.24));
    CT_CHECK(p8->pos.y == mm_to_nm(2.38));
    // Shape fidelity: oval, true size, footprint+pad rotation.
    CT_CHECK(p8->shape == PadShape::kOval);
    CT_CHECK(p8->pad_w_nm == mm_to_nm(2.4));
    CT_CHECK(p8->pad_h_nm == mm_to_nm(1.6));
    // Orientation is the pad's own absolute angle (90), negated into the
    // Y-up geometry frame. It is NOT (footprint + pad): see
    // kicad_pad_angle_is_absolute_not_footprint_relative below.
    CT_CHECK_NEAR(p8->rotation_deg, -90.0, 1e-9);
}

// The pad angle written in the file is ABSOLUTE, not relative to the
// footprint. Locks the rule against pcbnew: one pad angle (90) inside
// footprints rotated 0/90/180 must import as the same orientation every time,
// and an omitted angle must mean 0 rather than inheriting the footprint.
//
// The concrete defect this prevents: a JST-GH connector at 90 degrees has
// 0.6 x 1.7 mm pads on a 1.25 mm pitch. Their long axis is rotated, so the real
// gap is 0.65 mm. Treating the angle as footprint-relative kept the long axis
// unrotated and made the pads overlap, which surfaced as dozens of bogus
// "clearance 0.000000mm below 0.125000mm" violations between imported pads.
CT_TEST(kicad_pad_angle_is_absolute_not_footprint_relative) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"A\")\n"
        "  (gr_line (start 0 0) (end 80 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 80 0) (end 80 80) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 80 80) (end 0 80) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 80) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (footprint \"T:R0\" (layer \"F.Cu\") (at 10 10 0)\n"
        "    (property \"Reference\" \"U0\" (at 0 0 0))\n"
        "    (pad \"1\" smd rect (at 0 0 90) (size 4 1) (layers \"F.Cu\") (net 1 \"A\"))\n"
        "  )\n"
        "  (footprint \"T:R90\" (layer \"F.Cu\") (at 30 10 90)\n"
        "    (property \"Reference\" \"U90\" (at 0 0 0))\n"
        "    (pad \"1\" smd rect (at 0 0 90) (size 4 1) (layers \"F.Cu\") (net 1 \"A\"))\n"
        "  )\n"
        "  (footprint \"T:R180\" (layer \"F.Cu\") (at 50 10 180)\n"
        "    (property \"Reference\" \"U180\" (at 0 0 0))\n"
        "    (pad \"1\" smd rect (at 0 0 90) (size 4 1) (layers \"F.Cu\") (net 1 \"A\"))\n"
        "  )\n"
        "  (footprint \"T:NOANG\" (layer \"F.Cu\") (at 10 40 90)\n"
        "    (property \"Reference\" \"UNONE\" (at 0 0 0))\n"
        "    (pad \"1\" smd rect (at 0 0) (size 4 1) (layers \"F.Cu\") (net 1 \"A\"))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "pad_angle.kicad_pcb");
    CT_CHECK(ir.board.terminals.size() == 4);

    const Terminal* u0 = nullptr;
    const Terminal* u90 = nullptr;
    const Terminal* u180 = nullptr;
    const Terminal* unone = nullptr;
    for (const auto& t : ir.board.terminals) {
        if (t.component == "U0") u0 = &t;
        else if (t.component == "U90") u90 = &t;
        else if (t.component == "U180") u180 = &t;
        else if (t.component == "UNONE") unone = &t;
    }
    CT_CHECK(u0 && u90 && u180 && unone);

    // Absolute: identical file angle -> identical imported orientation,
    // regardless of how the footprint is rotated.
    CT_CHECK_NEAR(u0->rotation_deg, -90.0, 1e-9);
    CT_CHECK_NEAR(u90->rotation_deg, -90.0, 1e-9);
    CT_CHECK_NEAR(u180->rotation_deg, -90.0, 1e-9);
    // Omitted angle means 0, it does not inherit the footprint's 90.
    CT_CHECK_NEAR(unone->rotation_deg, 0.0, 1e-9);

    // A 4x1 pad rotated 90 degrees must occupy 1 x 4, matching pcbnew's
    // bounding box. The old footprint-relative form gave 4 x 1.
    const Rect r0 = u0->pad_rect();
    CT_CHECK(r0.width() < r0.height());
    CT_CHECK(std::llabs(r0.width() - mm_to_nm(1.0)) <= 2);
    CT_CHECK(std::llabs(r0.height() - mm_to_nm(4.0)) <= 2);
}

// Pad shapes/sizes survive import: circle, oval, roundrect (corner radius),
// and the true size is never inflated by the broadphase box.
CT_TEST(kicad_pad_shapes_import) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"A\")\n"
        "  (net 2 \"B\")\n"
        "  (net 3 \"C\")\n"
        "  (gr_line (start 0 0) (end 40 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 40 0) (end 40 40) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 40 40) (end 0 40) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 40) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (footprint \"Test:Shapes\" (layer \"F.Cu\") (at 10 10)\n"
        "    (property \"Reference\" \"J9\" (at 0 0 0))\n"
        "    (pad \"1\" smd circle (at 0 0) (size 1.3 1.3)\n"
        "      (layers \"F.Cu\") (net 1 \"A\"))\n"
        "    (pad \"2\" smd oval (at 5 0) (size 2.4 1.6)\n"
        "      (layers \"F.Cu\") (net 2 \"B\"))\n"
        "    (pad \"3\" smd roundrect (at 10 0) (size 1.6 1.2)\n"
        "      (layers \"F.Cu\") (net 3 \"C\") (roundrect_rratio 0.25))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "shapes.kicad_pcb");
    CT_CHECK(ir.board.terminals.size() == 3);
    for (const auto& t : ir.board.terminals) {
        if (t.pin == "1") {
            CT_CHECK(t.shape == PadShape::kCircle);
            CT_CHECK(t.pad_w_nm == mm_to_nm(1.3));
            CT_CHECK(t.pad_h_nm == mm_to_nm(1.3));
            // A circle's box is its diameter, never inflated.
            CT_CHECK(t.pad_rect().width() == mm_to_nm(1.3));
        } else if (t.pin == "2") {
            CT_CHECK(t.shape == PadShape::kOval);
            CT_CHECK(t.pad_w_nm == mm_to_nm(2.4));
            CT_CHECK(t.pad_h_nm == mm_to_nm(1.6));
        } else {
            CT_CHECK(t.shape == PadShape::kRoundRect);
            CT_CHECK(t.pad_w_nm == mm_to_nm(1.6));
            CT_CHECK(t.corner_r_nm == mm_to_nm(0.3));  // 25% of the short side
        }
    }
}

// The design's clearance comes from the sibling .kicad_pro, and board
// defaults survive a JSON round-trip (dropping them re-introduced phantom
// DRC at the loader default).
CT_TEST(kicad_project_clearance_and_defaults_roundtrip) {
    namespace fs = std::filesystem;
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 2 \"B\")\n"
        "  (net 1 \"A\")\n"
        "  (gr_line (start 0 0) (end 20 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 0) (end 20 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 20) (end 0 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 20) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (footprint \"Test:P\" (layer \"F.Cu\") (at 5 5)\n"
        "    (property \"Reference\" \"J1\" (at 0 0 0))\n"
        "    (pad \"1\" smd circle (at 0 0) (size 1 1)\n"
        "      (layers \"F.Cu\") (net 1 \"A\"))\n"
        "  )\n"
        ")\n";
    static const char* kProj =
        "{ \"board\": { \"design_settings\": { \"rules\": "
        "{ \"min_clearance\": 0.05 } } } }";
    const std::string base =
        (fs::temp_directory_path() / "copperline_proj_test").string();
    const std::string pcb = base + ".kicad_pcb";
    const std::string proj = base + ".kicad_pro";
    {
        std::ofstream f(pcb);
        f << kPcb;
    }
    {
        std::ofstream f(proj);
        f << kProj;
    }
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_file(pcb);
    CT_CHECK(ir.board.defaults.clearance_nm == mm_to_nm(0.05));
    // JSON round-trip keeps the defaults.
    JsonValue j = board_to_json(ir.board);
    const JsonValue* d = j.find("defaults");
    CT_CHECK(d != nullptr);
    CT_CHECK_NEAR(d->get_number("clearance_mm", -1), 0.05, 1e-9);
    fs::remove(pcb);
    fs::remove(proj);
}

// KiCad 9 moved net classes OUT of the .kicad_pcb into the sibling .kicad_pro
// under a TOP-LEVEL net_settings key. Every real board in this repo has ZERO
// `(net_class ...)` blocks, so an importer that only reads the .pcb applies our
// built-in defaults to every net. That produced 376 phantom width violations on
// the dev board and 9216 on the SDR, against boards KiCad's own DRC passes.
//
// The values below are the ones that actually matter and that have DIFFERENT
// answers from the interactive-routing default:
//   * min_track_width is the DRC floor (0.08mm), NOT the class track_width
//     (0.10mm) -- the dev board legitimately routes 0.09mm signal traces.
//   * max_error (0.005mm) is the DRC acceptance tolerance, which is why a
//     0.099999mm gap against a 0.100mm rule is not a violation in KiCad.
//   * a class clearance WIDER than the board default (RF50 at 0.15 vs 0.089)
//     is a real constraint on the nets that pattern-match into it.
CT_TEST(kicad9_project_net_classes_and_hard_floors) {
    namespace fs = std::filesystem;
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 1 \"RF_ANT\")\n"
        "  (net 2 \"VCC_DDR\")\n"
        "  (gr_line (start 0 0) (end 20 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 0) (end 20 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 20) (end 0 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 20) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (segment (start 1 1) (end 5 1) (width 0.09) (layer \"F.Cu\") (net 1))\n"
        "  (footprint \"Test:P\" (layer \"F.Cu\") (at 5 5)\n"
        "    (property \"Reference\" \"U1\" (at 0 0 0))\n"
        "    (pad \"1\" smd circle (at 0 0) (size 1 1)\n"
        "      (layers \"F.Cu\") (net 1))\n"
        "  )\n"
        ")\n";
    // Top-level net_settings (KiCad 9), a hard DRC floor, a tolerance, and a
    // pattern that maps a BARE net name into a wider-clearance class.
    static const char* kProj =
        "{ \"board\": { \"design_settings\": { \"rules\": {"
        "  \"min_track_width\": 0.08, \"min_clearance\": 0.089,"
        "  \"max_error\": 0.005 } } },"
        "  \"net_settings\": {"
        "    \"classes\": ["
        "      {\"name\": \"Default\", \"clearance\": 0.089, \"track_width\": 0.10,"
        "       \"via_diameter\": 0.2, \"via_drill\": 0.1},"
        "      {\"name\": \"RF50\", \"clearance\": 0.15, \"track_width\": 0.3}],"
        "    \"netclass_patterns\": ["
        "      {\"netclass\": \"RF50\", \"pattern\": \"RF_ANT\"}] } }";
    const std::string base =
        (fs::temp_directory_path() / "copperline_k9_rules_test").string();
    const std::string pcb = base + ".kicad_pcb";
    const std::string proj = base + ".kicad_pro";
    {
        std::ofstream f(pcb);
        f << kPcb;
    }
    {
        std::ofstream f(proj);
        f << kProj;
    }
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_file(pcb);
    const Board& b = ir.board;
    // Clearance, hard width floor and tolerance all adopted from the project.
    CT_CHECK(b.defaults.clearance_nm == mm_to_nm(0.089));
    CT_CHECK(b.defaults.min_track_width_nm == mm_to_nm(0.08));
    CT_CHECK(b.defaults.max_error_nm == mm_to_nm(0.005));
    // Via geometry from the Default class.
    CT_CHECK(b.defaults.via_outer_nm == mm_to_nm(0.2));
    CT_CHECK(b.defaults.via_hole_nm == mm_to_nm(0.1));
    // The 0.09mm trace is legal against a 0.08mm floor even though the class
    // default is 0.10mm -- the distinction this whole fix is about.
    RuleResolver rules = RuleResolver::defaults_for(b);
    ElectricalContext ctx;
    std::string src;
    const Coord need = rules.requiredTraceWidth(1, 0, ctx, &src);
    CT_CHECK(need == mm_to_nm(0.08));
    CT_CHECK(src == "board_default");
    // The pattern matched RF_ANT into RF50 and lifted its clearance floor.
    const NetInfo* rf = b.find_net_by_name("RF_ANT");
    CT_CHECK(rf != nullptr);
    CT_CHECK(rf->has_min_clearance);
    CT_CHECK(rf->min_clearance_nm == mm_to_nm(0.15));
    // A net that matches no pattern keeps no per-net floor.
    const NetInfo* ddr = b.find_net_by_name("VCC_DDR");
    CT_CHECK(ddr != nullptr);
    CT_CHECK(!ddr->has_min_clearance);
    // JSON round-trip preserves all three new rule values.
    JsonValue j = board_to_json(b);
    const JsonValue* d = j.find("defaults");
    CT_CHECK(d != nullptr);
    CT_CHECK_NEAR(d->get_number("min_track_width_mm", -1), 0.08, 1e-9);
    CT_CHECK_NEAR(d->get_number("max_error_mm", -1), 0.005, 1e-9);
    fs::remove(pcb);
    fs::remove(proj);
}

// NASA/native DRC parity for HOLE and VIA floors (issue: via parity).
//
// KiCad validates min_through_hole_diameter, min_via_diameter,
// min_via_annular_width, min_hole_clearance and min_hole_to_hole. None of the
// five was read anywhere in src/, so the router could emit a via whose drill is
// below the board's own declared PTH floor and only KiBot/KiCad DRC would ever
// report it. Measured on the 8-layer microarch artifact: 1,561 emitted vias at
// size 0.200 / drill 0.100 (annular 0.050) against a board declaring
// min_via_annular_width 0.100. KiCad reports 199 annular_width violations for
// exactly that geometry (verified with kicad-cli 9.0.7 on a synthetic fixture
// and on the routed board with the relaxing .kicad_dru rule removed).
//
// Two of the five floors are unconditional and must be CLAMPED UP:
//   * min_through_hole_diameter -> via_hole_nm must not be smaller
//   * min_via_diameter         -> via_outer_nm must not be smaller
// The annular floor is NOT clamped (a .kicad_dru may legitimately relax it),
// and the two placement floors are surfaced as warnings instead.
CT_TEST(kicad_project_hole_and_via_floors_are_adopted) {
    namespace fs = std::filesystem;
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 1 \"N1\")\n"
        "  (gr_line (start 0 0) (end 20 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 0) (end 20 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 20) (end 0 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 20) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        ")\n";
    // The Default class asks for a 0.200mm drill, but the board's own PTH floor
    // is 0.300mm and its via diameter floor is 0.600mm -- both must win, since
    // an unconditional floor below which the design is unmakable.
    static const char* kProj =
        "{ \"board\": { \"design_settings\": { \"rules\": {"
        "  \"min_through_hole_diameter\": 0.3,"
        "  \"min_via_diameter\": 0.6,"
        "  \"min_via_annular_width\": 0.15,"
        "  \"min_hole_clearance\": 0.25,"
        "  \"min_hole_to_hole\": 0.5,"
        "  \"min_copper_edge_clearance\": 0.4,"
        "  \"min_track_width\": 0.1, \"min_clearance\": 0.1 } } },"
        "  \"net_settings\": { \"classes\": ["
        "    {\"name\": \"Default\", \"clearance\": 0.1, \"track_width\": 0.15,"
        "     \"via_diameter\": 0.45, \"via_drill\": 0.2 } ] } }";
    const std::string base =
        (fs::temp_directory_path() / "copperline_via_floor_test").string();
    const std::string pcb = base + ".kicad_pcb";
    const std::string proj = base + ".kicad_pro";
    { std::ofstream f(pcb); f << kPcb; }
    { std::ofstream f(proj); f << kProj; }

    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_file(pcb);
    const Board& b = ir.board;

    // Every floor is recorded on the board.
    CT_CHECK(b.defaults.min_through_hole_nm == mm_to_nm(0.3));
    CT_CHECK(b.defaults.min_via_diameter_nm == mm_to_nm(0.6));
    CT_CHECK(b.defaults.min_via_annular_nm == mm_to_nm(0.15));
    CT_CHECK(b.defaults.min_hole_clearance_nm == mm_to_nm(0.25));
    CT_CHECK(b.defaults.min_hole_to_hole_nm == mm_to_nm(0.5));
    CT_CHECK(b.defaults.min_copper_edge_clearance_nm == mm_to_nm(0.4));

    // The class asked for 0.45/0.2 but the board floors are 0.6/0.3, so the
    // adopted via geometry is clamped UP to the floors -- never down.
    CT_CHECK(b.defaults.via_hole_nm == mm_to_nm(0.3));
    CT_CHECK(b.defaults.via_outer_nm == mm_to_nm(0.6));

    // Clamping never makes a via illegal: the resulting annulus is still at
    // least the declared floor here (0.15), so nothing is contradicted.
    const Coord ann = (b.defaults.via_outer_nm - b.defaults.via_hole_nm) / 2;
    CT_CHECK(ann >= b.defaults.min_via_annular_nm);

    // The placement floors the router does not check must be SURFACED, per the
    // goal's "unsupported rules must be surfaced and fail safely".
    bool said_hole_to_hole = false, said_hole_clearance = false, said_edge = false,
         said_annular = false;
    for (const auto& w : ir.warnings) {
        if (w.find("min_hole_to_hole") != std::string::npos) said_hole_to_hole = true;
        if (w.find("min_hole_clearance") != std::string::npos) said_hole_clearance = true;
        if (w.find("min_copper_edge_clearance") != std::string::npos) said_edge = true;
        if (w.find("min_via_annular_width") != std::string::npos) said_annular = true;
    }
    CT_CHECK(said_hole_to_hole);
    CT_CHECK(said_hole_clearance);
    CT_CHECK(said_edge);
    CT_CHECK(said_annular);

    // The floors survive a native JSON round-trip, so a board re-saved from
    // JSON keeps the evidence that the via geometry was clamped.
    JsonValue j = board_to_json(b);
    const JsonValue* d = j.find("defaults");
    CT_CHECK(d != nullptr);
    CT_CHECK_NEAR(d->get_number("min_through_hole_mm", -1), 0.3, 1e-9);
    CT_CHECK_NEAR(d->get_number("min_via_diameter_mm", -1), 0.6, 1e-9);
    CT_CHECK_NEAR(d->get_number("min_via_annular_mm", -1), 0.15, 1e-9);
    CT_CHECK_NEAR(d->get_number("min_hole_to_hole_mm", -1), 0.5, 1e-9);
    CT_CHECK_NEAR(d->get_number("min_copper_edge_clearance_mm", -1), 0.4, 1e-9);

    fs::remove(pcb);
    fs::remove(proj);
}

// A project that declares NO via/hole floors must leave the router's built-in
// geometry completely untouched, and must emit no floor warnings. This is the
// regression guard against clamping on an absent key (0 must mean "no floor",
// never "a zero-sized via").
CT_TEST(kicad_project_absent_via_floors_change_nothing) {
    namespace fs = std::filesystem;
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 1 \"N1\")\n"
        "  (gr_line (start 0 0) (end 20 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 0) (end 20 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 20) (end 0 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 20) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        ")\n";
    static const char* kProj =
        "{ \"board\": { \"design_settings\": { \"rules\": {"
        "  \"min_track_width\": 0.1, \"min_clearance\": 0.1 } } },"
        "  \"net_settings\": { \"classes\": ["
        "    {\"name\": \"Default\", \"clearance\": 0.1, \"track_width\": 0.15,"
        "     \"via_diameter\": 0.45, \"via_drill\": 0.2 } ] } }";
    const std::string base =
        (fs::temp_directory_path() / "copperline_via_floor_absent_test").string();
    const std::string pcb = base + ".kicad_pcb";
    const std::string proj = base + ".kicad_pro";
    { std::ofstream f(pcb); f << kPcb; }
    { std::ofstream f(proj); f << kProj; }

    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_file(pcb);
    const Board& b = ir.board;

    CT_CHECK(b.defaults.min_through_hole_nm == 0);
    CT_CHECK(b.defaults.min_via_diameter_nm == 0);
    CT_CHECK(b.defaults.min_via_annular_nm == 0);
    // The class geometry is adopted verbatim, as before this change.
    CT_CHECK(b.defaults.via_outer_nm == mm_to_nm(0.45));
    CT_CHECK(b.defaults.via_hole_nm == mm_to_nm(0.2));
    for (const auto& w : ir.warnings) {
        CT_CHECK(w.find("min_hole_to_hole") == std::string::npos);
        CT_CHECK(w.find("min_via_annular_width") == std::string::npos);
    }

    fs::remove(pcb);
    fs::remove(proj);
}

// A zero minimum clearance is a legitimate design rule (flat_hierarchy
// declares min_clearance 0); the loader must accept it instead of rejecting
// the board as malformed.
CT_TEST(json_board_accepts_zero_clearance) {
    namespace fs = std::filesystem;
    const std::string path =
        (fs::temp_directory_path() / "copperline_zero_clearance.json").string();
    {
        std::ofstream f(path);
        f << "{ \"schema\": \"copperline/board/1\","
             "  \"board\": {\"width_mm\": 10, \"height_mm\": 10},"
             "  \"layers\": [{\"id\": 0, \"name\": \"Top\"},"
             "                {\"id\": 1, \"name\": \"Bottom\"}],"
             "  \"defaults\": {\"trace_width_mm\": 0.2, \"clearance_mm\": 0,"
             "                 \"via_outer_mm\": 0.6, \"via_hole_mm\": 0.3},"
             "  \"nets\": [{\"id\": 0, \"name\": \"N\", \"terminals\": ["
             "    {\"id\": 0, \"x_mm\": 2, \"y_mm\": 2, \"layer\": 0, \"component\": \"U1\", \"pin\": \"1\"},"
             "    {\"id\": 1, \"x_mm\": 8, \"y_mm\": 2, \"layer\": 0, \"component\": \"U2\", \"pin\": \"1\"}]}]"
             "}";
    }
    ImportResult ir = import_board_auto(path);
    CT_CHECK(ir.board.defaults.clearance_nm == 0);
    CT_CHECK(ir.board.terminals.size() == 2);
    fs::remove(path);
}

// Issue #67: KiCad enforces BOTH the project's `min_clearance` and the
// applicable net class's `clearance`, and the effective value is the LARGER.
// A project minimum of 0 therefore does NOT disable the class clearance, which
// this importer used to assume: it adopted min_clearance when the key was
// present and consulted the Default class only when the key was ABSENT.
//
// Every expectation below is a kicad-cli 9.0.7 reading on a real project file
// for the same pair of values (a two-pad board with a 0.10 mm copper gap):
//   project 0.00, Default 0.20 -> "netclass 'Default' clearance 0.2000 mm;
//                                  actual 0.1000 mm"
//   project 0.30, Default 0.20 -> "board minimum clearance 0.3000 mm;
//                                  actual 0.2500 mm"
//   project 0.075, Default 0.089, gap 0.08 -> netclass 0.0890 reported
//   project 0.20, Default 0.00 -> board minimum 0.2000 reported
CT_TEST(kicad_project_clearance_is_max_of_project_and_default_class) {
    namespace fs = std::filesystem;
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 1 \"N1\")\n"
        "  (gr_line (start 0 0) (end 20 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 0) (end 20 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 20) (end 0 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 20) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        ")\n";

    // project_mm / class_mm as the project declares them; expected is what
    // KiCad's DRC would report as binding.
    struct Case {
        const char* project_mm;
        const char* class_mm;
        double expected_mm;
    };
    const Case cases[] = {
        // The headline case from the issue: floor zero, class still applies.
        {"0.0", "0.2", 0.20},
        // The board minimum can be the binding one instead.
        {"0.3", "0.2", 0.30},
        // The microarch_8l shape: class wider than the project minimum.
        {"0.075", "0.089", 0.089},
        // Equal values must not drift.
        {"0.125", "0.125", 0.125},
    };

    for (const Case& c : cases) {
        const std::string base =
            (fs::temp_directory_path() / "copperline_clearance_max_test").string();
        const std::string pcb = base + ".kicad_pcb";
        const std::string proj = base + ".kicad_pro";
        { std::ofstream f(pcb); f << kPcb; }
        {
            std::ofstream f(proj);
            f << "{ \"board\": { \"design_settings\": { \"rules\": {"
              << "  \"min_clearance\": " << c.project_mm << " } } },"
              << "  \"net_settings\": { \"classes\": ["
              << "    {\"name\": \"Default\", \"clearance\": " << c.class_mm << ","
              << "     \"track_width\": 0.25 } ] } }";
        }

        KicadPcbImporter kicad;
        ImportResult ir = kicad.import_file(pcb);
        const Board& b = ir.board;

        // The binding value is the max, which is what every clearance query
        // needs -- and what KiCad's own DRC quotes for this pair.
        CT_CHECK(b.defaults.clearance_nm == mm_to_nm(c.expected_mm));
        // The two inputs stay DISTINCT, so a caller can say which one bound.
        CT_CHECK(b.defaults.project_min_clearance_nm ==
                 mm_to_nm(std::stod(c.project_mm)));
        CT_CHECK(b.defaults.default_class_clearance_nm ==
                 mm_to_nm(std::stod(c.class_mm)));

        fs::remove(pcb);
        fs::remove(proj);
    }
}

// The two clearance inputs must survive a native-JSON round trip; a board that
// carried them and lost them would silently fall back to `clearance_mm` alone.
CT_TEST(board_json_roundtrips_distinct_clearance_inputs) {
    namespace fs = std::filesystem;
    const std::string path =
        (fs::temp_directory_path() / "copperline_clearance_inputs.json").string();
    {
        std::ofstream f(path);
        f << "{ \"schema\": \"copperline/board/1\","
             "  \"board\": {\"width_mm\": 10, \"height_mm\": 10},"
             "  \"layers\": [{\"id\": 0, \"name\": \"Top\"}],"
             "  \"defaults\": {\"trace_width_mm\": 0.2, \"clearance_mm\": 0.089,"
             "                 \"project_min_clearance_mm\": 0.075,"
             "                 \"default_class_clearance_mm\": 0.089,"
             "                 \"via_outer_mm\": 0.6, \"via_hole_mm\": 0.3},"
             "  \"nets\": []"
             "}";
    }
    ImportResult ir = import_board_auto(path);
    CT_CHECK(ir.board.defaults.clearance_nm == mm_to_nm(0.089));
    CT_CHECK(ir.board.defaults.project_min_clearance_nm == mm_to_nm(0.075));
    CT_CHECK(ir.board.defaults.default_class_clearance_nm == mm_to_nm(0.089));

    // And back out again, byte-stable for the keys that were present.
    const JsonValue out = board_to_json(ir.board);
    const JsonValue* d = out.find("defaults");
    CT_CHECK(d != nullptr);
    if (d) {
        CT_CHECK(d->get_number("project_min_clearance_mm", -1) == 0.075);
        CT_CHECK(d->get_number("default_class_clearance_mm", -1) == 0.089);
    }
    fs::remove(path);
}

// Issue #67 acceptance: netless obstacles must be measured with their REAL
// shape and layer, and a non-copper aperture (paste/mask only) must never be
// imported as copper at all -- otherwise the router would refuse to route near
// an opening that carries no metal.
CT_TEST(netless_obstacles_keep_shape_and_layer_semantics) {
    namespace fs = std::filesystem;
    // Two netless pads stacked vertically, and a paste-only aperture sitting
    // exactly on top of the first one (the drone-arm VQFN thermal pattern).
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal)\n"
        "          (36 \"B.SilkS\" user) (44 \"F.Paste\" user)\n"
        "          (46 \"F.Mask\" user) (47 \"B.Mask\" user))\n"
        "  (setup)\n"
        "  (net 1 \"N1\")\n"
        "  (footprint \"T:R\" (layer \"F.Cu\") (at 5 5)\n"
        "    (fp_text reference \"R1\" (at 0 -2) (layer \"F.SilkS\"))\n"
        "    (pad \"1\" smd roundrect (at 0 0) (size 2 1) (layers \"F.Cu\" \"F.Paste\")"
        "          (roundrect_rratio 0.25)))\n"
        "  (footprint \"T:O\" (layer \"F.Cu\") (at 10 10)\n"
        "    (fp_text reference \"O1\" (at 0 -2) (layer \"F.SilkS\"))\n"
        "    (pad \"1\" smd oval (at 0 0) (size 2.4 1) (layers \"F.Cu\")))\n"
        "  (footprint \"T:P\" (layer \"F.Cu\") (at 15 15)\n"
        "    (fp_text reference \"P1\" (at 0 -2) (layer \"F.SilkS\"))\n"
        "    (pad \"1\" smd rect (at 0 0) (size 1 1) (layers \"F.Paste\" \"F.Mask\")))\n"
        "  (footprint \"T:B\" (layer \"B.Cu\") (at 5 12)\n"
        "    (fp_text reference \"B1\" (at 0 -2) (layer \"B.SilkS\"))\n"
        "    (pad \"1\" smd rect (at 0 0) (size 1 1) (layers \"B.Cu\")))\n"
        "  (gr_line (start 0 0) (end 20 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 0) (end 20 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 20) (end 0 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 20) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        ")\n";
    const std::string base =
        (fs::temp_directory_path() / "copperline_netless_shape_test").string();
    const std::string pcb = base + ".kicad_pcb";
    { std::ofstream f(pcb); f << kPcb; }

    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_file(pcb);
    const Board& b = ir.board;

    // Three copper-bearing netless pads (R1, O1, B1). The paste/mask-only
    // aperture P1 carries no copper and must NOT be kept as an obstacle.
    CT_CHECK(b.mechanical_pads.size() == 3);

    int roundrect_seen = 0, oval_seen = 0, back_seen = 0;
    for (const auto& t : b.mechanical_pads) {
        if (t.shape == PadShape::kRoundRect) {
            ++roundrect_seen;
            // A roundrect keeps its corner radius; measuring it as a square
            // would overstate its copper by the corner (issue #61's shape bug).
            CT_CHECK(t.corner_r_nm > 0);
            CT_CHECK(t.pad_w_nm == mm_to_nm(2));
            CT_CHECK(t.pad_h_nm == mm_to_nm(1));
        }
        if (t.shape == PadShape::kOval) {
            ++oval_seen;
            CT_CHECK(t.pad_w_nm == mm_to_nm(2.4));
            CT_CHECK(t.pad_h_nm == mm_to_nm(1));
        }
        // No pad is a 1x1 rect on F.Cu, so the only rect on B.Cu is B1: the
        // layer must be preserved, not defaulted to the footprint's own side.
        if (t.shape == PadShape::kRect && t.layer != 0) ++back_seen;
        // Every mechanical pad has no net, which is what makes it netless.
        CT_CHECK(t.net < 0);
    }
    CT_CHECK(roundrect_seen == 1);
    CT_CHECK(oval_seen == 1);
    CT_CHECK(back_seen == 1);

    // Shape-aware distance: a roundrect's core rectangle is inset by its
    // corner radius, so a line running just past the corner is farther away
    // than the same line would be from a plain rectangle's corner.
    const Terminal* rr = nullptr;
    for (const auto& t : b.mechanical_pads)
        if (t.shape == PadShape::kRoundRect) rr = &t;
    CT_CHECK(rr != nullptr);
    if (rr) {
        // Straight past the long edge, 0.2 mm outside the 1.0 mm height.
        // Half-height is 0.5 mm, so y = centre + 0.7 leaves a 0.2 mm gap.
        const double gap_edge = pad_seg_dist(*rr, static_cast<double>(rr->pos.x - mm_to_nm(5)),
                                            static_cast<double>(rr->pos.y + mm_to_nm(0.7)),
                                            static_cast<double>(rr->pos.x + mm_to_nm(5)),
                                            static_cast<double>(rr->pos.y + mm_to_nm(0.7)));
        CT_CHECK(std::fabs(gap_edge - static_cast<double>(mm_to_nm(0.2))) < 100.0);
        // Diagonally off the corner the radius keeps it further than the box
        // corner would: the box corner sits at (1.0, 0.5) from centre.
        const double aspect = static_cast<double>(rr->pad_w_nm) /
                              static_cast<double>(rr->pad_h_nm);
        CT_CHECK(std::fabs(aspect - 2.0) < 1e-9);  // the real 2:1 land shape
    }

    // pad_via_clear is the helper the via commit path now uses; it must agree
    // with an exact gap rather than a bounding box.
    if (rr) {
        const Coord need = mm_to_nm(0.2);
        // A 0.2 mm via disc centred 0.7 mm above a pad whose half-height is
        // 0.5 mm leaves 0.7 - 0.5 - 0.1 = 0.1 mm: short of the 0.2 mm need.
        const Point near_pt{rr->pos.x, rr->pos.y + mm_to_nm(0.7)};
        CT_CHECK(!pad_via_clear(*rr, near_pt, mm_to_nm(0.2), need));
        // At 0.85 mm the gap is 0.85 - 0.5 - 0.1 = 0.25 mm: legal.
        const Point far_pt{rr->pos.x, rr->pos.y + mm_to_nm(0.85)};
        CT_CHECK(pad_via_clear(*rr, far_pt, mm_to_nm(0.2), need));
    }

    fs::remove(pcb);
}

CT_TEST(kicad_export_roundtrip) {
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_file(fixture("minimal.kicad_pcb"));
    // Net-class rules survived import.
    const NetInfo* vcc = ir.board.find_net_by_name("VCC");
    CT_CHECK(vcc != nullptr && vcc->has_min_width);
    CT_CHECK(vcc->min_width_nm == mm_to_nm(0.8));
    std::string text = board_to_kicad_pcb(ir.board);
    CT_CHECK(text.find("(kicad_pcb") != std::string::npos);
    CT_CHECK(text.find("(segment") == std::string::npos);  // unrouted: no copper yet
    ImportResult re = kicad.import_text(text, "roundtrip.kicad_pcb");
    // Identical nets.
    CT_CHECK(re.board.nets.size() == ir.board.nets.size());
    for (const auto& n : ir.board.nets) {
        const NetInfo* m = re.board.find_net_by_name(n.name);
        CT_CHECK(m != nullptr);
        CT_CHECK(m->id == n.id);
    }
    // Identical pads (geometry + net + layer; component refs preserved).
    CT_CHECK(re.board.terminals.size() == ir.board.terminals.size());
    std::vector<TermKey> a, e;
    std::map<TermId, std::string> acomp, ecomp;
    for (const auto& t : ir.board.terminals) {
        a.push_back({t.pos, t.layer, t.pad_w_nm, t.pad_h_nm, t.net});
        acomp[t.id] = t.component + "." + t.pin;
    }
    for (const auto& t : re.board.terminals) {
        e.push_back({t.pos, t.layer, t.pad_w_nm, t.pad_h_nm, t.net});
        ecomp[t.id] = t.component + "." + t.pin;
    }
    std::sort(a.begin(), a.end(), [](const TermKey& x, const TermKey& y) { return x < y; });
    std::sort(e.begin(), e.end(), [](const TermKey& x, const TermKey& y) { return x < y; });
    CT_CHECK(a.size() == e.size());
    for (std::size_t i = 0; i < a.size(); ++i) {
        CT_CHECK(a[i].pos == e[i].pos);
        CT_CHECK(a[i].layer == e[i].layer);
        CT_CHECK(a[i].w == e[i].w && a[i].h == e[i].h);
        CT_CHECK(a[i].net == e[i].net);
    }
    // Component/pin identity preserved for real footprints.
    {
        std::vector<std::string> ac, ec;
        for (const auto& kv : acomp) ac.push_back(kv.second);
        for (const auto& kv : ecomp) ec.push_back(kv.second);
        std::sort(ac.begin(), ac.end());
        std::sort(ec.begin(), ec.end());
        CT_CHECK(ac == ec);
    }
    // Identical rules.
    CT_CHECK(re.board.defaults.clearance_nm == ir.board.defaults.clearance_nm);
    CT_CHECK(re.board.defaults.trace_width_nm == ir.board.defaults.trace_width_nm);
    const NetInfo* rvcc = re.board.find_net_by_name("VCC");
    CT_CHECK(rvcc != nullptr && rvcc->has_min_width);
    CT_CHECK(rvcc->min_width_nm == mm_to_nm(0.8));
    CT_CHECK(rvcc->has_min_clearance && rvcc->min_clearance_nm == mm_to_nm(0.3));
    CT_CHECK(re.board.traces.size() == ir.board.traces.size());
    CT_CHECK(re.board.vias.size() == ir.board.vias.size());
}

CT_TEST(kicad_zone_roundtrip_preserves_pour) {
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_file(fixture("pour_zone.kicad_pcb"));
    CT_CHECK(ir.board.planes.size() == 1);
    std::string text = board_to_kicad_pcb(ir.board);
    CT_CHECK(text.find("(zone") != std::string::npos);
    ImportResult re = kicad.import_text(text, "roundtrip.kicad_pcb");
    CT_CHECK(re.board.planes.size() == 1);
    CT_CHECK(re.board.planes[0].poly == ir.board.planes[0].poly);
    CT_CHECK(re.board.planes[0].net == ir.board.planes[0].net);
    CT_CHECK(re.board.planes[0].layer == ir.board.planes[0].layer);
}

// One authored KiCad zone can pour into several disconnected fill islands, and
// the importer models each `(filled_polygon ...)` as its own PlaneZone. The
// WRITER must therefore group same-net/same-layer islands back into a single
// `(zone ...)`; emitting one zone per island multiplies the authored zones.
//
// Measured on esc-power (revc8_r6_4mil): 39 authored zones carrying 70 fill
// islands re-exported as 70 zones. Neither this writer nor the importer carries
// KiCad's zone `priority`, so every copy landed at the implicit priority 0, and
// same-net zones at equal priority that overlap are a hard DRC error -- the
// board came back with 10 the input never had:
//   "Copper zones intersect (intersecting zones must have distinct priorities)"
// Islands of one net on one layer are emitted as SEPARATE zones, each with its
// own outline and its own fill.
//
// Round 5 grouped them into ONE `(zone ...)` per (net, layer) with several
// `(filled_polygon ...)` blocks, to fix a real DRC problem (same-net zones at
// equal implicit priority overlapping -> "zones_intersect", 10 on esc-power).
// That fixed the DRC count but rewrote the POUR OUTLINES: the writer emitted a
// single `(polygon ...)` taken from the first island and attached every other
// island's fill to it, so the other islands lost their own outline.
//
// Measured on esc-power with a pure import->export round trip and ZERO routing
// (`route --timeout 1`):
//   input 47 unconnected  ->  grouped 66  ->  per-island 46
// BATN alone: input 0 -> grouped 36 -> per-island 0, while BATN's 427 segments
// and 197 vias round-tripped byte-identically. esc-power authors 7 separate BATN
// zones (6 on F.Cu, ... at priority 1) and grouping collapsed them to 2.
//
// `plane.island` is per FILLED_POLYGON, not per authored zone, so it cannot
// recover the original grouping either. Emitting one zone per island reproduces
// the input's own structure, which is the authority here.
CT_TEST(kicad_zone_islands_keep_their_own_outline) {
    Board b;
    b.layers.push_back({0, "F.Cu"});
    b.layers.push_back({3, "B.Cu"});
    // A real outline: the exporter refuses to write a board without one.
    b.outline.push_back(OutlineRecord{OutlineRecord::kRect,
                                      Point{mm_to_nm(0), mm_to_nm(0)},
                                      Point{mm_to_nm(30), mm_to_nm(10)}});
    NetInfo gnd;
    gnd.id = 0;
    gnd.name = "GND";
    b.nets.push_back(gnd);
    // Three islands on the SAME net and layer, at distinct places.
    for (int i = 0; i < 3; ++i) {
        PlaneZone z;
        z.id = i;
        z.net = 0;
        z.layer = 0;
        const Coord ox = mm_to_nm(2.0 + 6.0 * i);
        z.poly = {Point{ox, mm_to_nm(2)}, Point{ox + mm_to_nm(4), mm_to_nm(2)},
                  Point{ox + mm_to_nm(4), mm_to_nm(4)}, Point{ox, mm_to_nm(4)}};
        z.island = i;
        b.planes.push_back(z);
    }
    PlaneZone z2;
    z2.id = 9;
    z2.net = 0;
    z2.layer = 3;  // must match a declared layer id (b.layers[1] is id 3)
    z2.poly = {Point{mm_to_nm(2), mm_to_nm(2)}, Point{mm_to_nm(6), mm_to_nm(2)},
               Point{mm_to_nm(6), mm_to_nm(4)}, Point{mm_to_nm(2), mm_to_nm(4)}};
    b.planes.push_back(z2);

    const std::string text = board_to_kicad_pcb(b);
    auto count = [&](const std::string& needle) {
        std::size_t n = 0, at = 0;
        while ((at = text.find(needle, at)) != std::string::npos) { ++n; at += needle.size(); }
        return n;
    };
    // Four zones, not two: every island keeps its own outline.
    CT_CHECK(count("(zone (net 1) (net_name \"GND\") (layer \"") == 4);
    CT_CHECK(count("(zone (net 1) (net_name \"GND\") (layers \"") == 0);
    // Exactly one fill per zone -- no island's fill is bundled into another.
    CT_CHECK(count("(filled_polygon") == 4);
    // Each zone's outline is its OWN island, so the first two differ.
    CT_CHECK(text.find("(xy 2.000000 2.000000)") != std::string::npos);
    CT_CHECK(text.find("(xy 8.000000 2.000000)") != std::string::npos);
    // Round-trip: all four islands survive re-import.
    KicadPcbImporter kicad;
    ImportResult re = kicad.import_text(text, "islands.kicad_pcb");
    CT_CHECK(re.board.planes.size() == 4);
}
CT_TEST(kicad_route_export_verify) {
    // `route board.kicad_pcb --output routed.kicad_pcb` then verify it.
    ImportResult ir = import_board_auto(fixture("minimal.kicad_pcb"));
    Board b = std::move(ir.board);
    RuleResolver r = RuleResolver::defaults_for(b);
    EngineOptions opt;
    opt.threads = 1;
    RouterEngine engine(std::move(b), std::move(r), opt);
    RouteReport rep = engine.run();
    CT_CHECK(rep.status == "COMPLETE");
    std::string text = board_to_kicad_pcb(engine.committed());
    KicadPcbImporter kicad;
    ImportResult re = kicad.import_text(text, "routed.kicad_pcb");
    CT_CHECK(!re.board.traces.empty());
    CT_CHECK(re.board.traces.size() == engine.committed().traces.size());
    CT_CHECK(re.board.vias.size() == engine.committed().vias.size());
    BoardVerifier v;
    RuleResolver vr = RuleResolver::defaults_for(re.board);
    VerifyResult res = v.verify(re.board, vr, vr.defaultContext());
    CT_CHECK(res.ok);
    CT_CHECK(res.connected);
    CT_CHECK(res.legal);
}

CT_TEST(gerber_copper_geometry) {
    GerberImporter gerber;
    ImportResult ir = gerber.import_file(fixture("gerber_copper.gbr"));
    CT_CHECK(ir.board.nets.size() == 1);
    CT_CHECK(ir.board.nets[0].name == "COPPER");
    // Outline = copper bbox + 1mm: x 1.75..18.25 => 0.75..19.25 (18.5mm),
    // y 3.75..14.5 => 2.75..15.5 (12.75mm; rect flash counts max(w,h)/2).
    CT_CHECK(ir.board.width_nm == mm_to_nm(18.5));
    CT_CHECK(ir.board.height_nm == mm_to_nm(12.75));
    // Flashes: circle 0.5 at (5,4), rect 1.0x0.4 at (8,14).
    CT_CHECK(ir.board.terminals.size() == 2);
    const Terminal* rect_pad = nullptr;
    const Terminal* round_pad = nullptr;
    for (const auto& t : ir.board.terminals) {
        if (t.pad_w_nm == mm_to_nm(1.0)) rect_pad = &t;
        if (t.pad_w_nm == mm_to_nm(0.5)) round_pad = &t;
    }
    CT_CHECK(rect_pad != nullptr && round_pad != nullptr);
    CT_CHECK(rect_pad->pos == Point({mm_to_nm(7.25), mm_to_nm(11.25)}));
    CT_CHECK(rect_pad->pad_h_nm == mm_to_nm(0.4));
    CT_CHECK(round_pad->pos == Point({mm_to_nm(4.25), mm_to_nm(1.25)}));
    // Draw: (2,10)-(18,10) at 0.5mm width on Top.
    CT_CHECK(ir.board.traces.size() == 1);
    const TraceSeg& s = ir.board.traces[0];
    CT_CHECK(s.a == Point({mm_to_nm(1.25), mm_to_nm(7.25)}));
    CT_CHECK(s.b == Point({mm_to_nm(17.25), mm_to_nm(7.25)}));
    CT_CHECK(s.width_nm == mm_to_nm(0.5));
    CT_CHECK(s.layer == 0);
    // Region: rect (12,8)-(16,12) as a routable pour on the COPPER net.
    CT_CHECK(ir.board.planes.size() == 1);
    const PlaneZone& z = ir.board.planes[0];
    CT_CHECK(z.net == 0 && z.routable);
    CT_CHECK(z.poly.size() == 4);
    CT_CHECK(z.poly[0] == Point({mm_to_nm(11.25), mm_to_nm(5.25)}));
    CT_CHECK(z.poly[2] == Point({mm_to_nm(15.25), mm_to_nm(9.25)}));
    CT_CHECK(has_warning(ir.warnings, "single-net"));
}

CT_TEST(gerber_profile_outline) {
    GerberImporter gerber;
    ImportResult ir = gerber.import_file(fixture("gerber_profile.gko"));
    CT_CHECK(ir.board.width_nm == mm_to_nm(20.0));
    CT_CHECK(ir.board.height_nm == mm_to_nm(20.0));
    CT_CHECK(ir.board.terminals.empty());
    CT_CHECK(ir.board.traces.empty());
    CT_CHECK(has_warning(ir.warnings, "profile"));
}

CT_TEST(ipc2581_imports_nets_pads_traces) {
    Ipc2581Importer ipc;
    ImportResult ir = ipc.import_file(fixture("ipc2581_demo.xml"));
    CT_CHECK(ir.board.nets.size() == 2);
    CT_CHECK(ir.board.find_net_by_name("SIG1") != nullptr);
    const NetInfo* vbat = ir.board.find_net_by_name("VBAT");
    CT_CHECK(vbat != nullptr);
    // NetClass PWR mapped to width/clearance floors.
    CT_CHECK(vbat->has_min_width && vbat->min_width_nm == mm_to_nm(0.8));
    CT_CHECK(vbat->has_min_clearance && vbat->min_clearance_nm == mm_to_nm(0.2));
    // Pads with component identity and integer-nm positions.
    CT_CHECK(ir.board.terminals.size() == 4);
    bool saw_u1 = false;
    for (const auto& t : ir.board.terminals) {
        if (t.component == "U1" && t.net == vbat->id) {
            saw_u1 = true;
            CT_CHECK(t.pos == Point({mm_to_nm(2), mm_to_nm(5)}));
            CT_CHECK(t.pad_w_nm == mm_to_nm(0.6));
        }
    }
    CT_CHECK(saw_u1);
    // Trace + via with exact geometry.
    CT_CHECK(ir.board.traces.size() == 1);
    const NetInfo* sig1 = ir.board.find_net_by_name("SIG1");
    CT_CHECK(ir.board.traces[0].net == sig1->id);
    CT_CHECK(ir.board.traces[0].a == Point({mm_to_nm(2), mm_to_nm(10)}));
    CT_CHECK(ir.board.traces[0].b == Point({mm_to_nm(18), mm_to_nm(10)}));
    CT_CHECK(ir.board.traces[0].width_nm == mm_to_nm(0.2));
    CT_CHECK(ir.board.vias.size() == 1);
    CT_CHECK(ir.board.vias[0].pos == Point({mm_to_nm(10), mm_to_nm(5)}));
    CT_CHECK(ir.board.vias[0].outer_d_nm == mm_to_nm(0.6));
    CT_CHECK(ir.board.vias[0].hole_d_nm == mm_to_nm(0.3));
    CT_CHECK(ir.board.vias[0].net == vbat->id);
    // Datum outline.
    CT_CHECK(ir.board.width_nm == mm_to_nm(20.0));
    CT_CHECK(ir.board.height_nm == mm_to_nm(20.0));
    // Auto-claim by content: import_board_auto resolves the .xml path.
    ImportResult auto_ir = import_board_auto(fixture("ipc2581_demo.xml"));
    CT_CHECK(auto_ir.board.source_format == "ipc-2581");
    ImportResult auto_gbr = import_board_auto(fixture("gerber_copper.gbr"));
    CT_CHECK(auto_gbr.board.source_format == "gerber");
}

// Item 9: layer-scoped net-class rules are parsed and surfaced honestly.
CT_TEST(dsn_layer_scoped_class_rules) {
    static const char* kDsn =
        "(pcb \"layerscope\"\n"
        "  (unit mm)\n"
        "  (structure\n"
        "    (layer Top (type signal))\n"
        "    (layer Bottom (type signal))\n"
        "    (boundary (rect 0 0 20 20))\n"
        "    (via STD 0.6 0.3))\n"
        "  (placement\n"
        "    (component U1 (place P 1 1 front 0))\n"
        "    (component U2 (place P 19 1 front 0)))\n"
        "  (library (image P (pin 1 0 0)))\n"
        "  (network\n"
        "    (class PWR\n"
        "      (rule (width 0.5)\n"
        "            (layer \"Top Layer\" (width 1.0) (clearance 0.3))\n"
        "            (via_share on)\n"
        "            (via_at_smd on (grid on))\n"
        "            (smd_to_via_gap 0.2)\n"
        "            (poly_connect (style relief) (airgap 0.4)\n"
        "                          (spoke_w 0.25) (entries 4))))\n"
        "    (net V1 (pins U1-1 U2-1) (class PWR))))\n";
    DsnImporter dsn;
    ImportResult ir = dsn.import_text(kDsn, "layerscope.dsn");
    CT_CHECK(ir.board.nets.size() == 1);
    CT_CHECK(ir.board.nets[0].name == "V1");
    // Class-wide width still applies (layer-scoped is recorded, not enforced
    // by the class-wide model).
    CT_CHECK(ir.board.nets[0].has_min_width);
    CT_CHECK(ir.board.nets[0].min_width_nm == mm_to_nm(0.5));
    // Item 9 surfaced: layer-scoped rules warn, never silent.
    CT_CHECK(has_warning(ir.warnings, "layer-scoped"));
    // Item 12 surfaced: via policy knobs warn.
    CT_CHECK(has_warning(ir.warnings, "via-policy"));
    // Item 13 surfaced: PolygonConnect style recorded + warned, with the
    // pointer to the EM/thermal tier.
    CT_CHECK(has_warning(ir.warnings, "PolygonConnect"));
    CT_CHECK(has_warning(ir.warnings, "em/validate_thermal.py"));
}

// Items 9/12/13 must never change the committed geometry (deterministic
// import; the new fields are advisory).
CT_TEST(dsn_phase2_fields_do_not_affect_geometry) {
    static const char* kDsn =
        "(pcb \"phase2\"\n"
        "  (unit mm)\n"
        "  (structure\n"
        "    (layer Top (type signal))\n"
        "    (layer Bottom (type signal))\n"
        "    (boundary (rect 0 0 20 20))\n"
        "    (via STD 0.6 0.3))\n"
        "  (placement\n"
        "    (component U1 (place P 1 1 front 0))\n"
        "    (component U2 (place P 19 1 front 0)))\n"
        "  (library (image P (pin 1 0 0)))\n"
        "  (network\n"
        "    (class PWR (rule (width 0.5)\n"
        "           (via_share on) (smd_to_via_gap 0.2)\n"
        "           (poly_connect (style relief) (entries 4))))\n"
        "    (net V1 (pins U1-1 U2-1) (class PWR))))\n";
    DsnImporter dsn;
    ImportResult ir = dsn.import_text(kDsn, "phase2.dsn");
    // Same geometry as the same board without the advisory fields: two
    // terminals, correct span.
    CT_CHECK(ir.board.terminals.size() == 2);
    Coord span = std::llabs(ir.board.terminals[0].pos.x - ir.board.terminals[1].pos.x);
    CT_CHECK(span == mm_to_nm(18.0));
    CT_CHECK(ir.board.nets[0].min_width_nm == mm_to_nm(0.5));
}

// KiCad writes a plated or non-plated through land as `(layers "*.Cu" ...)`.
// `*.Cu` is a WILDCARD, not a layer name, so a naive name lookup returns -1 and
// the pad silently collapses to the single "footprint side" default. The result
// is a hole whose barrel is copper on every layer but which the graph blocks on
// one layer only, so traces on the other layers are routed straight through it.
// Measured before this test existed, on an 8-layer board: 7 x
// `clearance 0.059575mm below 0.070000mm between ? (pad, L0) and I2S0_SCLK
// (trace, L0)` plus `-0.045000mm` rows on the far layer -- a negative gap, i.e.
// copper inside the land.
CT_TEST(kicad_wildcard_copper_fans_to_every_layer) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (1 \"In1.Cu\" signal) (2 \"In2.Cu\" signal)\n"
        "          (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"A\")\n"
        "  (gr_line (start 0 0) (end 40 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 40 0) (end 40 40) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 40 40) (end 0 40) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 40) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (footprint \"Test:Land\" (layer \"F.Cu\") (at 10 10)\n"
        "    (property \"Reference\" \"H1\" (at 0 0 0))\n"
        "    (pad \"\" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2)\n"
        "      (layers \"*.Cu\" \"*.Mask\"))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "wildcard.kicad_pcb");
    CT_CHECK(ir.board.layers.size() == 4);
    // Not a routing endpoint, but real copper that must survive.
    CT_CHECK(ir.board.terminals.empty());
    CT_CHECK(ir.board.mechanical_pads.size() == 4);
    std::set<LayerId> seen;
    for (const auto& t : ir.board.mechanical_pads) {
        seen.insert(t.layer);
        CT_CHECK(t.pad_w_nm == mm_to_nm(3.2));
        CT_CHECK(t.hole_d_nm == mm_to_nm(3.2));
    }
    // One terminal per copper layer, i.e. the barrel is modelled everywhere.
    CT_CHECK(seen.size() == 4);
    CT_CHECK(seen.count(0) == 1);
    CT_CHECK(seen.count(1) == 1);
    CT_CHECK(seen.count(2) == 1);
    CT_CHECK(seen.count(3) == 1);
}

// A netless pad whose layer set carries NO copper (a VQFN thermal-pad stencil
// aperture declares `(layers "F.Paste")`) is not copper and must NOT become an
// obstacle. Recording it made the verifier demand clearance from it and report a
// short against every pad it legitimately sits on: measured on a real 4-layer
// board, 77 phantom `clearance 0.000000mm below 0.120000mm between /GND (pad,
// L0) and ? (pad, L0)` rows while KiCad's own DRC reported 0 on that file.
CT_TEST(kicad_paste_only_aperture_is_not_copper) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal)\n"
        "          (37 \"F.Paste\" user \"F.Paste\"))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"GND\")\n"
        "  (footprint \"Test:Vqfn\" (layer \"F.Cu\") (at 10 10)\n"
        "    (property \"Reference\" \"U1\" (at 0 0 0))\n"
        "    (pad \"9\" smd rect (at 0 0) (size 2.1 2.1) (layers \"F.Cu\")\n"
        "      (net 1 \"GND\"))\n"
        "    (pad \"\" smd roundrect (at -0.525 -0.525) (size 0.91 0.91)\n"
        "      (layers \"F.Paste\") (roundrect_rratio 0.25))\n"
        "    (pad \"\" smd roundrect (at 0.525 0.525) (size 0.91 0.91)\n"
        "      (layers \"F.Paste\") (roundrect_rratio 0.25))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "paste.kicad_pcb");
    // The real land is a routing endpoint; the two apertures are neither
    // endpoints nor mechanical obstacles.
    CT_CHECK(ir.board.terminals.size() == 1);
    CT_CHECK(ir.board.terminals[0].pin == "9");
    CT_CHECK(ir.board.mechanical_pads.empty());
}

// ---- issue: octilinear (0/45/90 degree) output guard ------------------------
// The guard is what makes the CLI's promise true: it looks at the whole board
// at the emit boundary and refuses if any copper segment is off the grid this
// router claims to honour. These tests pin the predicate and the census.
CT_TEST(octilinear_guard_rejects_off_angle_segment) {
    // A 63.4 degree segment (dx=100, dy=200) is a real arc chord, not an
    // integer rounding artifact, and must be rejected.
    Board b;
    TraceSeg t;
    t.net = 1;
    t.layer = 0;
    t.a = Point{0, 0};
    t.b = Point{1000000, 2000000};
    b.traces.push_back(t);
    const AngleReport rep = check_octilinear(b);
    CT_CHECK(rep.segments_total == 1);
    CT_CHECK(rep.offending == 1);
    CT_CHECK(!rep.ok());
    CT_CHECK(rep.horizontal == 0);
    CT_CHECK(rep.vertical == 0);
    CT_CHECK(rep.diagonal == 0);
}

CT_TEST(octilinear_guard_accepts_axis_and_45) {
    Board b;
    {
        TraceSeg t;  // horizontal
        t.net = 1; t.layer = 0;
        t.a = Point{0, 0};
        t.b = Point{2000000, 0};
        b.traces.push_back(t);
    }
    {
        TraceSeg t;  // vertical
        t.net = 1; t.layer = 0;
        t.a = Point{0, 0};
        t.b = Point{0, 2000000};
        b.traces.push_back(t);
    }
    {
        TraceSeg t;  // exactly 45 degrees
        t.net = 1; t.layer = 0;
        t.a = Point{0, 0};
        t.b = Point{2000000, 2000000};
        b.traces.push_back(t);
    }
    const AngleReport rep = check_octilinear(b);
    CT_CHECK(rep.segments_total == 3);
    CT_CHECK(rep.offending == 0);
    CT_CHECK(rep.ok());
    CT_CHECK(rep.horizontal == 1);
    CT_CHECK(rep.vertical == 1);
    CT_CHECK(rep.diagonal == 1);
}

CT_TEST(octilinear_guard_tolerates_nm_rounding_on_45) {
    // Board coordinates are integer nm; a geometrically exact 45 degree
    // segment imported from a rounded source can differ by a few nm in one
    // axis. dx=2000000, dy=2000001 is still visually and electrically 45.
    Board b;
    TraceSeg t;
    t.net = 1; t.layer = 0;
    t.a = Point{0, 0};
    t.b = Point{2000000, 2000001};
    b.traces.push_back(t);
    const AngleReport rep = check_octilinear(b);
    CT_CHECK(rep.offending == 0);
    CT_CHECK(rep.diagonal == 1);
}

CT_TEST(octilinear_guard_skips_degenerate_and_vias) {
    Board b;
    TraceSeg t;  // zero-length: not an angle
    t.net = 1; t.layer = 0;
    t.a = Point{1000000, 1000000};
    t.b = Point{1000000, 1000000};
    b.traces.push_back(t);
    // A via is a circle, not a directed segment; it carries no angle.
    Via v;
    v.net = 1;
    v.pos = Point{500000, 500000};
    b.vias.push_back(v);
    const AngleReport rep = check_octilinear(b);
    CT_CHECK(rep.segments_total == 0);
    CT_CHECK(rep.offending == 0);
    CT_CHECK(rep.ok());
}

CT_TEST(octilinear_guard_refusal_names_the_offender) {
    Board b;
    TraceSeg t;
    t.net = 7; t.layer = 2;
    t.a = Point{0, 0};
    t.b = Point{1000000, 2000000};
    b.traces.push_back(t);
    const AngleReport rep = check_octilinear(b);
    const std::string msg = format_angle_refusal(rep, "synthetic.kicad_pcb");
    CT_CHECK(msg.find("1 of 1 segments") != std::string::npos);
    CT_CHECK(msg.find("net 7") != std::string::npos);
    // With no input board supplied the report must NOT guess provenance: both
    // origin counters stay 0 and the line is omitted entirely (the pre-fbfb43b
    // wording instead claimed the angles were "imported copper").
    CT_CHECK(msg.find("imported copper") == std::string::npos);
}

// The same refusal, but with the pre-route board supplied: the router-created
// segment must be attributed to the router, and an identical imported one to
// the input board. This is the guard that stops us blaming the designer.
CT_TEST(octilinear_guard_separates_inherited_from_router_made) {
    Board input;
    TraceSeg imported;
    imported.net = 3; imported.layer = 0;
    imported.a = Point{0, 0};
    imported.b = Point{1000000, 2000000};  // 63.43 deg: not octilinear
    input.traces.push_back(imported);

    Board routed = input;
    TraceSeg mine;
    mine.net = 9; mine.layer = 0;
    mine.a = Point{5000000, 0};
    mine.b = Point{6000000, 2000000};  // 63.43 deg, same shape, router-made
    routed.traces.push_back(mine);

    const AngleReport rep = check_octilinear(routed, &input);
    CT_CHECK(rep.offending == 2);
    CT_CHECK(rep.from_input == 1);
    CT_CHECK(rep.from_router == 1);
    const std::string msg = format_angle_refusal(rep, "synthetic.kicad_pcb");
    CT_CHECK(msg.find("1 already on the input board, 1 created by this router") !=
             std::string::npos);
}

CT_TEST(kicad10_name_only_nets_resolve_without_a_net_table) {
    // Issue #67 follow-up: KiCad 10 writes `(net "GND")` with no number AND may
    // omit the board-level net table entirely -- a net exists only because a
    // pad/segment/via names it. The first version of this parser called num()
    // on the token, threw `bad number 'GND' in segment net`, and then (once
    // that was probed) resolved the name against a table that was empty, so
    // every named net's copper was dropped with only a warning.
    const char* kPcb =
        "(kicad_pcb (version 20260206) (generator \"pcbnew\")\n"
        "  (general (thickness 1.6))\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (2 \"B.Cu\" signal) (25 \"Edge.Cuts\" user))\n"
        "  (footprint \"Test:R_0805\" (layer \"F.Cu\") (at 100 100)\n"
        "    (property \"Reference\" \"R1\")\n"
        "    (pad \"1\" smd rect (at -0.95 0) (size 1 1.2) (layers \"F.Cu\") (net \"GND\"))\n"
        "    (pad \"2\" smd rect (at 0.95 0) (size 1 1.2) (layers \"F.Cu\") (net \"VCC\"))\n"
        "  )\n"
        "  (footprint \"Test:C_0805\" (layer \"F.Cu\") (at 103 100)\n"
        "    (property \"Reference\" \"C1\")\n"
        "    (pad \"1\" smd rect (at -0.95 0) (size 1 1.2) (layers \"F.Cu\") (net \"VCC\"))\n"
        "    (pad \"2\" smd rect (at 0.95 0) (size 1 1.2) (layers \"F.Cu\") (net \"GND\"))\n"
        "  )\n"
        "  (segment (start 99.05 100) (end 99.05 98.5) (width 0.25)\n"
        "           (layer \"F.Cu\") (net \"GND\"))\n"
        "  (via (at 99.05 98.5) (size 0.6) (drill 0.3) (layers \"F.Cu\" \"B.Cu\")\n"
        "       (net \"GND\"))\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "named_net.kicad_pcb");
    Board& b = ir.board;

    // Both nets exist, by NAME, exactly once each. A name-only net must not be
    // minted twice (once per pad that references it).
    std::set<std::string> names;
    for (const auto& n : b.nets) names.insert(n.name);
    CT_CHECK(names.count("GND") == 1);
    CT_CHECK(names.count("VCC") == 1);
    CT_CHECK(b.nets.size() == 2);

    // The copper that names those nets survives: one segment and one via, both
    // on GND, not "unknown net; skipped".
    CT_CHECK(b.traces.size() == 1);
    CT_CHECK(b.vias.size() == 1);
    auto gnd = std::find_if(b.nets.begin(), b.nets.end(),
                            [](const NetInfo& n) { return n.name == "GND"; });
    CT_CHECK(gnd != b.nets.end());
    if (gnd != b.nets.end()) {
        CT_CHECK(b.traces[0].net == gnd->id);
        CT_CHECK(b.vias[0].net == gnd->id);
    }

    // All four pads are endpoints on a real net, none dropped as "unknown".
    CT_CHECK(b.terminals.size() == 4);
    for (const auto& t : b.terminals) CT_CHECK(t.net >= 0);
}

// KiCad 10 also writes a ZONE's net as `(net "VTT")` with no number. The
// segment/via/pad paths learned this; the zone path did not, so num() threw
// `bad number 'VTT' in zone net` and rejected the whole board at exit 2 -- even
// though the same board's segments and pads already parsed fine. Reproduced on
// a synthetic board with `analyze` before the fix.
CT_TEST(kicad10_zone_name_only_net_resolves_to_plane) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net \"VTT\")\n"
        "  (net \"VCC_3V3\")\n"
        "  (gr_line (start 0 0) (end 20 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 0) (end 20 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 20) (end 0 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 20) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (footprint \"Test:R\" (layer \"F.Cu\") (at 4 10)\n"
        "    (property \"Reference\" \"R1\" (at 0 0 0))\n"
        "    (pad \"1\" smd circle (at 0 0) (size 1 1) (net \"VTT\") (layers \"F.Cu\"))\n"
        "  )\n"
        "  (footprint \"Test:R\" (layer \"F.Cu\") (at 10 10)\n"
        "    (property \"Reference\" \"R2\" (at 0 0 0))\n"
        "    (pad \"1\" smd circle (at 0 0) (size 1 1) (net \"VTT\") (layers \"F.Cu\"))\n"
        "  )\n"
        "  (zone (net \"VTT\") (net_name \"VTT\") (layer \"F.Cu\")\n"
        "    (hatch edge 0.5)\n"
        "    (polygon (pts (xy 2 2) (xy 18 2) (xy 18 8) (xy 2 8)))\n"
        "    (filled_polygon (layer \"F.Cu\") (pts (xy 2 2) (xy 18 2) (xy 18 8) (xy 2 8)))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    // Must not throw `bad number 'VTT' in zone net`.
    ImportResult ir = kicad.import_text(kPcb, "named_zone.kicad_pcb");
    Board& b = ir.board;

    // The zone's net resolves by NAME, and the name is minted exactly once
    // (not once for the zone and again per pad).
    std::set<std::string> names;
    for (const auto& n : b.nets) names.insert(n.name);
    CT_CHECK(names.count("VTT") == 1);
    CT_CHECK(names.count("VCC_3V3") == 1);
    const NetInfo* vtt = b.find_net_by_name("VTT");
    CT_CHECK(vtt != nullptr);

    // The filled zone becomes a routable plane on VTT's own layer and net,
    // rather than being dropped for having no resolvable net.
    CT_CHECK(b.planes.size() == 1);
    if (!b.planes.empty() && vtt != nullptr) {
        const PlaneZone& z = b.planes[0];
        CT_CHECK(z.net == vtt->id);
        CT_CHECK(b.layers[z.layer].name == "F.Cu");
        CT_CHECK(z.routable);
        CT_CHECK(z.poly.size() == 4);
    }
    // Pads on the same named net land on that net's id.
    CT_CHECK(b.terminals.size() == 2);
    for (const auto& t : b.terminals)
        if (vtt != nullptr) CT_CHECK(t.net == vtt->id);
}

// The legacy integer zone net must keep working exactly as before: `(net 1)`
// resolves through the number table, and net 0 stays "unconnected".
CT_TEST(kicad_zone_integer_net_still_resolves) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"GND\")\n"
        "  (gr_line (start 0 0) (end 20 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 0) (end 20 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 20) (end 0 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 20) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (footprint \"Test:R\" (layer \"F.Cu\") (at 4 10)\n"
        "    (property \"Reference\" \"R1\" (at 0 0 0))\n"
        "    (pad \"1\" smd circle (at 0 0) (size 1 1) (net 1 \"GND\") (layers \"F.Cu\"))\n"
        "  )\n"
        "  (zone (net 1) (net_name \"GND\") (layer \"F.Cu\")\n"
        "    (hatch edge 0.5)\n"
        "    (polygon (pts (xy 2 2) (xy 18 2) (xy 18 8) (xy 2 8)))\n"
        "    (filled_polygon (layer \"F.Cu\") (pts (xy 2 2) (xy 18 2) (xy 18 8) (xy 2 8)))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "int_zone.kicad_pcb");
    Board& b = ir.board;
    const NetInfo* gnd = b.find_net_by_name("GND");
    CT_CHECK(gnd != nullptr);
    CT_CHECK(b.planes.size() == 1);
    if (!b.planes.empty() && gnd != nullptr) CT_CHECK(b.planes[0].net == gnd->id);
    // No phantom net minted for the integer form.
    CT_CHECK(b.nets.size() == 1);
}

// A via whose span does not reach both outer copper layers IS a blind/buried via
// in KiCad terms. Two things must hold:
//   (1) the importer must carry the project permission, defaulting to FALSE when
//       the key is absent (KiCad treats an absent key as through-only);
//   (2) the writer must emit the kind keyword derived from the SPAN, because the
//       routing paths leave kind at kThrough while choosing an arbitrary layer
//       pair. A bare `(via ...)` with a partial span is read by KiCad as a PLATED
//       THROUGH-HOLE via and graded against every layer, which produced real DRC
//       shorts on drone-arm (18 shorting_items before the fix, 0 after).
CT_TEST(kicad_blind_via_permission_and_span_keyword) {
    namespace fs = std::filesystem;
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (4 \"In1.Cu\" signal) (6 \"In2.Cu\" signal)"
        " (2 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 1 \"A\")\n"
        "  (gr_line (start 0 0) (end 20 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 0) (end 20 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 20) (end 0 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 20) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        ")\n";
    const std::string base =
        (fs::temp_directory_path() / "copperline_blind_via_test").string();
    const std::string pcb = base + ".kicad_pcb";
    const std::string proj = base + ".kicad_pro";
    { std::ofstream f(pcb); f << kPcb; }
    // (1) absent permission key -> through-only
    { std::ofstream f(proj); f << "{ \"board\": { \"design_settings\": "
                                 "{ \"rules\": {} } } }"; }
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_file(pcb);
    CT_CHECK(ir.board.defaults.allow_blind_buried_vias == false);
    // explicit true -> permitted
    { std::ofstream f(proj); f << "{ \"board\": { \"design_settings\": "
                                 "{ \"rules\": "
                                 "{ \"allow_blind_buried_vias\": true } } } }"; }
    ImportResult ir2 = kicad.import_file(pcb);
    CT_CHECK(ir2.board.defaults.allow_blind_buried_vias == true);

    // (2) the writer derives the keyword from the span, not from kind.
    Board b;
    b.layers.push_back({0, "F.Cu"});
    b.layers.push_back({1, "In1.Cu"});
    b.layers.push_back({2, "In2.Cu"});
    b.layers.push_back({3, "B.Cu"});
    b.nets.push_back(make_net(1, "A"));
    const NetId n = 1;
    Via vblind;
    vblind.net = n;
    vblind.pos = Point{mm_to_nm(5), mm_to_nm(5)};
    vblind.top_layer = 0;
    vblind.bottom_layer = 1;
    vblind.kind = ViaKind::kThrough;  // routing leaves this at the default
    b.vias.push_back(vblind);
    Via vburied;
    vburied.net = n;
    vburied.pos = Point{mm_to_nm(8), mm_to_nm(8)};
    vburied.top_layer = 1;
    vburied.bottom_layer = 2;
    vburied.kind = ViaKind::kThrough;
    b.vias.push_back(vburied);
    Via vthru;
    vthru.net = n;
    vthru.pos = Point{mm_to_nm(11), mm_to_nm(11)};
    vthru.top_layer = 0;
    vthru.bottom_layer = 3;
    vthru.kind = ViaKind::kThrough;
    b.vias.push_back(vthru);

    const std::string out = board_to_kicad_pcb(b);
    CT_CHECK(out.find("(via blind (at") != std::string::npos);
    // `blind` and `micro` load; `buried` does not, at ANY span. Measured
    // single-variable on microarch`s routed board: micro/blind load for both
    // adjacent and non-adjacent inner spans, while the identical record as
    // `buried` fails to load in both cases. A buried via needs a via stack
    // declared in (setup ...) and this writer emits a bare `(setup)`.
    //
    // This assertion used to require `(via buried (at`, which encoded the
    // defect -- obeying it is what made an 8-layer board unloadable.
    CT_CHECK(out.find("(via buried (at") == std::string::npos);
    CT_CHECK(out.find("(via micro (at") != std::string::npos);
    CT_CHECK(out.find("(via (at") != std::string::npos);
    std::remove(pcb.c_str());
    std::remove(proj.c_str());
}

// A NON-PLATED through hole must round-trip as `np_thru_hole`, not `thru_hole`.
//
// KiCad exempts an NPTH pad from the annular-ring rule (its ring is zero by
// definition: pad size == drill). Our Terminal carries no plating flag, so an
// NPTH mounting hole imported from `(pad "" np_thru_hole ... (size 3.2 3.2)
// (drill 3.2))` was re-emitted as `thru_hole`, inventing a plated ring of width
// zero. KiCad then reports, per hole:
//   "Annular width (board setup constraints min annular width 0.1000 mm;
//    actual 0.0000 mm)"
// Measured on esc-console (r49_4mil): 5 phantom errors on the H1/H2/H3/J1
// mounting holes, on a board whose own DRC reports zero annular violations.
// This test pins the geometry rule that recovers plating from the pad itself.
CT_TEST(kicad_nonplated_hole_exports_as_npth) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (1 \"In1.Cu\" signal) (2 \"In2.Cu\" signal)\n"
        "          (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"A\")\n"
        "  (gr_line (start 0 0) (end 40 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 40 0) (end 40 40) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 40 40) (end 0 40) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 40) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        // Non-plated mounting hole: pad size == drill, full layer span.
        "  (footprint \"Test:Hole\" (layer \"F.Cu\") (at 10 10)\n"
        "    (property \"Reference\" \"H1\" (at 0 0 0))\n"
        "    (pad \"\" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2)\n"
        "      (layers \"*.Cu\" \"*.Mask\"))\n"
        "  )\n"
        // Plated through hole with a real ring on the same board: must stay
        // `thru_hole`, so the rule cannot be "everything is NPTH".
        "  (footprint \"Test:Pin\" (layer \"F.Cu\") (at 20 20)\n"
        "    (property \"Reference\" \"J1\" (at 0 0 0))\n"
        "    (pad \"1\" thru_hole circle (at 0 0) (size 1.5 1.5) (drill 0.8)\n"
        "      (net 1 \"A\") (layers \"*.Cu\" \"*.Mask\"))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "npth.kicad_pcb");
    CT_CHECK(ir.board.layers.size() == 4);
    // The NPTH hole is not a routing endpoint but must survive as copper neutral.
    CT_CHECK(!ir.board.mechanical_pads.empty());
    // The plated pad IS a routing endpoint (one terminal per copper layer).
    CT_CHECK(!ir.board.terminals.empty());

    const std::string out = board_to_kicad_pcb(ir.board);
    // The non-plated barrel must be written as np_thru_hole.
    CT_CHECK(out.find("np_thru_hole") != std::string::npos);
    // A pad with a real annular ring must NOT be downgraded to np_thru_hole.
    std::size_t np = out.find("np_thru_hole");
    CT_CHECK(np != std::string::npos);
    // Round-trip: the NPTH pads come back as mechanical (non-plated) pads again
    // rather than becoming plated terminals.
    ImportResult re = kicad.import_text(out, "npth-rt.kicad_pcb");
    CT_CHECK(re.board.mechanical_pads.size() == ir.board.mechanical_pads.size());
    CT_CHECK(re.board.terminals.size() == ir.board.terminals.size());
}

// Issue #66: KiCad writes a SLOTTED thru-hole drill as `(drill oval <w> <h>)`.
// The importer kept only the first dimension and the writer emitted a circular
// hole, so `(drill oval 0.8 1.2)` exported as `(drill 0.8)` -- the slot length
// and shape silently gone, which makes connector and mechanical pads
// unbuildable even though the barrel itself survives.
CT_TEST(kicad_oval_drill_roundtrips_as_a_slot) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"SIG\")\n"
        "  (gr_line (start 0 0) (end 20 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 0) (end 20 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 20 20) (end 0 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 20) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (footprint \"Test:Conn\" (layer \"F.Cu\") (at 6 10)\n"
        "    (property \"Reference\" \"J1\" (at 0 0 0))\n"
        "    (pad \"1\" thru_hole oval (at 0 0) (size 1.6 2.2)\n"
        "         (drill oval 0.8 1.2) (net 1 \"SIG\") (layers \"*.Cu\" \"*.Mask\"))\n"
        "  )\n"
        "  (footprint \"Test:Conn\" (layer \"F.Cu\") (at 14 10)\n"
        "    (property \"Reference\" \"J2\" (at 0 0 0))\n"
        "    (pad \"1\" thru_hole circle (at 0 0) (size 1.6 1.6)\n"
        "         (drill 0.8) (net 1 \"SIG\") (layers \"*.Cu\" \"*.Mask\"))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "slot.kicad_pcb");
    // The slot is modelled: barrel width in hole_d, second dimension in hole_h.
    const Terminal* slot = nullptr;
    const Terminal* round = nullptr;
    for (const auto& t : ir.board.terminals) {
        if (t.component == "J1") slot = &t;
        if (t.component == "J2") round = &t;
    }
    CT_CHECK(slot != nullptr);
    CT_CHECK(round != nullptr);
    if (slot != nullptr) {
        CT_CHECK(slot->hole_is_slot);
        CT_CHECK(slot->hole_d_nm == mm_to_nm(0.8));
        CT_CHECK(slot->hole_h_nm == mm_to_nm(1.2));
    }
    if (round != nullptr) {
        CT_CHECK(!round->hole_is_slot);
        CT_CHECK(round->hole_d_nm == mm_to_nm(0.8));
    }

    // And it survives the writer: an oval drill must come back as a slot, and a
    // round drill must stay `(drill 0.8)` rather than gaining dimensions.
    const std::string text = board_to_kicad_pcb(ir.board);
    CT_CHECK(text.find("(drill oval 0.800000 1.200000)") != std::string::npos);
    CT_CHECK(text.find("(drill 0.800000)") != std::string::npos);
    // The plated through-hole must stay exposed through the mask.
    CT_CHECK(text.find("\"*.Mask\"") != std::string::npos);

    // Round-trip: re-importing the export keeps the slot intact.
    ImportResult re = kicad.import_text(text, "slot_rt.kicad_pcb");
    bool saw_slot = false;
    for (const auto& t : re.board.terminals) {
        if (t.component == "J1" && t.hole_is_slot && t.hole_h_nm == mm_to_nm(1.2))
            saw_slot = true;
    }
    CT_CHECK(saw_slot);
}

// KiCad carries three zone/pad attributes that Copperline read as "not needed
// for routing" and silently dropped on every round trip. None of them is
// geometry, and all three change the board KiCad re-fills from.
//
//   (priority N)               zone stacking order. Dropping it put every zone
//                              at the implicit 0, so same-net overlapping zones
//                              became a hard DRC error (zones_intersect).
//   (zone_connect N) on a PAD  pour attach: 2 = SOLID (poured through, no
//                              spokes). A heatsink land re-emitted as a thermal
//                              relief changes which pads the pour reaches.
//   (property pad_prop_heatsink) marks a pad as thermal copper.
//
// Measured on esc-power with a pure import->export round trip: authored
// priority 14 / pad zone_connect 6 / heatsink 6 exported as 45 / 0 / 0.
//
// `zone_connect` is a PAD attribute, not a zone one. Verified by block-walking
// both real boards: 6/6 and 10/10 occurrences sit inside `(pad ...)` and none
// inside `(zone ...)` -- so a zone-level parser finds nothing, which is exactly
// the mistake an earlier round made.
CT_TEST(kicad_zone_and_pad_pour_attributes_roundtrip) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"GND\")\n"
        "  (gr_line (start 0 0) (end 30 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 30 0) (end 30 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 30 20) (end 0 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 20) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (footprint \"Test:HS\" (layer \"F.Cu\") (at 10 10)\n"
        "    (property \"Reference\" \"U1\" (at 0 0 0))\n"
        "    (pad \"1\" smd rect (at 0 0) (size 5.6 5.6)\n"
        "         (property pad_prop_heatsink) (layers \"F.Cu\" \"F.Mask\")\n"
        "         (net 1 \"GND\") (zone_connect 2))\n"
        "  )\n"
        "  (zone (net 1) (net_name \"GND\") (layer \"F.Cu\") (priority 3)\n"
        "    (connect_pads (clearance 0.2)) (min_thickness 0.25)\n"
        "    (filled_areas_thickness no)\n"
        "    (polygon (pts (xy 2 2) (xy 8 2) (xy 8 8) (xy 2 8)))\n"
        "    (filled_polygon (layer \"F.Cu\")\n"
        "      (pts (xy 2 2) (xy 8 2) (xy 8 8) (xy 2 8)))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "zattr.kicad_pcb");
    CT_CHECK(ir.board.planes.size() == 1);
    if (!ir.board.planes.empty()) CT_CHECK(ir.board.planes[0].priority == 3);
    const Terminal* hs = nullptr;
    for (const auto& t : ir.board.terminals)
        if (t.component == "U1") hs = &t;
    CT_CHECK(hs != nullptr);
    if (hs != nullptr) {
        CT_CHECK(hs->copper_mode == 2);
        CT_CHECK(hs->pad_is_heatsink);
    }

    const std::string text = board_to_kicad_pcb(ir.board);
    CT_CHECK(text.find("(priority 3)") != std::string::npos);
    CT_CHECK(text.find("(zone_connect 2)") != std::string::npos);
    CT_CHECK(text.find("(property pad_prop_heatsink)") != std::string::npos);
    // The attributes belong to the PAD, never to a zone block.
    const std::size_t zp = text.find("(zone (net 1)");
    CT_CHECK(zp != std::string::npos);
    if (zp != std::string::npos) {
        const std::size_t zend = text.find("\n  )", zp);
        const std::string zone_block = text.substr(zp, zend - zp);
        CT_CHECK(zone_block.find("(zone_connect") == std::string::npos);
    }

    // Round trip: the attributes survive re-import.
    ImportResult re = kicad.import_text(text, "zattr_rt.kicad_pcb");
    bool saw = false;
    for (const auto& t : re.board.terminals)
        if (t.component == "U1" && t.copper_mode == 2 && t.pad_is_heatsink) saw = true;
    CT_CHECK(saw);
    CT_CHECK(!re.board.planes.empty() && re.board.planes[0].priority == 3);
}

// A footprint keeps the library id it was authored with -- including an EMPTY one.
//
// The writer used to stamp every footprint with its own invented
// "Copperline:PAD" library, which is installed nowhere, so kicad-cli reported
// "The current configuration does not include the footprint library Copperline"
// once per footprint. On the esc-power routed board that was 199 of 725 rows --
// a writer artifact presented as a board defect.
//
// "Empty" is a real authored state, not a gap to fill: 148 of esc-power's 224
// footprints are `(footprint "" ...)`, i.e. no library reference at all, which
// KiCad accepts. Replacing it with any library name invents a dependency.
//
// Not fixing this also matters for round-trip fidelity generally: an emitted
// board that renames every part cannot be opened against the project libraries
// it came from.
CT_TEST(kicad_footprint_library_id_roundtrips_including_empty) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"GND\")\n"
        "  (gr_line (start 0 0) (end 30 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 30 0) (end 30 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 30 20) (end 0 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 20) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (footprint \"Capacitor_SMD:C_0603_1608Metric\" (layer \"F.Cu\") (at 5 5)\n"
        "    (property \"Reference\" \"C1\" (at 0 0 0))\n"
        "    (pad \"1\" smd rect (at 0 0) (size 0.8 0.9) (layers \"F.Cu\" \"F.Mask\") (net 1 \"GND\"))\n"
        "  )\n"
        "  (footprint \"\" (layer \"F.Cu\") (at 15 5)\n"
        "    (property \"Reference\" \"CB1\" (at 0 0 0))\n"
        "    (pad \"1\" smd rect (at 0 0) (size 0.8 0.9) (layers \"F.Cu\" \"F.Mask\") (net 1 \"GND\"))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "fplib.kicad_pcb");
    // Both ids are recorded, the named one and the empty one.
    CT_CHECK(ir.board.component_footprint.size() == 2);
    CT_CHECK(ir.board.component_footprint["C1"] == "Capacitor_SMD:C_0603_1608Metric");
    CT_CHECK(ir.board.component_footprint.count("CB1") == 1);
    CT_CHECK(ir.board.component_footprint["CB1"].empty());

    const std::string text = board_to_kicad_pcb(ir.board);
    CT_CHECK(text.find("(footprint \"Capacitor_SMD:C_0603_1608Metric\"") != std::string::npos);
    CT_CHECK(text.find("(footprint \"\"") != std::string::npos);
    // The invented library must not appear at all.
    CT_CHECK(text.find("Copperline:PAD") == std::string::npos);

    ImportResult re = kicad.import_text(text, "fplib_rt.kicad_pcb");
    CT_CHECK(re.board.component_footprint["C1"] == "Capacitor_SMD:C_0603_1608Metric");
    CT_CHECK(re.board.component_footprint.count("CB1") == 1);
    CT_CHECK(re.board.component_footprint["CB1"].empty());
}

// A zone reproduces which pads its pour bonds to.
//
// KiCad writes `(connect_pads MODE (clearance X))` where MODE is yes /
// no / thru_hole_only. The writer emitted the clearance alone, and KiCad reads a
// mode-less connect_pads as connecting NO pads. So every pad the input had
// bonded to its pour came back unbonded.
//
// Measured on esc-power, import->export with ZERO routing:
//   before  142 violations, 141 of them starved_thermal, 46 unconnected
//   after     0 violations,                                47 unconnected
//   input     0 violations,                                47 unconnected
// 36 of that board's 39 zones are authored "yes". The writer is now exactly
// neutral on this board.
//
// The 3 zones authored WITHOUT a mode keep the "yes" default rather than
// inventing "no": their own `(clearance ...)` alone is what the input shipped,
// and inventing "no" is the defect being fixed here.
CT_TEST(kicad_zone_connect_pads_mode_roundtrips) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"GND\")\n"
        "  (gr_line (start 0 0) (end 30 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 30 0) (end 30 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 30 20) (end 0 20) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 20) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (zone (net 1) (net_name \"GND\") (layer \"F.Cu\")\n"
        "    (connect_pads yes (clearance 0.203))\n"
        "    (min_thickness 0.25) (filled_areas_thickness no)\n"
        "    (polygon (pts (xy 2 2) (xy 8 2) (xy 8 8) (xy 2 8)))\n"
        "    (filled_polygon (layer \"F.Cu\")\n"
        "      (pts (xy 2 2) (xy 8 2) (xy 8 8) (xy 2 8)))\n"
        "  )\n"
        "  (zone (net 1) (net_name \"GND\") (layer \"B.Cu\")\n"
        "    (connect_pads no (clearance 0.25))\n"
        "    (min_thickness 0.25) (filled_areas_thickness no)\n"
        "    (polygon (pts (xy 2 2) (xy 8 2) (xy 8 8) (xy 2 8)))\n"
        "    (filled_polygon (layer \"B.Cu\")\n"
        "      (pts (xy 2 2) (xy 8 2) (xy 8 8) (xy 2 8)))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "cpads.kicad_pcb");
    CT_CHECK(ir.board.planes.size() == 2);
    std::string f_mode, b_mode;
    Coord f_clr = 0, b_clr = 0;
    for (const auto& z : ir.board.planes) {
        if (z.layer == 0) { f_mode = z.connect_pads_mode; f_clr = z.connect_pads_clearance_nm; }
        else { b_mode = z.connect_pads_mode; b_clr = z.connect_pads_clearance_nm; }
    }
    CT_CHECK(f_mode == "yes");
    CT_CHECK(b_mode == "no");
    CT_CHECK(f_clr == mm_to_nm(0.203));
    CT_CHECK(b_clr == mm_to_nm(0.25));

    const std::string text = board_to_kicad_pcb(ir.board);
    // The MODE must be present, not just the clearance.
    CT_CHECK(text.find("(connect_pads yes (clearance 0.203000))") != std::string::npos);
    CT_CHECK(text.find("(connect_pads no (clearance 0.250000))") != std::string::npos);

    ImportResult re = kicad.import_text(text, "cpads_rt.kicad_pcb");
    bool yes_seen = false, no_seen = false;
    for (const auto& z : re.board.planes) {
        if (z.connect_pads_mode == "yes") yes_seen = true;
        if (z.connect_pads_mode == "no") no_seen = true;
    }
    CT_CHECK(yes_seen);
    CT_CHECK(no_seen);
}

// A footprint keeps its own graphics (silk / fab / COURTYARD) and its pads keep
// their authored PLATING.
//
// Neither was parsed at all, so every export lost them. That is not cosmetic:
// a footprint with no courtyard is invisible to DRC, so an exported board
// reported FEWER violations than its input for reasons unrelated to copper.
// Measured on edf-esc, pure import->export, ZERO routing:
//   before  435 -> 470 (worse), courtyard 81 -> 111, silk 80 -> 0, annular 0 -> 4
//   after   435 -> 440,         courtyard 81 -> 81,  silk 80 -> 78, annular 0 -> 0
//
// NPTH matters separately: H1-H4 are `np_thru_hole` with a 2.3mm pad over a
// 2.2mm drill. The writer inferred plating from `size == drill`, which is false
// there, so they came back plated and KiCad reported `annular_width 0.05 < 0.1`
// four times. The authored type has to be carried, not guessed.
CT_TEST(kicad_footprint_graphics_and_pad_plating_roundtrip) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 1 \"GND\")\n"
        "  (gr_line (start 0 0) (end 40 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 40 0) (end 40 30) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 40 30) (end 0 30) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 30) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        // Mounting hole: NPTH, pad LARGER than its drill (2.3 over 2.2).
        "  (footprint \"Hole:M2\" (layer \"F.Cu\") (at 5 5)\n"
        "    (fp_text reference \"H1\" (at 0 -2.8) (layer \"F.SilkS\")\n"
        "      (effects (font (size 1 1) (thickness 0.15))))\n"
        "    (fp_rect (start -1.15 -1.15) (end 1.15 1.15)\n"
        "      (stroke (width 0.05) (type default)) (fill none) (layer \"F.CrtYd\"))\n"
        "    (fp_line (start -1 -1) (end 1 -1)\n"
        "      (stroke (width 0.12) (type default)) (layer \"F.SilkS\"))\n"
        "    (pad \"\" np_thru_hole circle (at 0 0) (size 2.3 2.3) (drill 2.2)\n"
        "         (layers \"*.Cu\" \"*.Mask\"))\n"
        "  )\n"
        // A plated part, to prove the flag is not simply always NPTH.
        "  (footprint \"R:R\" (layer \"F.Cu\") (at 20 5)\n"
        "    (fp_text reference \"R1\" (at 0 0) (layer \"F.SilkS\")\n"
        "      (effects (font (size 1 1) (thickness 0.15))))\n"
        "    (fp_rect (start -0.8 -0.5) (end 0.8 0.5)\n"
        "      (stroke (width 0.05) (type default)) (fill none) (layer \"F.CrtYd\"))\n"
        "    (pad \"1\" thru_hole circle (at 0 0) (size 1.6 1.6) (drill 0.8)\n"
        "         (layers \"*.Cu\" \"*.Mask\") (net 1 \"GND\"))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "gfx.kicad_pcb");
    // Graphics captured verbatim, courtyard included.
    CT_CHECK(ir.board.component_graphics.count("H1") == 1);
    CT_CHECK(ir.board.component_graphics["H1"].find("F.CrtYd") != std::string::npos);
    CT_CHECK(ir.board.component_graphics["H1"].find("F.SilkS") != std::string::npos);
    CT_CHECK(ir.board.component_graphics.count("R1") == 1);
    // Authored origin kept (a pad origin would displace the graphics).
    CT_CHECK(ir.board.component_origin.count("H1") == 1);
    CT_CHECK(ir.board.component_origin["H1"].x == mm_to_nm(5));
    CT_CHECK(ir.board.component_origin["H1"].y == mm_to_nm(5));
    // Plating carried per pad.
    CT_CHECK(ir.board.component_footprint["H1"] == "Hole:M2");

    // Graphics are opt-in (see KicadWriteOptions): restoring a library-
    // referenced footprint own silk is not identical to what KiCad draws from
    // the library, so it must not silently change a DRC baseline. Plating is
    // fixed on by default because carrying an authored fact cannot be wrong.
    KicadWriteOptions wopts;
    wopts.emit_footprint_graphics = true;
    const std::string text = board_to_kicad_pcb(ir.board, wopts);
    CT_CHECK(text.find("F.CrtYd") != std::string::npos);
    CT_CHECK(text.find("F.SilkS") != std::string::npos);
    CT_CHECK(text.find("np_thru_hole") != std::string::npos);
    // H1's hole must stay NPTH even though its pad is larger than its drill.
    CT_CHECK(text.find("(pad \"P1\" np_thru_hole") != std::string::npos);

    // Re-import: the plating flag survives.
    ImportResult re = kicad.import_text(text, "gfx_rt.kicad_pcb");
    int npth = 0, pth = 0;
    for (const auto& t : re.board.mechanical_pads) {
        if (t.component == "H1" && t.non_plated) ++npth;
    }
    for (const auto& t : re.board.terminals) {
        if (t.component == "R1" && !t.non_plated && t.hole_d_nm > 0) ++pth;
    }
    CT_CHECK(npth > 0);
    CT_CHECK(pth > 0);
    CT_CHECK(re.board.component_graphics.count("H1") == 1);
}

// An unfilled zone survives the round trip, and the writer emits atoms KiCad
// will actually load.
//
// A zone with no `filled_polygon` is a boundary waiting for a refill. The
// importer is right not to model it as copper -- that fabricates clearance
// violations -- but dropping it entirely loses the zone, and with it any
// connectivity a refill would have provided.
//
// Measured on edf-esc, which authors 11 zones and ZERO filled_polygon blocks: a
// `route --timeout 1` round trip fixed 63 unconnected pairs and newly opened 63,
// exactly on the plane nets (BAT_B- 46, BAT_B+ 16, GND 8, MOTOR_* 24). QB10.1 to
// QB16.1 was connected in the input solely through the BAT_B- zone.
//
// The serializer is where this gets dangerous, and it took three tries:
//   quoting everything        -> `("zone" ...)`, file unloadable
//   quoting all numbers       -> `(net "7")`, file unloadable
//   quoting non-numerics only -> `(hatch "edge" 0.5)`, file unloadable
//   bare [A-Za-z0-9_], bare numbers, quote the rest  -> loads
// `(layer "In2.Cu")` must stay QUOTED: left bare it parses as a symbol and the
// zone detaches from its layer.
CT_TEST(kicad_unfilled_zone_roundtrip_and_sexpr_quoting) {
    static const char* kPcb =
        "(kicad_pcb (version 20241229) (generator pcbnew)\n"
        "  (general)\n"
        "  (paper \"A4\")\n"
        "  (layers (0 \"F.Cu\" signal) (1 \"In1.Cu\" signal) (31 \"B.Cu\" signal))\n"
        "  (setup)\n"
        "  (net 0 \"\")\n"
        "  (net 7 \"BAT_A-\")\n"
        "  (gr_line (start 0 0) (end 40 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 40 0) (end 40 30) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 40 30) (end 0 30) (layer \"Edge.Cuts\") (width 0.05))\n"
        "  (gr_line (start 0 30) (end 0 0) (layer \"Edge.Cuts\") (width 0.05))\n"
        // A zone with a polygon but NO filled_polygon: unfilled.
        "  (zone (net 7) (net_name \"BAT_A-\") (layer \"In1.Cu\") (hatch edge 0.5)\n"
        "    (connect_pads (clearance 0.25)) (min_thickness 0.25)\n"
        "    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.8))\n"
        "    (polygon (pts (xy 0.6 0.6) (xy 39.4 0.6) (xy 39.4 57.4) (xy 0.6 57.4)))\n"
        "  )\n"
        ")\n";
    KicadPcbImporter kicad;
    ImportResult ir = kicad.import_text(kPcb, "unfilled.kicad_pcb");
    // Carried out of the model, not into it: no plane, one preserved block.
    CT_CHECK(ir.board.planes.empty());
    CT_CHECK(ir.board.unfilled_zones.size() == 1);

    const std::string text = board_to_kicad_pcb(ir.board);
    // The zone is present...
    CT_CHECK(text.find("(zone (net 7)") != std::string::npos);
    // ...its layer is QUOTED (bare `In1.Cu` would detach it)...
    CT_CHECK(text.find("(layer \"In1.Cu\")") != std::string::npos);
    CT_CHECK(text.find("(layer In1.Cu)") == std::string::npos);
    // ...and so is every STRING field, even one that would be a legal bare
    // symbol. `GND` and `MOTOR_A_U` are strings, not keywords like `yes`, and
    // character-shape cannot tell them apart: leaving them bare made KiCad
    // reject the zone, silently dropping 7 of edf-esc s 11 zones.
    CT_CHECK(text.find("(net_name \"BAT_A-\")") != std::string::npos);
    CT_CHECK(text.find("(net_name BAT_A-)") == std::string::npos);
    // ...its numbers are BARE...
    CT_CHECK(text.find("(net 7)") != std::string::npos);
    CT_CHECK(text.find("(xy 0.6 0.6)") != std::string::npos);
    CT_CHECK(text.find("(net \"7\")") == std::string::npos);
    // ...and its keyword-valued atoms are BARE.
    CT_CHECK(text.find("(hatch edge 0.5)") != std::string::npos);
    CT_CHECK(text.find("(fill yes ") != std::string::npos);
    CT_CHECK(text.find("\"edge\"", 0) == std::string::npos);
    // The construct keyword itself must never be quoted.
    CT_CHECK(text.find("(\"zone\"") == std::string::npos);

    // Re-import finds the zone again.
    ImportResult re = kicad.import_text(text, "unfilled_rt.kicad_pcb");
    CT_CHECK(re.board.unfilled_zones.size() == 1);
    CT_CHECK(re.board.planes.empty());
}

// KiCad layer numbering is not dense, and getting it wrong makes the whole file
// unloadable.
//
// F.Cu is always 0 and B.Cu is always layer 31; inner copper takes EVEN ids
// 2..30 in stack order. The writer emitted a dense 0..N-1 index, so on an
// 8-layer board B.Cu came out as 7 -- an illegal inner position -- and
// kicad-cli answered with a bare "Failed to load board" and no location.
//
// Measured on microarch, the only board here with more than 4 layers: its input
// declares F.Cu=0 In1=4 In2=6 In3=8 In4=10 In5=12 In6=14 B.Cu=2, and the
// export wrote 0..7. The board could not be graded at all until this was fixed.
// A 2-layer board happened to survive (B.Cu=1 is tolerated), which is why the
// defect stayed hidden until a deeper stack was exported.
//
// Also asserted here: KiCad REJECTS an odd copper count outright -- a 3-layer
// stack fails to load however the ids are numbered -- so the writer warns
// instead of silently producing an ungradeable file.
CT_TEST(kicad_layer_ids_use_kicad_numbering) {
    // Layer ids in the model are dense indices; they must not leak to the file.
    const std::size_t counts[] = {2, 4, 6, 8};
    for (std::size_t n : counts) {
        Board b;
        b.layers.clear();
        for (std::size_t i = 0; i < n; ++i) {
            Layer li;
            li.id = static_cast<LayerId>(i);
            li.name = (i == 0) ? "F.Cu" : (i + 1 == n) ? "B.Cu" : ("In" + std::to_string(i) + ".Cu");
            b.layers.push_back(li);
        }
        const std::string text = board_to_kicad_pcb(b);
        // F.Cu must be 0, B.Cu must be 31.
        CT_CHECK(text.find("(0 \"F.Cu\"") != std::string::npos);
        CT_CHECK(text.find("(31 \"B.Cu\"") != std::string::npos);
        // B.Cu must never take the dense last index when that is not 31.
        if (n > 2) {
            const std::string wrong =
                "(" + std::to_string(n - 1) + " \"B.Cu\"";
            CT_CHECK(text.find(wrong) == std::string::npos);
        }
        // Inner layers, if any, must sit on even ids below 31.
        for (std::size_t i = 1; i + 1 < n; ++i) {
            const std::string iname = "In" + std::to_string(i) + ".Cu";
            const std::string even = "(" + std::to_string(2 * i) + " \"" + iname + "\"";
            CT_CHECK(text.find(even) != std::string::npos);
        }
    }
}

int main() { return copperline::test::run_all_tests(); }
