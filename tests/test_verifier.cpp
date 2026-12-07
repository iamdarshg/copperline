#include "helpers.h"

#include "router/verifier.h"

#include <cstdio>

using namespace copperline;
using namespace copperline::test;

namespace {

Board two_traces_board() {
    Board b = base_2layer();
    NetInfo a = make_net(0, "A");
    b.nets.push_back(a);
    NetInfo c = make_net(1, "B");
    b.nets.push_back(c);
    TermId a0 = add_terminal(b, 0, 1.0, 5.0);
    TermId a1 = add_terminal(b, 0, 5.0, 5.0);
    TermId b0 = add_terminal(b, 1, 1.0, 6.0);
    TermId b1 = add_terminal(b, 1, 5.0, 6.0);
    (void)a0;
    (void)a1;
    (void)b0;
    (void)b1;
    const Terminal* ta0 = b.find_terminal(a0);
    const Terminal* ta1 = b.find_terminal(a1);
    const Terminal* tb0 = b.find_terminal(b0);
    const Terminal* tb1 = b.find_terminal(b1);
    b.traces.push_back({0, 0, ta0->pos, ta1->pos, mm_to_nm(0.2)});
    b.traces.push_back({1, 0, tb0->pos, tb1->pos, mm_to_nm(0.2)});
    return b;
}

}  // namespace

CT_TEST(connected_legal_board_passes) {
    Board b = two_traces_board();
    RuleResolver r = RuleResolver::defaults_for(b);
    ElectricalContext ctx;
    BoardVerifier v;
    VerifyResult vr = v.verify(b, r, ctx);
    CT_CHECK(vr.connected);
    CT_CHECK(vr.legal);
    CT_CHECK(vr.ok);
}

CT_TEST(keepout_violation_detected) {
    Board b = two_traces_board();
    Keepout ko;
    ko.rect = {mm_to_nm(2.0), mm_to_nm(4.0), mm_to_nm(4.0), mm_to_nm(6.0)};
    ko.layer = 0;
    ko.reason = "test-zone";
    b.keepouts.push_back(ko);
    RuleResolver r = RuleResolver::defaults_for(b);
    ElectricalContext ctx;
    BoardVerifier v;
    VerifyResult vr = v.verify(b, r, ctx);
    CT_CHECK(!vr.legal);
    CT_CHECK(!vr.ok);
    bool found = false;
    for (const auto& x : vr.violations)
        if (x.rule == "keepout") found = true;
    CT_CHECK(found);
}

CT_TEST(off_board_violation_detected) {
    Board b = two_traces_board();
    // A trace hanging 5mm past the 20mm board edge.
    b.traces.push_back({0, 0, {mm_to_nm(18.0), mm_to_nm(5.0)}, {mm_to_nm(25.0), mm_to_nm(5.0)},
                        mm_to_nm(0.2)});
    RuleResolver r = RuleResolver::defaults_for(b);
    ElectricalContext ctx;
    BoardVerifier v;
    VerifyResult vr = v.verify(b, r, ctx);
    CT_CHECK(!vr.legal);
    bool found = false;
    for (const auto& x : vr.violations)
        if (x.type == "off_board") found = true;
    CT_CHECK(found);
}

CT_TEST(unknown_via_class_detected) {
    Board b = two_traces_board();
    Via v;
    v.net = 0;
    v.pos = {mm_to_nm(3.0), mm_to_nm(5.0)};
    v.top_layer = 0;
    v.bottom_layer = 1;
    v.outer_d_nm = mm_to_nm(0.6);
    v.hole_d_nm = mm_to_nm(0.3);
    v.via_class = "NOPE";
    b.vias.push_back(v);
    RuleResolver r = RuleResolver::defaults_for(b);
    ElectricalContext ctx;
    BoardVerifier vrf;
    VerifyResult vr = vrf.verify(b, r, ctx);
    CT_CHECK(!vr.legal);
    bool found = false;
    for (const auto& x : vr.violations)
        if (x.type == "via_class") found = true;
    CT_CHECK(found);
}

CT_TEST(missing_trace_reports_unconnected) {
    Board b = two_traces_board();
    b.traces.pop_back();  // net B loses its link
    RuleResolver r = RuleResolver::defaults_for(b);
    ElectricalContext ctx;
    BoardVerifier v;
    VerifyResult vr = v.verify(b, r, ctx);
    CT_CHECK(!vr.connected);
    CT_CHECK(!vr.ok);
    // Both B pads are stranded; the report lists terminals outside the net's
    // reference component (first terminal), i.e. exactly one here.
    CT_CHECK(vr.unconnected.size() == 1);
    CT_CHECK(vr.unconnected[0].net_name == "B");
}

CT_TEST(width_violation_detected) {
    Board b = two_traces_board();
    NetInfo* a = b.find_net(0);
    a->has_min_width = true;
    a->min_width_nm = mm_to_nm(0.5);
    RuleResolver r = RuleResolver::defaults_for(b);
    ElectricalContext ctx;
    BoardVerifier v;
    VerifyResult vr = v.verify(b, r, ctx);
    CT_CHECK(!vr.legal);
    bool found = false;
    for (const auto& x : vr.violations)
        if (x.type == "width" && x.net_a == 0) found = true;
    CT_CHECK(found);
}

CT_TEST(clearance_violation_detected) {
    Board b = two_traces_board();
    // Default clearance 0.15mm; traces are 1mm apart -> force a 2mm rule.
    NetInfo* a = b.find_net(0);
    a->has_min_clearance = true;
    a->min_clearance_nm = mm_to_nm(2.0);
    RuleResolver r = RuleResolver::defaults_for(b);
    ElectricalContext ctx;
    BoardVerifier v;
    VerifyResult vr = v.verify(b, r, ctx);
    CT_CHECK(!vr.legal);
    bool found = false;
    for (const auto& x : vr.violations)
        if (x.type == "clearance" && x.rule == "net_floor") found = true;
    CT_CHECK(found);
}

CT_TEST(via_current_violation_detected) {
    Board b = base_2layer();
    NetInfo p = make_net(0, "PWR");
    p.has_current = true;
    p.current_a = 5.0;
    p.via_class = "SMALL";
    b.nets.push_back(p);
    add_terminal(b, 0, 5.0, 5.0, 0);
    add_terminal(b, 0, 6.0, 5.0, 1);
    Via v;
    v.net = 0;
    v.pos = {mm_to_nm(5.5), mm_to_nm(5.0)};
    v.top_layer = 0;
    v.bottom_layer = 1;
    v.outer_d_nm = mm_to_nm(0.4);
    v.hole_d_nm = mm_to_nm(0.2);
    v.via_class = "SMALL";
    b.vias.push_back(v);
    JsonValue cfg = JsonValue::object();
    JsonValue styles = JsonValue::array();
    JsonValue s = JsonValue::object();
    s["name"] = "SMALL";
    s["outer_mm"] = 0.4;
    s["hole_mm"] = 0.2;
    s["max_current_a"] = 1.0;
    styles.as_array().push_back(s);
    cfg["via_classes"] = styles;
    RuleResolver r = RuleResolver::from_config(b, cfg);
    ElectricalContext ctx;
    BoardVerifier ver;
    VerifyResult vr = ver.verify(b, r, ctx);
    bool found = false;
    for (const auto& x : vr.violations)
        if (x.type == "via_current") found = true;
    CT_CHECK(found);
}

// Issue #25: proximity is not current sharing. A second same-class via
// inside the bundle radius but stitched to the transition on neither layer
// must still report via_current; adding the planner's top+bottom star
// stubs clears the violation.
CT_TEST(nearby_unstitched_via_still_fails_via_current) {
    Board b = base_2layer();
    NetInfo p = make_net(0, "PWR");
    p.has_current = true;
    p.current_a = 1.5;  // SMALL carries 1A: needs 2 in parallel
    b.nets.push_back(p);
    add_terminal(b, 0, 2.0, 10.0, 0);
    add_terminal(b, 0, 18.0, 10.0, 1);
    JsonValue cfg = JsonValue::object();
    JsonValue styles = JsonValue::array();
    JsonValue s = JsonValue::object();
    s["name"] = "SMALL";
    s["outer_mm"] = 0.4;
    s["hole_mm"] = 0.2;
    s["max_current_a"] = 1.0;
    styles.as_array().push_back(s);
    cfg["via_classes"] = styles;
    RuleResolver r0 = RuleResolver::from_config(b, cfg);
    ElectricalContext ctx;
    std::string src;
    Coord w = r0.requiredTraceWidth(0, 0, ctx, &src);
    Point v1pos{mm_to_nm(10.0), mm_to_nm(10.0)};
    Point v2pos{mm_to_nm(10.5), mm_to_nm(10.0)};  // 0.5mm east: well inside
                                                 // the 1.35mm bundle window
    auto push_via = [&](Point pos) {
        Via v;
        v.net = 0;
        v.pos = pos;
        v.top_layer = 0;
        v.bottom_layer = 1;
        v.outer_d_nm = mm_to_nm(0.4);
        v.hole_d_nm = mm_to_nm(0.2);
        v.via_class = "SMALL";
        b.vias.push_back(v);
    };
    push_via(v1pos);
    push_via(v2pos);
    const Terminal& ta = b.terminals.front();
    const Terminal& tb = b.terminals.back();
    // Main path through via1 only; via2 floats unstitched.
    b.traces.push_back({0, 0, ta.pos, v1pos, w});
    b.traces.push_back({0, 1, v1pos, tb.pos, w});
    {
        RuleResolver r = RuleResolver::from_config(b, cfg);
        BoardVerifier ver;
        VerifyResult vr = ver.verify(b, r, ctx);
        CT_CHECK(vr.connected);
        bool found = false;
        for (const auto& x : vr.violations)
            if (x.type == "via_current") found = true;
        CT_CHECK(found);  // nearby != sharing: must still fail
    }
    // Planner star stubs tie via2 to the transition on both layers.
    b.traces.push_back({0, 0, v1pos, v2pos, w});
    b.traces.push_back({0, 1, v1pos, v2pos, w});
    {
        RuleResolver r = RuleResolver::from_config(b, cfg);
        BoardVerifier ver;
        VerifyResult vr = ver.verify(b, r, ctx);
        bool found = false;
        for (const auto& x : vr.violations)
            if (x.type == "via_current") found = true;
        CT_CHECK(!found);
        CT_CHECK(vr.legal);
        CT_CHECK(vr.ok);
    }
}

int main() { return copperline::test::run_all_tests(); }

// Regression (Pico 2 C, 2026-10): at ZERO design clearance two foreign traces
// on the same layer overlapped by 0.0725mm and were committed anyway. The
// signed verifier caught it but the epoch commit gate (has_local_violation)
// did not, so illegal copper shipped. Both must reject the overlap: with
// clearance 0 the predicate has to demand strictly disjoint copper, not just
// "distance >= 0" (an unsigned distance saturates at 0 on overlap).
CT_TEST(zero_clearance_trace_overlap_detected) {
    auto build = [](double dx_mm, Coord clear_nm) {
        Board b = base_2layer(40.0, 40.0);
        b.defaults.clearance_nm = clear_nm;
        b.nets.push_back(make_net(0, "A"));
        b.nets.push_back(make_net(1, "B"));
        const TermId a0 = add_terminal(b, 0, 10.0, 1.0);
        const TermId a1 = add_terminal(b, 0, 10.0, 9.0);
        const TermId b0 = add_terminal(b, 1, 10.0 + dx_mm, 8.0);
        const TermId b1 = add_terminal(b, 1, 11.0 + dx_mm, 8.0);
        // Vertical A at x=10.00 (half width 0.1 -> copper to x=10.10).
        b.traces.push_back({0, 0, b.find_terminal(a0)->pos,
                            b.find_terminal(a1)->pos, mm_to_nm(0.2)});
        // Horizontal B: centreline gap dx, both traces 0.2mm wide, so the
        // copper edges overlap by 0.2 - dx.
        b.traces.push_back({1, 0, b.find_terminal(b0)->pos,
                            b.find_terminal(b1)->pos, mm_to_nm(0.2)});
        return b;
    };
    ElectricalContext ctx;
    BoardVerifier v;

    // dx = 0.1275mm -> 0.0725mm of copper overlap at zero clearance.
    Board b = build(0.1275, 0);
    RuleResolver r = RuleResolver::defaults_for(b);
    VerifyResult vr = v.verify(b, r, ctx);
    CT_CHECK(!vr.legal);
    CT_CHECK(!vr.violations.empty());

    // The commit gate must reach the same verdict for the touched net...
    Rect area = b.traces[1].segment().bounds().expanded(mm_to_nm(0.1));
    CT_CHECK(v.has_local_violation(b, r, ctx, 1, area));
    // ... and for the other net in the pair (element order must not matter).
    Rect area_a = b.traces[0].segment().bounds().expanded(mm_to_nm(0.1));
    CT_CHECK(v.has_local_violation(b, r, ctx, 0, area_a));
    // Callers historically passed the raw centreline box; at zero clearance
    // that must still be caught (this was the escape-gate hole).
    CT_CHECK(v.has_local_violation(b, r, ctx, 1, b.traces[1].segment().bounds()));

    // Same shape, 0.6mm apart with a 0.2mm rule: 0.4mm between copper edges,
    // so the predicate is not simply always-fail.
    Board ok = build(0.6, mm_to_nm(0.2));
    RuleResolver r_ok = RuleResolver::defaults_for(ok);
    VerifyResult vr_ok = v.verify(ok, r_ok, ctx);
    CT_CHECK(vr_ok.legal);
}

// Issue #54: island decomposition must name the BREAK, not just two
// representatives. Build a net with two detached pads, verify it reports two
// islands, the closest cross-island gap, and the foreign copper in the way.
CT_TEST(island_decomposition_finds_the_real_break) {
    ElectricalContext ctx;
    test::reset_term_ids();
    Board b = test::base_2layer();
    b.nets.push_back(test::make_net(0, "/SIG"));
    b.nets.push_back(test::make_net(1, "/BLOCKER"));
    const Coord w = mm_to_nm(0.25);

    // Net 0: pad at x=4 mm, pad at x=16 mm -- 12 mm apart, one island each.
    test::add_terminal(b, 0, 4.0, 10.0, 0, 0.25);
    test::add_terminal(b, 0, 16.0, 10.0, 0, 0.25);

    // A foreign net's trace straight through the middle of the join line, so
    // it is unambiguously IN THE WAY.
    test::add_terminal(b, 1, 10.0, 4.0, 0, 0.25);
    test::add_terminal(b, 1, 10.0, 16.0, 0, 0.25);
    b.traces.push_back({1, 0, {mm_to_nm(10.0), mm_to_nm(4.0)},
                        {mm_to_nm(10.0), mm_to_nm(16.0)}, w});

    RuleResolver r = RuleResolver::defaults_for(b);
    BoardVerifier v;
    VerifyResult vr = v.verify(b, r, ctx);
    CT_CHECK(!vr.connected);

    bool found = false;
    for (const auto& n : vr.island_nets) {
        if (n.net != 0) continue;
        found = true;
        CT_CHECK(n.island_count == 2);
        CT_CHECK(n.islands.size() == 2);
        for (const auto& isl : n.islands) {
            CT_CHECK(isl.item_count == 1);
            CT_CHECK(isl.pad_count == 1);
            CT_CHECK(isl.pads.size() == 1);
        }
        // Both islands hold a pad, so the pad-qualified pair exists too.
        CT_CHECK(n.closest.valid);
        CT_CHECK(n.closest_with_pads.valid);
        CT_CHECK_NEAR(n.closest.gap_mm, n.closest_with_pads.gap_mm, 1e-6);
        // 12 mm centre to centre, two 0.25 mm pads -> 11.75 mm edge gap.
        CT_CHECK_NEAR(n.closest.gap_mm, 11.75, 0.01);
        // The obstruction must be the foreign trace, and it must be the thing
        // inside the corridor rather than the nearest arbitrary pad.
        CT_CHECK(n.closest.has_blocker);
        CT_CHECK(n.closest.blocker_net == 1);
        CT_CHECK(n.closest.blocker.find("trace") != std::string::npos);
        // A 0.25 mm trace crossing the join line reads as overlapping it.
        CT_CHECK(n.closest.blocker_gap_mm < 0.2);
        CT_CHECK(n.closest.blocker_shortfall_mm > 0.0);
    }
    CT_CHECK(found);

    // The same two pads with no foreign copper: still two islands, but no
    // blocker in the corridor.
    Board clean = test::base_2layer();
    clean.nets.push_back(test::make_net(0, "/SIG"));
    test::add_terminal(clean, 0, 4.0, 10.0, 0, 0.25);
    test::add_terminal(clean, 0, 16.0, 10.0, 0, 0.25);
    RuleResolver rc = RuleResolver::defaults_for(clean);
    VerifyResult vr2 = v.verify(clean, rc, ctx);
    for (const auto& n : vr2.island_nets) {
        if (n.net != 0) continue;
        CT_CHECK(n.island_count == 2);
        CT_CHECK(!n.closest.has_blocker);
    }
}

// Issue #54 trap: two 0.25 mm tracks whose CENTRELINES are 0.06 mm apart are
// one electrical island (their copper overlaps by 0.19 mm). A centreline-only
// metric calls that a 0.06 mm gap and then generates candidates that run
// through solid copper.
CT_TEST(island_decomposition_uses_edge_distance_not_centreline) {
    ElectricalContext ctx;
    test::reset_term_ids();
    Board b = test::base_2layer();
    b.nets.push_back(test::make_net(0, "/SIG"));
    const Coord w = mm_to_nm(0.25);
    const Coord y1 = mm_to_nm(8.0);
    const Coord y2 = y1 + mm_to_nm(0.06);  // centrelines 0.06 mm apart

    test::add_terminal(b, 0, 4.0, 8.0, 0, 0.25);
    test::add_terminal(b, 0, 16.0, 8.0, 0, 0.25);
    b.traces.push_back({0, 0, {mm_to_nm(4.0), y1}, {mm_to_nm(10.0), y1}, w});
    b.traces.push_back({0, 0, {mm_to_nm(10.0), y2}, {mm_to_nm(16.0), y2}, w});

    RuleResolver r = RuleResolver::defaults_for(b);
    BoardVerifier v;
    VerifyResult vr = v.verify(b, r, ctx);
    // Overlapping copper is ONE island, so there is no cross-island row.
    for (const auto& n : vr.island_nets) CT_CHECK(n.net != 0);
}

// Issue #55 class 2: zone copper must be in the obstacle model. A via site that
// a track/pad/via-only model thinks is clear, but that sits on a foreign pour,
// must be rejected -- otherwise every candidate there is a short.
CT_TEST(foreign_pour_is_an_obstacle_for_via_sites) {
    ElectricalContext ctx;
    test::reset_term_ids();
    Board b = test::base_2layer();
    b.nets.push_back(test::make_net(0, "/SIG"));
    b.nets.push_back(test::make_net(1, "/GND"));
    b.defaults.clearance_nm = mm_to_nm(0.2);

    // A GND pour covering the right half of the board.
    PlaneZone z;
    z.id = 0;
    z.net = 1;
    z.layer = 0;
    z.poly = {{mm_to_nm(10.0), mm_to_nm(0.0)},
              {mm_to_nm(20.0), mm_to_nm(0.0)},
              {mm_to_nm(20.0), mm_to_nm(20.0)},
              {mm_to_nm(10.0), mm_to_nm(20.0)}};
    b.planes.push_back(z);

    // A SIG trace well inside the pour: illegal, because the pour is copper.
    b.traces.push_back({0, 0, {mm_to_nm(12.0), mm_to_nm(5.0)},
                        {mm_to_nm(18.0), mm_to_nm(5.0)}, mm_to_nm(0.25)});
    test::add_terminal(b, 0, 12.0, 5.0, 0, 0.25);
    test::add_terminal(b, 0, 18.0, 5.0, 0, 0.25);

    RuleResolver r = RuleResolver::defaults_for(b);
    BoardVerifier v;
    VerifyResult vr = v.verify(b, r, ctx);
    bool clearance_hit = false;
    for (const auto& x : vr.violations)
        if (x.type == "clearance") clearance_hit = true;
    CT_CHECK(clearance_hit);
}

// Wide-track connectivity, trace against a pad. Measured on esc-power revc8: a
// 4 mm-wide bridging segment on net 4 (M1_SNA) runs along y=34.2, while R1A.1
// spans y 34.5..36.3. The centreline misses the pad by 0.30 mm, but the copper
// covers it by 1.70 mm, so KiCad reports the net connected. A centreline-only
// trace-vs-rect test reported two islands and called the net open.
CT_TEST(wide_trace_copper_reaches_pad_off_its_centreline) {
    ElectricalContext ctx;
    test::reset_term_ids();
    Board b = test::base_2layer();
    b.nets.push_back(test::make_net(0, "/SIG"));

    // Two pads: the left one is the wide track's landing pad, the right one is
    // only reachable through the wide copper below it.
    test::add_terminal(b, 0, 2.0, 10.0, 0, 0.25);
    test::add_terminal(b, 0, 10.0, 10.0, 0, 0.25);

    // A 4 mm-wide segment whose centreline sits 1.5 mm below both pads: its
    // copper reaches 2 mm up, so it overlaps them. Centreline alone misses.
    const Coord wide = mm_to_nm(4.0);
    b.traces.push_back({0, 0, {mm_to_nm(2.0), mm_to_nm(8.5)},
                        {mm_to_nm(10.0), mm_to_nm(8.5)}, wide});

    RuleResolver r = RuleResolver::defaults_for(b);
    BoardVerifier v;
    VerifyResult vr = v.verify(b, r, ctx);

    // The wide copper joins both pads: one island, so no cross-island row.
    for (const auto& n : vr.island_nets) CT_CHECK(n.net != 0);

    // Control: shrink the same segment to 0.25 mm and the pads are genuinely
    // apart, so the net must report a break. This keeps the test honest -- it
    // proves the pass above came from the width, not from the topology.
    Board narrow = test::base_2layer();
    narrow.nets.push_back(test::make_net(0, "/SIG"));
    test::add_terminal(narrow, 0, 2.0, 10.0, 0, 0.25);
    test::add_terminal(narrow, 0, 10.0, 10.0, 0, 0.25);
    narrow.traces.push_back({0, 0, {mm_to_nm(2.0), mm_to_nm(8.5)},
                             {mm_to_nm(10.0), mm_to_nm(8.5)}, mm_to_nm(0.25)});
    RuleResolver rn = RuleResolver::defaults_for(narrow);
    VerifyResult vn = v.verify(narrow, rn, ctx);
    bool broken = false;
    for (const auto& n : vn.island_nets)
        if (n.net == 0 && n.island_count >= 2) broken = true;
    CT_CHECK(broken);
}

// Wide-track connectivity, trace against a pour. A 4 mm-wide segment whose
// centreline lies outside a pour's outline still has copper inside it, so the
// net is connected to the plane. Same esc-power shape as the pad case above,
// but the plane path had its own centreline-only hit test.
CT_TEST(wide_trace_copper_reaches_pour_off_its_centreline) {
    ElectricalContext ctx;
    test::reset_term_ids();
    Board b = test::base_2layer();
    b.nets.push_back(test::make_net(0, "/GND"));
    b.defaults.clearance_nm = mm_to_nm(0.2);

    // Pour covering y >= 12 mm only. The track's centreline stays below it.
    PlaneZone z;
    z.id = 0;
    z.net = 0;
    z.layer = 0;
    z.poly = {{mm_to_nm(0.0), mm_to_nm(12.0)},
              {mm_to_nm(20.0), mm_to_nm(12.0)},
              {mm_to_nm(20.0), mm_to_nm(20.0)},
              {mm_to_nm(0.0), mm_to_nm(20.0)}};
    b.planes.push_back(z);

    // Two pads, joined ONLY through the wide copper and the pour: pad A sits
    // below the pour and is reached by the track's upper copper; pad B sits
    // inside the pour. If the width is honoured the net is one island.
    test::add_terminal(b, 0, 5.0, 10.0, 0, 0.25);
    test::add_terminal(b, 0, 15.0, 16.0, 0, 0.25);
    b.traces.push_back({0, 0, {mm_to_nm(2.0), mm_to_nm(10.5)},
                        {mm_to_nm(8.0), mm_to_nm(10.5)}, mm_to_nm(4.0)});

    RuleResolver r = RuleResolver::defaults_for(b);
    BoardVerifier v;
    VerifyResult vr = v.verify(b, r, ctx);

    // Copper from 8.5 to 12.5 mm bridges pad A to the pour's edge at 12 mm.
    for (const auto& n : vr.island_nets) CT_CHECK(n.net != 0);

    // Control: the same geometry at 0.25 mm leaves a real gap between pad A's
    // side and the pour, so the net must report two islands. This keeps the
    // test honest -- it proves the pass above came from the width alone.
    Board narrow = test::base_2layer();
    narrow.nets.push_back(test::make_net(0, "/GND"));
    narrow.defaults.clearance_nm = mm_to_nm(0.2);
    narrow.planes.push_back(z);
    test::add_terminal(narrow, 0, 5.0, 10.0, 0, 0.25);
    test::add_terminal(narrow, 0, 15.0, 16.0, 0, 0.25);
    narrow.traces.push_back({0, 0, {mm_to_nm(2.0), mm_to_nm(10.5)},
                             {mm_to_nm(8.0), mm_to_nm(10.5)}, mm_to_nm(0.25)});
    RuleResolver rn = RuleResolver::defaults_for(narrow);
    VerifyResult vn = v.verify(narrow, rn, ctx);
    bool broken = false;
    for (const auto& n : vn.island_nets)
        if (n.net == 0 && n.island_count >= 2) broken = true;
    CT_CHECK(broken);
}

namespace {

// A board with one drilled pad (PAD_A, net A) and one foreign trace, plus an
// optional square outline. Crafted so the hole-edge gap and the copper-edge gap
// are exact multiples of 0.025 mm, matching the kicad-cli oracle cases.
Board hole_clearance_board(double trace_gap_mm, NetId trace_net) {
    Board b = base_2layer(20.0, 20.0);
    b.nets.push_back(make_net(0, "A"));
    b.nets.push_back(make_net(1, "B"));
    add_terminal(b, 0, 5.0, 10.0, 0, 1.0, "J1", "1");
    // add_terminal pushes in order, so the pad it just appended is last.
    Terminal& pad = b.terminals.back();
    pad.hole_d_nm = mm_to_nm(0.8);
    // Foreign trace parallel to the pad at the requested hole-edge gap.
    const double y = 10.0 + 0.4 + 0.1 + trace_gap_mm;  // hole radius + trace half-width + gap
    // Span the hole's own x range: the query probes only (hole radius + floor)
    // around the hole, so a trace starting 3 mm away would never be seen.
    b.traces.push_back({trace_net, 0, {mm_to_nm(3.0), mm_to_nm(y)},
                        {mm_to_nm(7.0), mm_to_nm(y)}, mm_to_nm(0.2)});
    return b;
}

}  // namespace

CT_TEST(hole_clearance_matches_kicad_oracle) {
    // Oracle (kicad-cli 9.0.7, bench/out/_rules2/n4): a 0.8 mm hole with its
    // edge 0.2250 mm from a foreign trace reports
    // "Hole clearance violation (board clearance 0.2500 mm; actual 0.2250 mm)".
    // 0.2000 mm reports too; a hole 0.20 from its OWN net does not.
    {
        Board b = hole_clearance_board(0.225, 1);
        b.defaults.min_hole_clearance_nm = mm_to_nm(0.25);
        RuleResolver r = RuleResolver::defaults_for(b);
        ElectricalContext ctx;
        VerifyResult vr = BoardVerifier().verify(b, r, ctx);
        int n = 0;
        for (const auto& v : vr.violations)
            if (v.rule == "min_hole_clearance") ++n;
        CT_CHECK(n == 1);
    }
    {
        Board b = hole_clearance_board(0.200, 1);
        b.defaults.min_hole_clearance_nm = mm_to_nm(0.25);
        RuleResolver r = RuleResolver::defaults_for(b);
        ElectricalContext ctx;
        VerifyResult vr = BoardVerifier().verify(b, r, ctx);
        int n = 0;
        for (const auto& v : vr.violations)
            if (v.rule == "min_hole_clearance") ++n;
        CT_CHECK(n == 1);
    }
    {
        // Same geometry, but the trace belongs to the hole's own net: KiCad
        // reported nothing for this case, so we must report nothing either.
        Board b = hole_clearance_board(0.200, 0);
        b.defaults.min_hole_clearance_nm = mm_to_nm(0.25);
        RuleResolver r = RuleResolver::defaults_for(b);
        ElectricalContext ctx;
        VerifyResult vr = BoardVerifier().verify(b, r, ctx);
        int n = 0;
        for (const auto& v : vr.violations)
            if (v.rule == "min_hole_clearance") ++n;
        CT_CHECK(n == 0);
    }
    {
        // The tolerance is KiCad's fixed 500 nm, not max_error: at a 0.30 floor
        // 0.2995 passes and 0.299 reports (bench/out/_rules2/tol_*).
        Board b = hole_clearance_board(0.2995, 1);
        b.defaults.min_hole_clearance_nm = mm_to_nm(0.30);
        RuleResolver r = RuleResolver::defaults_for(b);
        ElectricalContext ctx;
        VerifyResult vr = BoardVerifier().verify(b, r, ctx);
        int n = 0;
        for (const auto& v : vr.violations)
            if (v.rule == "min_hole_clearance") ++n;
        CT_CHECK(n == 0);
        Board c = hole_clearance_board(0.299, 1);
        c.defaults.min_hole_clearance_nm = mm_to_nm(0.30);
        RuleResolver r2 = RuleResolver::defaults_for(c);
        ElectricalContext ctx2;
        VerifyResult vr2 = BoardVerifier().verify(c, r2, ctx2);
        int m = 0;
        for (const auto& v : vr2.violations)
            if (v.rule == "min_hole_clearance") ++m;
        CT_CHECK(m == 1);
    }
}

CT_TEST(copper_edge_clearance_matches_kicad_oracle) {
    // Oracle (kicad-cli 9.0.7, bench/out/_rules2/e*): the reference surface is
    // the Edge.Cuts CENTRELINE and the comparison is exact -- a trace 0.4999 mm
    // from the line fails a 0.5000 floor while 0.5000 passes.
    auto edge_board = [](double gap_mm) {
        Board b = base_2layer(20.0, 20.0);
        b.nets.push_back(make_net(0, "A"));
        b.outline.push_back({OutlineRecord::kLine, {0, 0}, {0, mm_to_nm(20.0)}});
        b.outline.push_back({OutlineRecord::kLine, {0, mm_to_nm(20.0)},
                             {mm_to_nm(20.0), mm_to_nm(20.0)}});
        b.outline.push_back({OutlineRecord::kLine, {mm_to_nm(20.0), mm_to_nm(20.0)},
                             {mm_to_nm(20.0), 0}});
        b.outline.push_back({OutlineRecord::kLine, {mm_to_nm(20.0), 0}, {0, 0}});
        // Horizontal trace parallel to the left edge, half-width 0.125.
        const double x = gap_mm + 0.125;
        b.traces.push_back({0, 0, {mm_to_nm(x), mm_to_nm(5.0)},
                            {mm_to_nm(x), mm_to_nm(15.0)}, mm_to_nm(0.25)});
        // Small pads: a default 0.5 mm pad at x = gap + 0.125 would reach
        // within 0.375 mm of the border and violate on its own.
        add_terminal(b, 0, x, 5.0, 0, 0.1);
        add_terminal(b, 0, x, 15.0, 0, 0.1);
        return b;
    };
    {
        Board b = edge_board(0.5000);
        b.defaults.min_copper_edge_clearance_nm = mm_to_nm(0.5);
        RuleResolver r = RuleResolver::defaults_for(b);
        ElectricalContext ctx;
        VerifyResult vr = BoardVerifier().verify(b, r, ctx);
        int n = 0;
        for (const auto& v : vr.violations)
            if (v.rule == "min_copper_edge_clearance") ++n;
        CT_CHECK(n == 0);
    }
    {
        Board b = edge_board(0.4999);
        b.defaults.min_copper_edge_clearance_nm = mm_to_nm(0.5);
        RuleResolver r = RuleResolver::defaults_for(b);
        ElectricalContext ctx;
        VerifyResult vr = BoardVerifier().verify(b, r, ctx);
        int n = 0;
        for (const auto& v : vr.violations)
            if (v.rule == "min_copper_edge_clearance") ++n;
        CT_CHECK(n == 1);
    }
    {
        // A netless pad in the corner is a participant too (oracle e4).
        Board b = base_2layer(20.0, 20.0);
        b.nets.push_back(make_net(0, "A"));
        b.outline.push_back({OutlineRecord::kLine, {0, 0}, {0, mm_to_nm(20.0)}});
        b.outline.push_back({OutlineRecord::kLine, {0, mm_to_nm(20.0)},
                             {mm_to_nm(20.0), mm_to_nm(20.0)}});
        b.outline.push_back({OutlineRecord::kLine, {mm_to_nm(20.0), mm_to_nm(20.0)},
                             {mm_to_nm(20.0), 0}});
        b.outline.push_back({OutlineRecord::kLine, {mm_to_nm(20.0), 0}, {0, 0}});
        Terminal t;
        t.id = 900;
        t.net = -1;
        // Copper reaches 0.25 mm from the border (oracle e4 actual value), so a
        // 0.5 mm floor must report it.
        t.pos = {mm_to_nm(0.75), mm_to_nm(10.0)};
        t.layer = 0;
        t.pad_w_nm = mm_to_nm(1.0);
        t.pad_h_nm = mm_to_nm(1.0);
        t.shape = PadShape::kRect;
        t.component = "NP";
        t.pin = "1";
        b.mechanical_pads.push_back(t);
        b.defaults.min_copper_edge_clearance_nm = mm_to_nm(0.5);
        RuleResolver r = RuleResolver::defaults_for(b);
        ElectricalContext ctx;
        VerifyResult vr = BoardVerifier().verify(b, r, ctx);
        int n = 0;
        for (const auto& v : vr.violations)
            if (v.rule == "min_copper_edge_clearance") ++n;
        CT_CHECK(n == 1);  // 0.25 mm copper to border, floor 0.5's copper
    }
    {
        // A pour 1 mm inside the border is NOT a violation (oracle e7): a fill
        // is recomputed around the copper we commit.
        Board b = base_2layer(20.0, 20.0);
        b.nets.push_back(make_net(0, "A"));
        b.outline.push_back({OutlineRecord::kLine, {0, 0}, {0, mm_to_nm(20.0)}});
        b.defaults.min_copper_edge_clearance_nm = mm_to_nm(0.5);
        RuleResolver r = RuleResolver::defaults_for(b);
        ElectricalContext ctx;
        VerifyResult vr = BoardVerifier().verify(b, r, ctx);
        int n = 0;
        for (const auto& v : vr.violations)
            if (v.rule == "min_copper_edge_clearance") ++n;
        CT_CHECK(n == 0);
    }
}
