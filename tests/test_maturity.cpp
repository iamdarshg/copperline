// Issue #14: board-maturity adaptive search budgets.
//
// Same board transitions to larger budgets as occupancy/stalls grow; easy
// boards stay cheap; late dense boards get larger K / finer hierarchy /
// deeper recovery within configured caps; the schedule is deterministic.
#include <string>

#include "helpers.h"
#include "router/engine.h"
#include "router/maturity.h"
#include "router/parallel.h"

using namespace copperline;
using namespace copperline::test;

namespace {

MaturityInput easy_input() {
    MaturityInput in;
    in.occupancy_frac = 0.01;
    in.hotspot_count = 0;
    in.hotspot_pressure = 0.0;
    in.mean_remaining_difficulty = 5.0;
    in.acceptance_rate = 1.0;
    in.stalled_epochs = 0;
    in.ripup_count = 0;
    in.recovery_generations = 0;
    in.fine_pitch_done_frac = 1.0;
    in.remaining_count = 8;
    in.total_tasks = 8;
    in.remaining_frac = 1.0;
    return in;
}

MaturityInput dense_input() {
    MaturityInput in;
    in.occupancy_frac = 0.50;
    in.hotspot_count = 8;
    in.hotspot_pressure = 40.0;
    in.mean_remaining_difficulty = 50.0;
    in.acceptance_rate = 0.0;
    in.stalled_epochs = 3;
    in.ripup_count = 7;
    in.recovery_generations = 2;
    in.fine_pitch_done_frac = 1.0;
    in.remaining_count = 6;
    in.total_tasks = 8;
    in.remaining_frac = 0.75;
    return in;
}

AStarConfig base_astar() {
    AStarConfig c;
    c.max_expansions = 200000;
    return c;
}

}  // namespace

CT_TEST(maturity_easy_board_stays_open_and_cheap) {
    MaturityThresholds th;
    BoardMaturityState st = update_maturity(easy_input(), th, nullptr, 0.10);
    CT_CHECK(st.phase == MaturityPhase::OPEN_BOARD);
    CT_CHECK(maturity_phase_name(st.phase) == "OPEN_BOARD");

    MaturityCaps caps;
    EffectiveSearchBudget b = effective_budget_for_phase(
        st, base_astar(), HierarchyConfig{}, caps, kRouterMemoryBudgetBytes,
        kPerCandidateBytes, 4, -1.0, 8);
    CT_CHECK(b.astar_max_expansions == 200000);
    CT_CHECK_NEAR(b.weight_factor, 1.0, 1e-12);
    CT_CHECK(b.route_k == 1);
    CT_CHECK_NEAR(b.reservation_strength, 1.0, 1e-12);
    // Issue #71: the legacy small-board width is 8 and the memory budget no
    // longer clamps it, because batch width is a selection LIST length rather
    // than an allocation. The per-candidate memory cost is charged against the
    // worker pool (memory_bounded_workers), not against the list.
    CT_CHECK(b.batch_width == 8);
    CT_CHECK_NEAR(b.history_growth, 1.0, 1e-12);
    CT_CHECK(b.ripup_breadth == 1);
    CT_CHECK(b.recovery_branches == 2);
    CT_CHECK(b.hier_window_attempts == HierarchyConfig{}.max_window_attempts);
    CT_CHECK(b.hier_max_coarse_expansions == 200000);
    CT_CHECK(b.threads_effective == 4);
    // Small boards keep coarse-to-fine guidance enabled.
    CT_CHECK(b.hier_enabled);
}

CT_TEST(maturity_board_scale_policy_is_latched_not_draining) {
    // The board-scale policy keys on a LATCHED run-level judgment, not on the
    // draining backlog: with board_scale=true guidance stays off and the graph
    // stays clamped even when remaining_count has drained to almost nothing.
    // Keying on remaining_count instead flipped both back on exactly as the
    // board densified (measured: 4 CPU-hours of re-enabled guidance on a
    // board-scale run, graph sizes back to 2048/64).
    MaturityThresholds th;
    BoardMaturityState st = update_maturity(easy_input(), th, nullptr, 0.10);
    MaturityCaps caps;
    auto budget = [&](int remaining, bool board_scale) {
        return effective_budget_for_phase(st, base_astar(), HierarchyConfig{}, caps,
                                          kRouterMemoryBudgetBytes, kPerCandidateBytes,
                                          16, -1.0, remaining, board_scale);
    };
    // Not board-scale: guidance on, phase graph, whatever the backlog.
    EffectiveSearchBudget n0 = budget(8, false);
    CT_CHECK(n0.hier_enabled);
    CT_CHECK(n0.graph_max_bases == 384);
    CT_CHECK(n0.graph_k_nearest == 16);
    EffectiveSearchBudget n1 = budget(4096, false);
    CT_CHECK(n1.hier_enabled);
    // Latched board-scale: guidance off + graph clamped at a huge backlog...
    EffectiveSearchBudget b0 = budget(4096, true);
    CT_CHECK(!b0.hier_enabled);
    CT_CHECK(b0.graph_max_bases == kBoardScaleGraphBases);
    CT_CHECK(b0.graph_k_nearest == kBoardScaleGraphK);
    // ...and STILL off/clamped after the backlog has drained to a handful.
    EffectiveSearchBudget b1 = budget(4, true);
    CT_CHECK(!b1.hier_enabled);                             // stays off
    CT_CHECK(b1.graph_max_bases == kBoardScaleGraphBases);  // stays clamped
    CT_CHECK(b1.graph_k_nearest == kBoardScaleGraphK);
    // Backlog-adaptive batch width is deliberately NOT latched: it still drains
    // with the remaining work.
    CT_CHECK(b1.batch_width <= b0.batch_width);
    // Escape hatch: the policy can be turned off (A-B testing / opt-out).
    MaturityCaps off;
    off.disable_board_scale_policy = true;
    EffectiveSearchBudget o = effective_budget_for_phase(
        st, base_astar(), HierarchyConfig{}, off, kRouterMemoryBudgetBytes,
        kPerCandidateBytes, 16, -1.0, 4, /*board_scale=*/true);
    CT_CHECK(o.hier_enabled);           // policy bypassed: guidance back on
    CT_CHECK(o.graph_max_bases == 384);  // phase graph, not the clamp
    CT_CHECK(o.graph_k_nearest == 16);
    // JSON surface carries both decisions for agents.
    JsonValue j = b1.to_json();
    CT_CHECK(j["hier_enabled"].as_bool() == false);
    CT_CHECK(j["graph_max_bases"].as_number() ==
             static_cast<double>(kBoardScaleGraphBases));
    CT_CHECK(j["graph_k_nearest"].as_number() == static_cast<double>(kBoardScaleGraphK));
}

CT_TEST(maturity_density_arm_clamps_graph_without_touching_guidance) {
    // A small dense HDI board carries a sub-2048 backlog, so the raw-count latch
    // never fired and the run escalated to CLOSURE 2048/64 -- spending its whole
    // budget in gb_edges_ms. Density is the signal that catches it. Measured on
    // the 42x42 mm 8-layer issue #64 board (4 threads, 400 MB, 600 s):
    // unclamped 2048/64 -> 59 connections with 496 s in edge construction;
    // clamped 192/8 -> 91 connections with 205 s.
    //
    // The arm gates the GRAPH CLAMP ONLY. Guidance keeps the raw-count key
    // because its "the coarse grid is congested too" argument was measured on
    // 2458-task boards, and route_k collapses on the raw count too (the density
    // measurement ran with the full portfolio). Pinning that separation is the
    // point of this test: the two policies must not silently merge.
    MaturityThresholds th;
    BoardMaturityState st = update_maturity(easy_input(), th, nullptr, 0.10);
    // route_k only differs from 1 in MID/DENSE, so the portfolio assertions need
    // a dense state; OPEN is 1 for every policy and would make them vacuous.
    BoardMaturityState dense = update_maturity(dense_input(), th, &st, 0.10);
    MaturityCaps caps;
    auto budget = [&](const BoardMaturityState& state, int remaining, bool count_scale,
                      bool dense_arm) {
        return effective_budget_for_phase(state, base_astar(), HierarchyConfig{}, caps,
                                          kRouterMemoryBudgetBytes, kPerCandidateBytes,
                                          16, -1.0, remaining, count_scale, dense_arm);
    };

    // Dense but under the count threshold: graph clamped, guidance untouched.
    EffectiveSearchBudget d = budget(dense, 4096, false, true);
    CT_CHECK(d.graph_max_bases == kBoardScaleGraphBases);
    CT_CHECK(d.graph_k_nearest == kBoardScaleGraphK);
    CT_CHECK(d.hier_enabled);  // NOT the count policy's business
    CT_CHECK(d.route_k > 1);   // portfolio preserved

    // The historical count latch still does both, exactly as before.
    EffectiveSearchBudget c = budget(dense, 4096, true, false);
    CT_CHECK(c.graph_max_bases == kBoardScaleGraphBases);
    CT_CHECK(!c.hier_enabled);
    CT_CHECK(c.route_k == 1);

    // Neither arm: the legacy phase schedule, unchanged.
    EffectiveSearchBudget n = budget(dense, 4096, false, false);
    CT_CHECK(n.graph_max_bases > kBoardScaleGraphBases);
    CT_CHECK(n.graph_k_nearest > kBoardScaleGraphK);
    CT_CHECK(n.hier_enabled);
    CT_CHECK(n.route_k > 1);
}

CT_TEST(maturity_board_scale_dense_classifier) {
    // Task density by connection backlog over board area, for the boards this
    // router is held to (tasks / mm^2):
    //   42x42 8-layer issue #64 packet 0.785 | 42x42 8-layer HDI 0.437
    //   101.6 SDR 0.036 | 105 devboard 0.025 | 140x100 drone 0.001
    // 0.2 separates them by >2x on the dense side and >5x on the sparse side.
    CT_CHECK(board_scale_dense(1384, 42.0 * 42.0));
    CT_CHECK(board_scale_dense(770, 42.0 * 42.0));
    CT_CHECK(!board_scale_dense(372, 101.6 * 101.6));
    CT_CHECK(!board_scale_dense(278, 105.0 * 105.0));
    CT_CHECK(!board_scale_dense(12, 140.0 * 100.0));
    // Degenerate geometry disables the arm rather than dividing by zero.
    CT_CHECK(!board_scale_dense(5000, 0.0));
    CT_CHECK(!board_scale_dense(5000, -1.0));
    CT_CHECK(!board_scale_dense(0, 42.0 * 42.0));
    // Right at the threshold counts as dense (>=).
    CT_CHECK(board_scale_dense(200, 1000.0));
    CT_CHECK(!board_scale_dense(199, 1000.0));
}

CT_TEST(maturity_graph_phase_escalation_and_caps_unaffected_by_scale) {
    // The board-scale clamp only ever lowers and never changes the underlying
    // phase escalation or the explicit agent caps. Not-board-scale runs (small
    // boards) are byte-for-byte the legacy schedule.
    MaturityThresholds th;
    BoardMaturityState open = update_maturity(easy_input(), th, nullptr, 0.10);
    BoardMaturityState dense = update_maturity(dense_input(), th, &open, 0.10);
    MaturityCaps caps;
    auto budget_for = [&](const BoardMaturityState& st, int remaining,
                          const MaturityCaps& c, bool board_scale) {
        return effective_budget_for_phase(st, base_astar(), HierarchyConfig{}, c,
                                          kRouterMemoryBudgetBytes, kPerCandidateBytes,
                                          16, -1.0, remaining, board_scale);
    };
    // Not board-scale: OPEN keeps the legacy floor; DENSE still escalates.
    EffectiveSearchBudget bo = budget_for(open, 500, caps, false);
    CT_CHECK(bo.graph_max_bases == 384);
    CT_CHECK(bo.graph_k_nearest == 16);
    EffectiveSearchBudget bd = budget_for(dense, 1024, caps, false);
    CT_CHECK(bd.graph_max_bases > bo.graph_max_bases);
    // k escalates through MID/DENSE but NOT at CLOSURE: the widest base set
    // already reaches every congestion feature at k=16 (measured: 2048 bases
    // solves 29/33 connections at k=16, k=24, k=32, k=40 and k=64 alike, at 99 s
    // versus 287 s), so paying k=64 there bought nothing and cost 2.9x.
    // k escalates monotonically with phase, up to and including CLOSURE's
    // kLastResortKNearest. This was briefly the other way round (Issue #38 tried
    // k=16 at CLOSURE on the strength of a pristine-board sweep) and cost 3
    // connected tasks end-to-end, so the escalation is now pinned here.
    CT_CHECK(bd.graph_k_nearest > bo.graph_k_nearest);
    CT_CHECK(bd.graph_k_nearest <= kLastResortKNearest);
    // Board-scale depends only on the latch, not on the phase: even a
    // phase-CLOSURE (uncapped) want is clamped.
    EffectiveSearchBudget co = budget_for(open, 100, caps, true);
    CT_CHECK(co.graph_max_bases == kBoardScaleGraphBases);
    CT_CHECK(co.graph_k_nearest == kBoardScaleGraphK);
    EffectiveSearchBudget cd = budget_for(dense, 100, caps, true);
    CT_CHECK(cd.graph_max_bases == kBoardScaleGraphBases);
    CT_CHECK(cd.graph_k_nearest == kBoardScaleGraphK);
    // Explicit caps are ceilings and still win, at board scale included.
    MaturityCaps tiny;
    tiny.max_graph_bases = 64;
    tiny.max_graph_k_nearest = 4;
    EffectiveSearchBudget bt_dense = budget_for(dense, 256, tiny, false);
    CT_CHECK(bt_dense.graph_max_bases == 64);
    CT_CHECK(bt_dense.graph_k_nearest == 4);
    EffectiveSearchBudget bt_scale = budget_for(dense, 4096, tiny, true);
    CT_CHECK(bt_scale.graph_max_bases == 64);  // cap wins at board scale too
    CT_CHECK(bt_scale.graph_k_nearest == 4);
}

CT_TEST(maturity_batch_width_scales_with_backlog_and_is_memory_bounded) {
    MaturityThresholds th;
    BoardMaturityState st = update_maturity(easy_input(), th, nullptr, 0.10);
    MaturityCaps caps;
    auto width_for = [&](int remaining, const MaturityCaps& c) {
        return effective_budget_for_phase(st, base_astar(), HierarchyConfig{}, c,
                                          kRouterMemoryBudgetBytes, kPerCandidateBytes,
                                          16, -1.0, remaining)
            .batch_width;
    };
    // Issue #71: batch width is a pure function of the live BACKLOG plus the
    // explicit cap. It is deliberately no longer bounded by the memory budget:
    // the width is the scheduler's selection LIST, and the per-candidate memory
    // cost is charged once, against the worker pool. Clamping the list by
    // kPerCandidateBytes double-charged that constant and, because width
    // divides the work per epoch, compounded into a large throughput loss
    // (measured on pico-radio at the 12-epoch gate: batch 4 -> 13/340
    // connected versus batch 21 -> 203/340, both at 4 workers).
    CT_CHECK(width_for(8, caps) == 8);
    CT_CHECK(width_for(32, caps) == 8);
    CT_CHECK(width_for(64, caps) == 8);
    CT_CHECK(width_for(128, caps) == 32);
    CT_CHECK(width_for(4096, caps) == 64);
    MaturityCaps capped;
    capped.max_batch_width = 12;
    // The explicit cap still wins over the phase want.
    CT_CHECK(width_for(4096, capped) == 12);
    // Regression guard: shrinking the budget must NOT shrink the width.
    const int width_full = width_for(4096, caps);
    const int width_tiny =
        effective_budget_for_phase(st, base_astar(), HierarchyConfig{}, caps,
                                   256ULL * 1024 * 1024, kPerCandidateBytes, 16,
                                   -1.0, 4096)
            .batch_width;
    CT_CHECK(width_tiny == width_full);
}

CT_TEST(maturity_same_board_escalates_with_occupancy_and_stalls) {
    MaturityThresholds th;
    MaturityCaps caps;
    BoardMaturityState open = update_maturity(easy_input(), th, nullptr, 0.10);
    BoardMaturityState dense = update_maturity(dense_input(), th, &open, 0.10);
    CT_CHECK(dense.phase == MaturityPhase::DENSE_ROUTE ||
             dense.phase == MaturityPhase::CLOSURE);

    EffectiveSearchBudget bo = effective_budget_for_phase(
        open, base_astar(), HierarchyConfig{}, caps, kRouterMemoryBudgetBytes,
        kPerCandidateBytes, 4, -1.0, 8);
    EffectiveSearchBudget bd = effective_budget_for_phase(
        dense, base_astar(), HierarchyConfig{}, caps, kRouterMemoryBudgetBytes,
        kPerCandidateBytes, 4, -1.0, 6);
    CT_CHECK(bd.astar_max_expansions >= 4 * bo.astar_max_expansions);
    CT_CHECK(bd.weight_factor > bo.weight_factor);
    CT_CHECK(bd.route_k > bo.route_k);
    CT_CHECK(bd.reservation_strength > bo.reservation_strength);
    CT_CHECK(bd.hier_max_coarse_expansions > bo.hier_max_coarse_expansions);
    CT_CHECK(bd.hier_window_attempts > bo.hier_window_attempts);
    CT_CHECK(bd.ripup_breadth > bo.ripup_breadth);
    CT_CHECK(bd.recovery_branches > bo.recovery_branches);
    CT_CHECK(bd.recovery_depth > bo.recovery_depth);
    CT_CHECK(bd.recovery_beam >= bo.recovery_beam);
    CT_CHECK(bd.history_growth > bo.history_growth);
}

CT_TEST(maturity_easy_board_never_pays_closure) {
    // Zero pressure, zero occupancy: draining the remaining queue may reach
    // MID_ROUTE on progress alone, but never dense/closure search cost.
    MaturityThresholds th;
    MaturityCaps caps;
    // Chained updates (with hysteresis): draining the queue may reach
    // MID_ROUTE on progress alone, but never dense/closure search cost.
    BoardMaturityState chained = update_maturity(easy_input(), th, nullptr, 0.10);
    for (int remaining = 7; remaining >= 0; --remaining) {
        MaturityInput in = easy_input();
        in.remaining_count = remaining;
        in.remaining_frac = remaining / 8.0;
        chained = update_maturity(in, th, &chained, 0.10);
        CT_CHECK(chained.phase == MaturityPhase::OPEN_BOARD ||
                 chained.phase == MaturityPhase::MID_ROUTE);
        EffectiveSearchBudget b = effective_budget_for_phase(
            chained, base_astar(), HierarchyConfig{}, caps,
            kRouterMemoryBudgetBytes, kPerCandidateBytes, 4, -1.0, remaining);
        CT_CHECK(b.astar_max_expansions <= 2 * 200000);
        CT_CHECK_NEAR(b.weight_factor, 1.0, 1e-12);
        CT_CHECK_NEAR(b.reservation_strength, 1.0, 1e-12);
    }
}

CT_TEST(maturity_late_dense_capped_within_agent_caps) {
    MaturityThresholds th;
    MaturityCaps caps;
    caps.max_astar_expansions = 300000;
    caps.max_route_k = 5;
    caps.max_recovery_branches = 3;
    caps.max_rip_breadth = 2;
    caps.max_recovery_depth = 6;
    caps.max_beam = 2;
    caps.max_hierarchy_window_attempts = 3;
    caps.max_weight_factor = 1.25;

    BoardMaturityState open = update_maturity(easy_input(), th, nullptr, 0.10);
    BoardMaturityState dense = update_maturity(dense_input(), th, &open, 0.10);
    EffectiveSearchBudget bo = effective_budget_for_phase(
        open, base_astar(), HierarchyConfig{}, caps, kRouterMemoryBudgetBytes,
        kPerCandidateBytes, 4, -1.0, 8);
    EffectiveSearchBudget bd = effective_budget_for_phase(
        dense, base_astar(), HierarchyConfig{}, caps, kRouterMemoryBudgetBytes,
        kPerCandidateBytes, 4, -1.0, 6);
    // Hard ceilings hold ...
    CT_CHECK(bd.astar_max_expansions <= 300000);
    CT_CHECK(bd.route_k <= 5);
    CT_CHECK(bd.recovery_branches <= 3);
    CT_CHECK(bd.ripup_breadth <= 2);
    CT_CHECK(bd.recovery_depth <= 6);
    CT_CHECK(bd.recovery_beam <= 2);
    CT_CHECK(bd.hier_window_attempts <= 3);
    CT_CHECK(bd.weight_factor <= 1.25 + 1e-12);
    // ... while dense still strictly outspends the cheap open schedule.
    CT_CHECK(bd.astar_max_expansions > bo.astar_max_expansions);
    CT_CHECK(bd.route_k > bo.route_k);
    CT_CHECK(bd.hier_window_attempts >= bo.hier_window_attempts);
    CT_CHECK(bd.hier_max_coarse_expansions > bo.hier_max_coarse_expansions);
    CT_CHECK(bd.recovery_branches > bo.recovery_branches);
    CT_CHECK(bd.ripup_breadth >= bo.ripup_breadth);
}

CT_TEST(maturity_schedule_is_deterministic) {
    MaturityThresholds th;
    MaturityCaps caps;
    BoardMaturityState a = update_maturity(dense_input(), th, nullptr, 0.10);
    BoardMaturityState b = update_maturity(dense_input(), th, nullptr, 0.10);
    CT_CHECK(maturity_phase_name(a.phase) == maturity_phase_name(b.phase));
    EffectiveSearchBudget ba = effective_budget_for_phase(
        a, base_astar(), HierarchyConfig{}, caps, kRouterMemoryBudgetBytes,
        kPerCandidateBytes, 4, 10.0, 6);
    EffectiveSearchBudget bb = effective_budget_for_phase(
        b, base_astar(), HierarchyConfig{}, caps, kRouterMemoryBudgetBytes,
        kPerCandidateBytes, 4, 10.0, 6);
    CT_CHECK(serialize_json(ba.to_json()) == serialize_json(bb.to_json()));
    CT_CHECK(serialize_json(a.to_json()) == serialize_json(b.to_json()));
    // Timeout share splits the remaining deadline deterministically.
    CT_CHECK_NEAR(ba.timeout_share_per_task_s, 10.0 / 6, 1e-9);

    // Worsening stalls walk the phases monotonically (escalation is fast).
    BoardMaturityState chained = update_maturity(easy_input(), th, nullptr, 0.10);
    int last_level = 0;
    for (int stall = 0; stall <= 6; ++stall) {
        MaturityInput in = easy_input();
        in.stalled_epochs = stall;
        chained = update_maturity(in, th, &chained, 0.10);
        int lvl = static_cast<int>(chained.phase);
        CT_CHECK(lvl >= last_level);
        last_level = lvl;
    }
    CT_CHECK(chained.phase == MaturityPhase::CLOSURE);
}

CT_TEST(maturity_hotspot_gates) {
    // Contested-cell counts (post score-floor) escalate on their own.
    MaturityThresholds th;
    MaturityInput d = easy_input();
    d.hotspot_count = th.dense_hotspots;
    d.hotspot_pressure = 25.0;
    CT_CHECK(classify_maturity_raw(d, th) == MaturityPhase::DENSE_ROUTE);
    MaturityInput c = easy_input();
    c.hotspot_count = th.closure_hotspots;
    c.hotspot_pressure = 40.0;
    CT_CHECK(classify_maturity_raw(c, th) == MaturityPhase::CLOSURE);
    // Below the MID count: no escalation from hotspots.
    MaturityInput q = easy_input();
    q.hotspot_count = th.mid_hotspots - 1;
    CT_CHECK(classify_maturity_raw(q, th) == MaturityPhase::OPEN_BOARD);
}

CT_TEST(maturity_difficulty_gate) {
    // Difficulty alone (no occupancy/stalls/hotspots) escalates once routing
    // is underway: a board whose remainders are all hard routes deserves
    // deeper search. A fresh untouched board stays cheap no matter the span.
    MaturityThresholds th;
    MaturityInput fresh = easy_input();
    fresh.mean_remaining_difficulty = th.dense_mean_difficulty + 10.0;
    CT_CHECK(classify_maturity_raw(fresh, th) == MaturityPhase::OPEN_BOARD);
    MaturityInput mid = easy_input();
    mid.mean_remaining_difficulty = th.mid_mean_difficulty + 5.0;
    mid.remaining_count = 4;
    mid.remaining_frac = 0.5;
    CT_CHECK(classify_maturity_raw(mid, th) == MaturityPhase::MID_ROUTE);
    MaturityInput dense = easy_input();
    dense.mean_remaining_difficulty = th.dense_mean_difficulty + 10.0;
    dense.remaining_count = 4;
    dense.remaining_frac = 0.5;
    CT_CHECK(classify_maturity_raw(dense, th) == MaturityPhase::DENSE_ROUTE);
    // Ordinary single-task difficulty (~30 for a 16mm span) never drives
    // dense search by itself: fresh it stays OPEN, half-drained it is MID
    // on progress alone (cheap headroom, identical ordering).
    MaturityInput ordinary_fresh = easy_input();
    ordinary_fresh.mean_remaining_difficulty = 30.0;
    CT_CHECK(classify_maturity_raw(ordinary_fresh, th) == MaturityPhase::OPEN_BOARD);
    MaturityInput ordinary = easy_input();
    ordinary.mean_remaining_difficulty = 30.0;
    ordinary.remaining_count = 4;
    ordinary.remaining_frac = 0.5;
    CT_CHECK(classify_maturity_raw(ordinary, th) == MaturityPhase::MID_ROUTE);
}

CT_TEST(maturity_deescalation_needs_measurable_improvement) {
    MaturityThresholds th;
    BoardMaturityState open = update_maturity(easy_input(), th, nullptr, 0.10);
    // Drive into DENSE_ROUTE via stalls (remaining stays 8).
    MaturityInput bad = easy_input();
    bad.stalled_epochs = 3;
    bad.hotspot_count = 7;
    BoardMaturityState dense = update_maturity(bad, th, &open, 0.10);
    CT_CHECK(dense.phase == MaturityPhase::DENSE_ROUTE ||
             dense.phase == MaturityPhase::CLOSURE);

    // Pressure gone but remaining barely moved (8 -> 8): hold the phase.
    MaturityInput mild = easy_input();
    mild.remaining_count = 8;
    mild.remaining_frac = 1.0;
    BoardMaturityState held = update_maturity(mild, th, &dense, 0.10);
    CT_CHECK(held.phase == dense.phase);

    // Measurable improvement (8 -> 2, a 75% drop): step down allowed.
    MaturityInput better = easy_input();
    better.remaining_count = 2;
    better.remaining_frac = 0.25;
    BoardMaturityState down = update_maturity(better, th, &dense, 0.10);
    CT_CHECK(static_cast<int>(down.phase) < static_cast<int>(dense.phase));
}

CT_TEST(maturity_occupancy_helper) {
    Board empty = base_2layer(20.0, 20.0);
    CT_CHECK_NEAR(copper_occupancy_frac(empty), 0.0, 1e-12);
    Board b = base_2layer(20.0, 20.0);
    TraceSeg t;
    t.net = 0;
    t.layer = 0;
    t.a = {0, 0};
    t.b = {mm_to_nm(20.0), 0};
    t.width_nm = mm_to_nm(0.2);
    b.traces.push_back(t);
    double occ = copper_occupancy_frac(b);
    CT_CHECK(occ > 0.0 && occ < 1.0);
    CT_CHECK_NEAR(occ, 0.2 * 20.0 / 400.0, 1e-9);
    // Deterministic across calls.
    CT_CHECK(copper_occupancy_frac(b) == occ);
}

CT_TEST(maturity_config_json_round_trip) {
    MaturityOptions opt;
    std::string err;
    CT_CHECK(apply_maturity_json(opt, parse_json(R"({"enabled": false})"), err));
    CT_CHECK(!opt.enabled);
    CT_CHECK(apply_maturity_json(
        opt, parse_json(R"({"enabled": true, "improvement_frac": 0.2,
                             "thresholds": {"dense_occupancy": 0.4},
                             "caps": {"max_route_k": 7, "max_weight_factor": 1.5}})"),
        err));
    CT_CHECK(opt.enabled);
    CT_CHECK_NEAR(opt.improvement_frac, 0.2, 1e-12);
    CT_CHECK_NEAR(opt.thresholds.dense_occupancy, 0.4, 1e-12);
    CT_CHECK(opt.caps.max_route_k == 7);
    CT_CHECK_NEAR(opt.caps.max_weight_factor, 1.5, 1e-12);
    // Unknown keys are ignored (forward compatibility).
    CT_CHECK(apply_maturity_json(opt, parse_json(R"({"future_knob": 3})"), err));
    // Out-of-range values are rejected, never silently clamped.
    CT_CHECK(!apply_maturity_json(opt, parse_json(R"({"improvement_frac": 5})"), err));
    CT_CHECK(!apply_maturity_json(opt, parse_json(R"({"caps": {"max_route_k": 0}})"), err));
    CT_CHECK(!apply_maturity_json(
        opt, parse_json(R"({"thresholds": {"mid_occupancy": 0.9, "dense_occupancy": 0.1}})"),
        err));
}

CT_TEST(maturity_engine_report_carries_phase_and_budget) {
    Board b = base_2layer(20.0, 20.0);
    NetInfo n0 = make_net(0, "A");
    n0.has_current = true;
    n0.current_a = 0.1;
    b.nets.push_back(n0);
    NetInfo n1 = make_net(1, "B");
    n1.has_current = true;
    n1.current_a = 0.1;
    b.nets.push_back(n1);
    add_terminal(b, 0, 2.0, 10.0);
    add_terminal(b, 0, 18.0, 10.0);
    add_terminal(b, 1, 2.0, 12.0);
    add_terminal(b, 1, 18.0, 12.0);

    auto run = [&]() {
        Board bb = b;
        RuleResolver r = RuleResolver::defaults_for(bb);
        EngineOptions opt;
        opt.threads = 1;
        RouterEngine eng(std::move(bb), std::move(r), opt);
        return eng.run();
    };
    RouteReport r1 = run();
    RouteReport r2 = run();
    CT_CHECK(r1.status == "COMPLETE");
    CT_CHECK(r1.has_budget);
    CT_CHECK(!r1.maturity_log.empty());
    // An easy open board starts (and stays) in cheap phases.
    CT_CHECK(r1.maturity_log.front().state.phase == MaturityPhase::OPEN_BOARD);
    for (const auto& e : r1.maturity_log) {
        CT_CHECK(e.state.phase == MaturityPhase::OPEN_BOARD ||
                 e.state.phase == MaturityPhase::MID_ROUTE);
    }
    // Epoch NDJSON/JSON carries phase, metrics and effective hyperparams.
    CT_CHECK(!r1.epochs.empty());
    for (const auto& e : r1.epochs) {
        CT_CHECK(!e.maturity_phase.empty());
        CT_CHECK(e.maturity.has("phase"));
        CT_CHECK(e.budget.has("astar_max_expansions"));
        CT_CHECK(e.budget.has("route_k"));
        CT_CHECK(e.budget.has("threads_effective"));
    }
    JsonValue rj = r1.to_json();
    CT_CHECK(rj.has("maturity_log"));
    CT_CHECK(rj.has("maturity"));
    CT_CHECK(rj.has("budget"));
    CT_CHECK(rj.find("maturity")->get_string("phase") == r1.maturity_log.back().state.to_json().get_string("phase"));
    // Deterministic schedule: same board, same phases and hash.
    CT_CHECK(r1.board_hash == r2.board_hash);
    CT_CHECK(r1.maturity_log.size() == r2.maturity_log.size());
    for (std::size_t i = 0; i < r1.maturity_log.size(); ++i) {
        CT_CHECK(maturity_phase_name(r1.maturity_log[i].state.phase) ==
                 maturity_phase_name(r2.maturity_log[i].state.phase));
        CT_CHECK(serialize_json(r1.maturity_log[i].budget.to_json()) ==
                 serialize_json(r2.maturity_log[i].budget.to_json()));
    }
}

CT_TEST(maturity_memory_budget_bounds_batch_k_beam) {
    MaturityThresholds th;
    BoardMaturityState dense = update_maturity(dense_input(), th, nullptr, 0.10);
    MaturityCaps caps;
    // Issue #71: batch width is NOT memory-bounded any more. It is the length
    // of the scheduler's selection LIST; the per-candidate memory cost is
    // charged once against the worker pool by memory_bounded_workers. It used
    // to be clamped to floor(budget / per_task_bytes) = 4 here, and because
    // batch width divides the work per epoch that turned into a catastrophic
    // throughput loss on real boards (pico-radio at the 12-epoch gate budget:
    // batch 4 -> 13/340 connected versus batch 21 -> 203/340).
    //
    // route_k and recovery_beam ARE genuine memory (each alternative
    // materializes its own corridor set), so a small budget still clamps them.
    EffectiveSearchBudget b = effective_budget_for_phase(
        dense, base_astar(), HierarchyConfig{}, caps,
        256ULL * 1024 * 1024, 64ULL * 1024 * 1024, 4, -1.0, 6);
    // Backlog-driven width for this 6-task input; the tiny budget must not
    // shrink it (this is the Issue #71 regression guard).
    CT_CHECK(b.batch_width == 8);
    CT_CHECK(b.route_k >= 1 && b.route_k <= 12);
    CT_CHECK(b.recovery_beam >= 1);
    CT_CHECK(b.threads_effective == 4);
    // Round-tripping the same inputs must be identical, and a budget 8x larger
    // must not change the width either -- the width is a function of the
    // backlog, not of the budget.
    EffectiveSearchBudget big = effective_budget_for_phase(
        dense, base_astar(), HierarchyConfig{}, caps,
        2048ULL * 1024 * 1024, 64ULL * 1024 * 1024, 4, -1.0, 6);
    CT_CHECK(big.batch_width == b.batch_width);
    // Explicit --threads-style resolution is honored (0 = auto handled by
    // resolve_worker_threads at the engine boundary).
    CT_CHECK(resolve_worker_threads(0) >= 1);
    CT_CHECK(resolve_worker_threads(3) == 3);
}

int main() { return copperline::test::run_all_tests(); }
