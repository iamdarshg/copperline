#include "router/engine.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <map>
#include <new>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>

#include "router/density.h"
#include "router/board_stats.h"
#include "router/escape.h"
#include "router/portfolio.h"
#include "router/route_tree.h"
#include "router/simplify.h"
#include "router/sparse_graph.h"
#include "router/verifier.h"
#include "router/via_bundle.h"

namespace copperline {

namespace {
// Debug aid (COPPERLINE_TRACE_PROVENANCE=1): every copper commit prints its
// stage and geometry, so a verifier violation on the final board can be traced
// back to the stage that wrote it. Off by default; no effect on routing.
bool trace_provenance_on() {
    static const bool on = std::getenv("COPPERLINE_TRACE_PROVENANCE") != nullptr;
    return on;
}
void prov_trace(const char* stage, const TraceSeg& s) {
    if (!trace_provenance_on()) return;
    std::fprintf(stderr,
                 "PROV %s net=%d L=%d (%.4f,%.4f)->(%.4f,%.4f) w=%.4f\n", stage,
                 static_cast<int>(s.net), static_cast<int>(s.layer),
                 nm_to_mm(s.a.x), nm_to_mm(s.a.y), nm_to_mm(s.b.x),
                 nm_to_mm(s.b.y), nm_to_mm(s.width_nm));
}
void prov_via(const char* stage, const Via& v) {
    if (!trace_provenance_on()) return;
    std::fprintf(stderr, "PROV %s VIA net=%d (%.4f,%.4f) d=%.4f span=%d..%d\n",
                 stage, static_cast<int>(v.net), nm_to_mm(v.pos.x),
                 nm_to_mm(v.pos.y), nm_to_mm(v.outer_d_nm),
                 static_cast<int>(v.top_layer), static_cast<int>(v.bottom_layer));
}
}  // namespace

JsonValue EscapeStageInfo::to_json() const {
    JsonValue r = JsonValue::object();
    r["pads_total"] = static_cast<double>(pads_total);
    r["pads_escaped"] = static_cast<double>(pads_escaped);
    r["pads_infeasible"] = static_cast<double>(pads_infeasible);
    r["pads_already_poured"] = static_cast<double>(pads_already_poured);
    r["pads_no_route"] = static_cast<double>(pads_no_route);
    r["fanout_pattern"] = fanout_pattern;
    r["fanout_dir"] = static_cast<double>(fanout_dir);
    r["fanout_filtered"] = static_cast<double>(fanout_filtered);
    // D5: shared array helpers (byte-identical numbers/strings).
    r["escaped_terminals"] = json_int_array(
        std::vector<int>(escaped_terminals.begin(), escaped_terminals.end()));
    r["unresolved_terminals"] = json_int_array(
        std::vector<int>(unresolved_terminals.begin(), unresolved_terminals.end()));
    r["unresolved_reasons"] = json_string_array(unresolved_reasons);
    r["timed_out"] = JsonValue(timed_out);
    r["blockers"] = json_string_array(blockers);
    return r;
}

JsonValue PlaneAccessInfo::to_json() const {
    JsonValue o = JsonValue::object();
    o["net"] = static_cast<double>(net);
    o["net_name"] = net_name;
    o["terminal"] = static_cast<double>(terminal);
    o["plane_id"] = static_cast<double>(plane_id);
    o["plane_layer"] = static_cast<double>(plane_layer);
    o["island"] = static_cast<double>(island);
    json_add_point_mm(o, "entry_x_mm", "entry_y_mm", nm_to_mm(entry.x),
                      nm_to_mm(entry.y));
    o["via_count"] = static_cast<double>(via_count);
    o["required_current_a"] = required_current_a;
    o["via_capacity_a"] = via_capacity_a;
    o["current_margin_a"] = current_margin_a;
    o["via_style"] = via_style;
    return o;
}

JsonValue RouteReport::to_json() const {
    JsonValue r = JsonValue::object();
    r["schema"] = "copperline/route-report/1";
    r["status"] = status;
    r["strategy"] = strategy;  // Phase 3 item 15: "" = built-in default
    r["result_category"] = result_category;
    r["connected_terminals"] = static_cast<double>(connected_terminals);
    r["total_terminals"] = static_cast<double>(total_terminals);
    r["remaining_terminals"] = static_cast<double>(total_terminals - connected_terminals);
    r["board_hash"] = board_hash;
    r["input_legal"] = input_legal;
    r["input_violation_count"] = static_cast<double>(input_violation_count);
    r["state_hash"] = state_hash.to_hex();
    JsonValue st = JsonValue::object();
    st["nets_total"] = static_cast<double>(stats.nets_total);
    st["nets_routed"] = static_cast<double>(stats.nets_routed);
    st["tasks_total"] = static_cast<double>(stats.tasks_total);
    st["tasks_routed"] = static_cast<double>(stats.tasks_routed);
    st["via_count"] = static_cast<double>(stats.via_count);
    st["length_mm"] = nm_to_mm(stats.length_nm);
    st["expansions"] = static_cast<double>(stats.expansions_total);
    st["time_ms"] = static_cast<double>(stats.time_ms);
    st["threads_requested"] = static_cast<double>(stats.threads_requested);
    st["threads_used"] = static_cast<double>(stats.threads_used);
    st["candidates_total"] = static_cast<double>(stats.candidates_total);
    st["candidates_accepted"] = static_cast<double>(stats.candidates_accepted);
    st["candidates_rejected"] = static_cast<double>(stats.candidates_rejected);
    {
        JsonValue rr = JsonValue::object();
        for (const auto& kv : stats.reject_reasons)
            rr[kv.first] = static_cast<double>(kv.second);
        st["reject_reasons"] = rr;
    }
    {
        JsonValue rs = JsonValue::array();
        for (const auto& s : stats.reject_reason_samples) rs.as_array().push_back(JsonValue(s));
        st["reject_reason_samples"] = rs;
    }
    st["epochs"] = static_cast<double>(stats.epochs_count);
    st["deferred_retries"] = static_cast<double>(stats.deferred_retries);
    // Issue #10: hierarchical-guidance aggregates.
    st["hierarchy_guided_tasks"] = static_cast<double>(stats.hierarchy_guided_tasks);
    st["hierarchy_fallback_tasks"] = static_cast<double>(stats.hierarchy_fallback_tasks);
    st["hierarchy_coarse_expansions"] =
        static_cast<double>(stats.hierarchy_coarse_expansions);
    r["stats"] = st;
    JsonValue ep = JsonValue::array();
    for (const auto& e : epochs) ep.as_array().push_back(e.to_json());
    r["epoch_log"] = ep;
    JsonValue hs = JsonValue::array();
    for (const auto& h : hotspots) {
        JsonValue o = JsonValue::object();
        o["x_mm"] = h.x_mm;
        o["y_mm"] = h.y_mm;
        o["present"] = h.present;
        o["history"] = h.history;
        hs.as_array().push_back(o);
    }
    r["congestion_hotspots"] = hs;
    JsonValue fails = JsonValue::array();
    // Reserve up front: without it the growing array deep-copies every
    // previously-built failure object on each reallocation, turning report
    // construction into O(N^2) JsonValue copies on failure-heavy boards.
    fails.as_array().reserve(failures.size());
    for (const auto& f : failures) {
        JsonValue o = JsonValue::object();
        o["net"] = static_cast<double>(f.net);
        o["net_name"] = f.net_name;
        o["terminal_a"] = static_cast<double>(f.a);
        o["terminal_b"] = static_cast<double>(f.b);
        o["reason"] = f.reason;
        o["expansions"] = static_cast<double>(f.expansions);
        o["required_width_mm"] = f.required_width_mm;
        o["width_source"] = f.width_source;
        o["width_model"] = f.width_model.empty() ? f.width_source : f.width_model;
        o["copper_weight_oz"] = f.copper_weight_oz;
        o["temp_rise_c"] = f.temp_rise_c;
        // Parallel-via diagnostics (issue #5).
        o["required_current_a"] = f.required_current_a;
        o["via_style"] = f.via_style;
        o["vias_required"] = static_cast<double>(f.vias_required);
        o["via_reason"] = f.via_reason;
        o["ripup_attempts"] = static_cast<double>(f.ripup_attempts);
        o["modes_attempted"] = json_string_array(f.modes_attempted);
        // Prompt 5 agent-stable attribution (stable IDs for iteration).
        o["src_component"] = f.src_component;
        o["src_pin"] = f.src_pin;
        o["dst_component"] = f.dst_component;
        o["dst_pin"] = f.dst_pin;
        o["centre_depth"] = static_cast<double>(f.centre_depth);
        o["pin_density_per_mm2"] = f.pin_density;
        o["candidate_count"] = static_cast<double>(f.candidate_count);
        o["best_partial"] = f.best_partial;
        o["category"] = f.category;
        o["attempted_layers"] = json_int_array(
            std::vector<int>(f.attempted_layers.begin(), f.attempted_layers.end()));
        o["attempted_via_classes"] = json_string_array(f.attempted_via_classes);
        // Issue #11: controlled-impedance accounting.
        o["has_impedance"] = f.has_impedance;
        if (f.has_impedance) {
            o["target_impedance_ohms"] = f.target_impedance_ohms;
            o["impedance_tolerance_pct"] = f.impedance_tolerance_pct;
            o["impedance_layer"] = static_cast<double>(f.impedance_layer);
            o["impedance_width_mm"] = f.impedance_width_mm;
            o["impedance_model"] = f.impedance_model;
            o["estimated_impedance_ohms"] = f.estimated_impedance_ohms;
            o["impedance_error_pct"] = f.impedance_error_pct;
            o["impedance_conflict"] = f.impedance_conflict;
            if (!f.impedance_detail.empty()) o["impedance_detail"] = f.impedance_detail;
        }
        if (f.has_frontier) o["frontier"] = f.frontier.to_json();
        // Issue #16: plane target attribution for power-access failures.
        o["has_plane_target"] = f.has_plane_target;
        if (f.has_plane_target) {
            o["plane_id"] = static_cast<double>(f.plane_id);
            o["plane_layer"] = static_cast<double>(f.plane_layer);
            o["plane_island"] = static_cast<double>(f.plane_island);
        }
        // Issue #12: pair-corridor attribution.
        o["is_pair_corridor"] = f.is_pair_corridor;
        if (f.is_pair_corridor) {
            o["pair_id"] = static_cast<double>(f.pair_id);
            o["pair_name"] = f.pair_name;
            o["pair_other_net"] = static_cast<double>(f.pair_other_net);
        }
        o["blockers"] = json_string_array(f.blockers);
        // Issue #10: hierarchical-guidance diagnostics for the last attempt.
        JsonValue hier = JsonValue::object();
        hier["levels_used_mm"] = json_double_array(f.hierarchy_levels_mm);
        hier["fallback"] = f.hierarchy_fallback;
        hier["fallback_reason"] = f.hierarchy_reason;
        hier["coarse_expansions"] = static_cast<double>(f.hierarchy_coarse_expansions);
        hier["window_attempts"] = static_cast<double>(f.hierarchy_window_attempts);
        hier["exact_expansions"] = static_cast<double>(f.expansions);
        o["hierarchy"] = hier;
        fails.as_array().push_back(o);
    }
    r["failures"] = fails;
    JsonValue pa = JsonValue::array();
    for (const auto& p : plane_access) pa.as_array().push_back(p.to_json());
    r["plane_access"] = pa;
    // Issue #11: per-net controlled-impedance report (selected layer/width,
    // model, target, estimate, tolerance error). Only nets with targets.
    JsonValue iz = JsonValue::array();
    for (const auto& z : impedance) iz.as_array().push_back(z.to_json());
    r["impedance"] = iz;
    // Issue #12: pair corridor + materialization report.
    JsonValue dp = JsonValue::array();
    for (const auto& p : diffpairs) dp.as_array().push_back(p.to_json());
    r["diffpairs"] = dp;
    // Issue #15: post-route length/skew tuning report.
    r["tuning"] = tuning.to_json();
    // Prompt 5: transactional cleanup optimizer report.
    r["optimizer"] = optimizer.to_json();
    r["recovery"] = recovery.to_json();
    r["escape"] = escape_stage.to_json();
    r["memory"] = memory_stage.to_json();  // Phase 3 item 16
    r["adjacent_memory"] = adjacent_memory_stage.to_json();  // Phase 3 item 17
    // Issue #14: maturity/budget schedule + final effective state. Agents
    // see every phase transition and the exact hyperparams consumed.
    {
        JsonValue ml = JsonValue::array();
        for (const auto& e : maturity_log) ml.as_array().push_back(e.to_json());
        r["maturity_log"] = ml;
        r["maturity"] = maturity.to_json();
        if (has_budget) r["budget"] = budget.to_json();
    }
    r["verification"] = verification.to_json();
    r["verifier_ok"] = verification.ok;
    r["verifier_connected"] = verification.connected;
    r["verifier_legal"] = verification.legal;
    r["result_category"] = result_category;
    r["state_hash"] = state_hash.to_hex();
    return r;
}

RouterEngine::RouterEngine(Board board, RuleResolver resolver, EngineOptions options)
    : board_(std::move(board)), resolver_(std::move(resolver)), options_(options) {
    // The resolver was necessarily bound to the caller's board object before
    // the move; rebind it to the owned (moved-in) board.
    resolver_.rebind(&board_);
}

namespace {

// How many DISTINCT physical pads a net lands on.
//
// A pad that exists on several copper layers is imported as one Terminal per
// layer, because the router needs a per-layer entry point for each. Counting
// those records instead of the pads they represent makes a single-pad net look
// multi-terminal, and a single-pad net has nothing to connect to.
//
// Measured on drone-v2: 46 of 134 "multi-terminal" nets are one pad duplicated
// across 4 layers (terminal_records=4, distinct_pads=1). Those 46 nets were
// treated as routable, the escape stage planned an exit fanout for each, and the
// result was 198 `track_dangling` DRC rows -- copper that starts at a pad, runs
// ~10 mm and dead-ends, connecting nothing. The input board has no segments at
// all, so every one of those rows was created here.
//
// Two-terminal-ness is a property of the PADS, not of the terminal records.
std::size_t distinct_pad_count(const Board& board, const NetInfo& net) {
    std::set<std::tuple<Coord, Coord, std::string, std::string>> pads;
    for (TermId tid : net.terminals) {
        const Terminal* t = board.find_terminal(tid);
        if (!t) continue;
        pads.emplace(t->pos.x, t->pos.y, t->component, t->pin);
    }
    return pads.size();
}
std::vector<std::string> attribute_blockers(const Board& board, const ConnectionTask& task,
                                            Coord width, const CandidateRoute* last) {
    std::vector<std::string> out;
    for (const auto& h : attribute_blockers_detailed(board, task, width, last))
        out.push_back(h.desc);
    return out;
}

// Issue #16: carry the plane target into failure records so agents see
// which plane/layer/island a failed power access belonged to.
void fill_plane_fields(RouteFailure& f, const ConnectionTask& task) {
    if (task.has_plane_target) {
        f.has_plane_target = true;
        f.plane_id = task.plane_id;
        f.plane_layer = task.plane_layer;
        f.plane_island = task.plane_island;
    }
}

// Issue #10: copy hierarchical-guidance diagnostics from the last attempt
// into the failure record (levels used, fallback status, coarse work).
void fill_hierarchy_fields(RouteFailure& f, const CandidateRoute* last) {
    if (!last) return;
    f.hierarchy_levels_mm = last->hierarchy.levels_used_mm;
    f.hierarchy_fallback = last->hierarchy.fallback;
    f.hierarchy_reason = last->hierarchy.fallback_reason;
    f.hierarchy_coarse_expansions = last->hierarchy.coarse_expansions;
    f.hierarchy_window_attempts = last->hierarchy.window_attempts;
}

// Issue #12: carry the pair identity into failure records.
void fill_pair_fields(RouteFailure& f, const ConnectionTask& task,
                      const Board& board) {
    if (task.is_pair_corridor) {
        f.is_pair_corridor = true;
        f.pair_id = task.pair_id;
        f.pair_other_net = task.pair_other_net;
        for (const auto& pr : board.diffpairs) {
            if (pr.id == task.pair_id) {
                f.pair_name = pr.name;
                break;
            }
        }
    }
}

}  // namespace

void apply_verifier_gate(RouteReport& report, const VerifyResult& vr) {
    report.verification = vr;
    if (vr.ok) return;
    // Hard legality failure always escalates: illegal copper must surface as
    // the hard-rule-violation status, never as COMPLETE/INCOMPLETE/BUDGET.
    if (!vr.legal) {
        if (report.status != "VIOLATION") {
            report.status = "VIOLATION";
    report.result_category = result_category(report.status);
    for (auto& f : report.failures) f.category = report.result_category;
        }
        // Ensure failures explain the violation even when bookkeeping was
        // COMPLETE (failures empty). One synthetic entry per violation keeps
        // per-net attribution for agents.
        if (report.failures.empty()) {
            for (const auto& v : vr.violations) {
                RouteFailure f;
                f.net = v.net_a;
                f.a = -1;
                f.b = -1;
                f.reason = "hard_violation:" + v.type;
                f.blockers.push_back(v.detail);
                report.failures.push_back(std::move(f));
            }
        }
        // Illegal boards are also disconnected in general; keep the terminal
        // count truthful when bookkeeping claimed full connectivity.
        if (!vr.unconnected.empty()) {
            int un = static_cast<int>(vr.unconnected.size());
            report.connected_terminals =
                std::max(0, report.total_terminals - un);
        }
        return;
    }
    // Connectivity-only failure: refuse COMPLETE (or empty-failure success).
    if (report.status == "COMPLETE" || report.failures.empty()) {
        report.status = "INCOMPLETE";
        report.result_category = result_category(report.status);
        if (report.failures.empty()) {
            for (const auto& u : vr.unconnected) {
                RouteFailure f;
                f.net = u.net;
                f.net_name = u.net_name;
                f.a = u.terminal;
                f.b = -1;
                f.reason = "verifier_unconnected";
                report.failures.push_back(std::move(f));
            }
        }
        int un = static_cast<int>(vr.unconnected.size());
        report.connected_terminals =
            std::max(0, report.total_terminals - un);
    }
}

RouteReport RouterEngine::run() {
    auto t0 = std::chrono::steady_clock::now();
    const std::chrono::steady_clock::time_point deadline =
        options_.timeout_s > 0
            ? t0 + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                       std::chrono::duration<double>(options_.timeout_s))
            : std::chrono::steady_clock::time_point::max();
    // Propagate the command deadline into every A* config derived from
    // options_.astar (greedy epochs, recovery modes, portfolios) so no single
    // long search can overrun --timeout.
    options_.astar.deadline = deadline;
    RouteReport report;
    report.strategy = options_.strategy;  // Phase 3 item 15
    report.total_terminals = static_cast<int>(board_.terminals.size());
    // ---- Apply the declarative strategy (Phase 3 item 15) ---------------
    // A strategy is a pass-policy layer over the existing stages: toggles
    // and budget scalars are folded into the engine options before any
    // stage reads them. Defaults (all true / 0 / 1.0) reproduce the built-in
    // behaviour bit-for-bit, so the strategy only changes what it names.
    if (!options_.strategy.empty()) {
        options_.enable_ripup = options_.strategy_recovery;
        options_.tuning.enabled = options_.strategy_tuning;
        options_.optimizer.enabled = options_.strategy_optimizer;
        if (options_.strategy_max_epochs > 0)
            options_.max_epochs = options_.strategy_max_epochs;
        if (options_.strategy_recovery_depth > 0)
            options_.recovery_depth = options_.strategy_recovery_depth;
        if (options_.strategy_recovery_beam > 0)
            options_.recovery_beam = options_.strategy_recovery_beam;
        if (options_.strategy_astar_scale != 1.0) {
            options_.astar.max_expansions = static_cast<std::int64_t>(
                options_.astar.max_expansions * options_.strategy_astar_scale);
        }
    }
    // ---- Lightweight stage timer (EngineOptions::time_stages) ----
    // One clock read per stage boundary only; accumulators stay zero-cost
    // when the flag is off (the final stderr line is the only output).
    auto stage_now = []() { return std::chrono::steady_clock::now(); };
    auto stage_ms = [](const std::chrono::steady_clock::time_point& a,
                       const std::chrono::steady_clock::time_point& b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };
    double ms_escape = 0, ms_taskgen = 0, ms_batch = 0, ms_workers = 0;
    double ms_arbiter = 0, ms_recovery = 0, ms_materialize = 0, ms_tuning = 0;
    double ms_attribution = 0, ms_verify = 0, ms_optimizer = 0, ms_hash = 0;
    // Arbiter sub-stages. `ms_arbiter` lumps four unrelated costs; on
    // drone-arm main it measured 291 s of a 838 s run, so each part
    // needs its own name before anything can be optimised honestly.
    double ms_arb_commit = 0, ms_arb_gate = 0, ms_arb_regen = 0;
    // --time-stages: the pre-epoch setup used to be one opaque "taskgen"
    // bucket, which hid a 700 s stall (one epoch never started on drone-arm
    // main after pours were imported). These sub-stages name every part.
    double ms_pre_density = 0, ms_pre_tasks = 0, ms_pre_depth = 0;
    double ms_pre_diff = 0, ms_pre_corr = 0;
    // --time-stages diagnostics: worker phase split (guidance/graph/A*/fill).
    RoutePhaseTiming phase_timing;
    sparse_graph_build_phases_reset();
    const auto t_escape_start = stage_now();
    // Resolve this before preprocessing so timeout reports still describe
    // the requested worker capacity truthfully. Escape planning is currently
    // deterministic and serial; the global epochs use this full capacity.
    const int effective_threads = resolve_worker_threads(options_.threads);
    report.stats.threads_requested = effective_threads;

    // Fixed user copper: everything committed before routing starts. It is
    // the only copper that is absolutely protected (never ripped).
    const std::vector<TraceSeg> fixed_traces = board_.traces;
    const std::vector<Via> fixed_vias = board_.vias;

    ElectricalContext ctx;

    // Warm the net-pair clearance table once, here, before any worker thread
    // starts. Clearance is pure in (net pair) and every hot legality predicate
    // below (sparse-graph obstacles, escape sectors, verifier pairs) resolves
    // it millions of times per board; the table turns each of those into one
    // array read. Value-identical by construction — see warm_clearance_table.
    resolver_.warm_clearance_table();

    // Pre-route DRC snapshot: distinguishes an illegal imported board from a
    // violation introduced by this run (connectivity is expected to be open
    // before routing, so only legality is measured here).
    {
        BoardVerifier input_check;
        const VerifyResult in = input_check.verify(board_, resolver_, ctx);
        report.input_legal = in.legal;
        report.input_violation_count = static_cast<int>(in.violations.size());
    }
    // ---- Post-P4 issue #1: centre-out escape stage ----
    // Use the same real EscapePlanner as `router escape` BEFORE ordinary
    // connection-task generation. Accepted escape traces/vias are committed
    // to the working board as owned routes flagged is_escape_stub=true, so
    // global routing starts from committed escape geometry (via the
    // copper-target RouteTree growth) instead of raw dense pads.
    std::vector<OwnedRoute> owned;
    std::map<TermId, std::string> escape_infeasible_reason;
    std::map<TermId, int> escape_centre_depth;  // Prompt 5: failure attribution
    {
        EscapeOptions escape_options;
        // Escape is preprocessing, not routing: give it a bounded slice of the
        // wall clock instead of the whole deadline. On a dense board this stage
        // otherwise consumes the entire --timeout and the epoch loop never runs
        // (measured 147.3 s of 150 s on drone-arm main). The remaining time is
        // what the greedy epochs actually need to connect terminals.
        if (deadline != std::chrono::steady_clock::time_point::max() &&
            options_.escape_deadline_fraction > 0.0 &&
            options_.escape_deadline_fraction < 1.0) {
            const auto span = deadline - t0;
            escape_options.deadline =
                t0 + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                         std::chrono::duration<double>(span) *
                         options_.escape_deadline_fraction);
        } else {
            escape_options.deadline = deadline;
        }
        // S1 escape parallelism: footprints plan on the worker pool and each
        // pad's fallback portal attempts fan out on it (deterministic merge,
        // same commit path below). Explicit --threads wins, 0 = auto.
        // Each escape slot holds a FULL Board copy plus a windowed sparse
        // graph, so the same memory bound applies: a slot is materially
        // cheaper than a routing candidate (measured: escape completes at
        // 16994 ms of a 600 s run, and its per-slot board is ~1 MB), so it is
        // charged a quarter of a candidate and may use more slots than routing.
        escape_options.threads = std::max(
            1, memory_bounded_workers(effective_threads, options_.memory_budget_bytes,
                                      kPerCandidateBytes / 4));
        // Phase 3 item 21: fanout arrangement preference from the strategy.
        escape_options.fanout_pattern = options_.strategy_fanout_pattern;
        escape_options.fanout_dir = options_.strategy_fanout_dir;
        // Octilinear output: pad exits may not emit an arbitrary-angle chord;
        // they fall back to Manhattan elbows so the guard can hold.
        escape_options.octilinear = options_.strategy_orthogonal;
        EscapePlanner planner(escape_options);
        EscapeResult esc = planner.plan(board_, resolver_, ctx);
        report.escape_stage.pads_total = esc.pads_total;
        report.escape_stage.pads_escaped = esc.pads_with_candidates;
        report.escape_stage.pads_infeasible = esc.pads_infeasible;
        report.escape_stage.pads_already_poured = esc.pads_already_poured;
    report.escape_stage.pads_no_route = esc.pads_no_route;
        report.escape_stage.fanout_pattern = esc.fanout_pattern;
        report.escape_stage.fanout_dir = esc.fanout_dir;
        report.escape_stage.fanout_filtered = esc.fanout_filtered;
        // Commit in planner eligibility order (per-footprint commit_order is
        // already centre-out). Deterministic: footprints sorted by component
        // (planner guarantee), commit_order preserves eligibility order.
        for (const auto& fp : esc.footprints) {
            std::map<TermId, const PadEscapeResult*> by_term;
            for (const auto& p : fp.pads) by_term[p.terminal] = &p;
            std::set<TermId> rejected;
            // Pads on single-terminal nets have no connection to plan; escape
            // owns that split (pads_no_route) and they must not be counted as
            // escape failures here either.
            std::set<TermId> no_route(fp.no_route_terminals.begin(),
                                     fp.no_route_terminals.end());
            for (TermId tid : fp.commit_order) {
                // Skip pads the planner classified as having nothing to connect
                // to. This set was BUILT here and then never consulted, so every
                // single-pad net still got a full escape fanout committed:
                // measured on drone-v2, 185 of 270 escaped terminals were
                // `unconnected-*` single-pad nets, producing 237 segments and
                // 199 DRC `track_dangling` rows -- copper that starts at a pad
                // and dead-ends, connecting nothing.
                if (no_route.count(tid) != 0) continue;
                auto it = by_term.find(tid);
                if (it == by_term.end() || !it->second->has_viable ||
                    it->second->candidates.empty())
                    continue;
                const Terminal* term = board_.find_terminal(tid);
                const NetId net = term ? term->net : -1;
                // Without a terminal we cannot attribute the copper to a net,
                // so the gate cannot judge it; refuse the pad (fail closed).
                if (!term) {
                    rejected.insert(tid);
                    continue;
                }
                const std::size_t t_before = board_.traces.size();
                const std::size_t v_before = board_.vias.size();
                const std::size_t len_before = report.stats.length_nm;
                // Try every planned candidate for this pad, best first. Pads
                // are planned concurrently on scratch boards, so the best
                // candidate for one pad can be blocked by a sibling's copper;
                // dropping the pad entirely then costs every connection that
                // would have grown from it. Fall through the candidate list
                // and only report the pad unresolved when all of them are
                // blocked.
                const EscapeCandidate* chosen = nullptr;
                bool gate_hit = false;
                for (const auto& best : it->second->candidates) {
                    Rect area{};
                    bool first_box = true;
                    for (const auto& s : best.traces) {
                        board_.traces.push_back(s);
                        // Copper extent (centreline + half width): the
                        // legality probe below must see the copper, not the
                        // centreline.
                        const Rect sb =
                            s.segment().bounds().expanded(s.width_nm / 2);
                        area = first_box ? sb : rect_union(area, sb);
                        first_box = false;
                    }
                    for (const auto& v : best.vias) {
                        board_.vias.push_back(v);
                        const Rect vb = Rect::from_center_size(
                            v.pos, v.outer_d_nm, v.outer_d_nm);
                        area = first_box ? vb : rect_union(area, vb);
                        first_box = false;
                    }
                    // Escape commits must pass the independent verifier: the
                    // planner checks each pad against its scratch board, but
                    // pads planned concurrently can still land copper on top
                    // of each other. Revert anything illegal and try the next
                    // candidate instead of leaving a hard-rule VIOLATION.
                    BoardVerifier escape_gate;
                    gate_hit =
                        first_box ||
                        escape_gate.has_local_violation(board_, resolver_, ctx,
                                                        net, area);
                    if (trace_provenance_on())
                        std::fprintf(
                            stderr,
                            "PROV gate_escape tid=%d net=%d term=%d "
                            "first=%d area=(%.4f,%.4f)-(%.4f,%.4f) "
                            "rejected=%d\n",
                            static_cast<int>(tid), static_cast<int>(net),
                            term ? 1 : 0, first_box ? 1 : 0,
                            nm_to_mm(area.x1), nm_to_mm(area.y1),
                            nm_to_mm(area.x2), nm_to_mm(area.y2),
                            gate_hit ? 1 : 0);
                    if (!gate_hit) {
                        chosen = &best;
                        break;
                    }
                    board_.traces.resize(t_before);
                    board_.vias.resize(v_before);
                }
                if (chosen == nullptr) {
                    report.stats.length_nm = len_before;
                    rejected.insert(tid);
                    continue;
                }
                const EscapeCandidate& best = *chosen;
                // Log only the candidate that survived the gate, so the
                // provenance stream matches the copper that was committed.
                for (const auto& s : best.traces) prov_trace("escape", s);
                for (const auto& v : best.vias) prov_via("escape", v);
                OwnedRoute o;
                o.task.net = net;
                o.task.a = tid;
                o.task.b = -1;  // portal stub: no second terminal
                o.task_pos = -1;  // not a global task; see recovery mapping
                o.traces = best.traces;
                o.vias = best.vias;
                o.epoch_committed = -1;  // pre-global escape epoch
                o.stable_epochs = 0;
                o.is_escape_stub = true;
                o.protection = route_protection_score(true, 0.0, 0,
                                                      /*is_fixed=*/false,
                                                      RecoveryMode::FAST);
                for (const auto& s : best.traces)
                    report.stats.length_nm += euclid_len_nm(s.a, s.b);
                report.stats.via_count += static_cast<int>(best.vias.size());
                owned.push_back(o);
                report.escape_stage.escaped_terminals.push_back(tid);
            }
            for (const auto& p : fp.pads) {
                escape_centre_depth[p.terminal] = p.centre_depth;
                if (no_route.count(p.terminal) != 0) continue;
                const bool gate_rejected = rejected.count(p.terminal) != 0;
                if (!p.has_viable || gate_rejected) {
                    report.escape_stage.unresolved_terminals.push_back(p.terminal);
                    std::string reason =
                        gate_rejected ? "clearance_conflict"
                                      : (p.infeasibility.recorded
                                             ? p.infeasibility.reason
                                             : "no_candidate");
                    report.escape_stage.unresolved_reasons.push_back(reason);
                    escape_infeasible_reason[p.terminal] = reason;
                }
            }
        }
        std::sort(report.escape_stage.escaped_terminals.begin(),
                  report.escape_stage.escaped_terminals.end());
        {
            std::vector<std::size_t> idx(report.escape_stage.unresolved_terminals.size());
            for (std::size_t i = 0; i < idx.size(); ++i) idx[i] = i;
            std::sort(idx.begin(), idx.end(), [&](std::size_t a, std::size_t b) {
                return report.escape_stage.unresolved_terminals[a] <
                       report.escape_stage.unresolved_terminals[b];
            });
            std::vector<TermId> ut;
            std::vector<std::string> ur;
            for (std::size_t i : idx) {
                ut.push_back(report.escape_stage.unresolved_terminals[i]);
                ur.push_back(report.escape_stage.unresolved_reasons[i]);
            }
            report.escape_stage.unresolved_terminals = std::move(ut);
            report.escape_stage.unresolved_reasons = std::move(ur);
        }
        if (options_.progress && esc.pads_total > 0) {
            JsonValue ev = JsonValue::object();
            ev["event"] = "escape";
            ev["pads_total"] = static_cast<double>(esc.pads_total);
            ev["pads_escaped"] = static_cast<double>(esc.pads_with_candidates);
            ev["pads_infeasible"] = static_cast<double>(esc.pads_infeasible);
            JsonValue un = JsonValue::array();
            for (TermId t : report.escape_stage.unresolved_terminals)
                un.as_array().push_back(JsonValue(static_cast<double>(t)));
            ev["unresolved_terminals"] = un;
            options_.progress(ev);
        }
        resolver_.rebind(&board_);
        if (esc.timed_out) {
            // Escape is OPTIONAL PREPROCESSING, not the router. Its job is to
            // give dense pads an exit before global routing starts; when its
            // reserved share runs out, whatever it already committed is legal
            // verified geometry and the epochs should carry on from there.
            //
            // This used to abort the whole run with status=TIMEOUT, which on a
            // real board is catastrophic: escape's share is half the budget, so
            // hitting it reported "0 epochs, 0 tasks, everything timed out" and
            // threw away the entire routing budget. It also masked the real
            // cause -- on drone-arm main escape was slow because every plane
            // predicate scanned all pour vertices, not because the pads were
            // impossible.
            //
            // Record the degradation where it is visible in the report, then
            // fall through to routing with the partial escape result.
            report.escape_stage.timed_out = true;
            report.escape_stage.blockers.push_back(
                "escape preprocessing deadline reached; routing continued with "
                "the partial escape result");
            if (options_.progress) {
                JsonValue ev = JsonValue::object();
                ev["event"] = "escape_deadline_reached";
                ev["phase"] = "escape";
                ev["pads_total"] = static_cast<double>(esc.pads_total);
                ev["pads_escaped"] = static_cast<double>(esc.pads_with_candidates);
                ev["continued"] = JsonValue(true);
                options_.progress(ev);
            }
        }
    }

    // Rebuild density AFTER escape copper is committed so global routing sees
    // the actual occupied board.
    ms_escape = stage_ms(t_escape_start, stage_now());
    // ---- Phase 3 item 16: memory U-pattern pass (strategy-gated) ----
    // Runs after escape, before task generation, so memory pairs are
    // committed copper by the time the global router plans corridors. OFF
    // by default; enabled by a strategy with "memory": true. The final
    // BoardVerifier gate applies to this copper like all other routes.
    if (options_.strategy_memory) {
        const auto t_mem = stage_now();
        std::vector<std::string> via_names;
        for (const auto& vs : resolver_.via_styles()) via_names.push_back(vs.name);
        report.memory_stage = run_memory_pass(board_, resolver_, ctx, via_names);
        (void)stage_ms(t_mem, stage_now());  // timing folded into _batch later
    } else {
        report.memory_stage.ran = false;
    }
    // ---- Phase 3 item 17: adjacent-memory pass (strategy-gated) ----
    // Runs after the memory pass so pairs it already joined are skipped;
    // covers adjacent same-net pins (including pins of the same component).
    if (options_.strategy_adjacent_memory) {
        const auto t_adj = stage_now();
        std::vector<std::string> via_names;
        for (const auto& vs : resolver_.via_styles()) via_names.push_back(vs.name);
        report.adjacent_memory_stage = run_adjacent_memory_pass(
            board_, resolver_, ctx, via_names, kAdjacentMemoryPitchNm);
        (void)stage_ms(t_adj, stage_now());
    } else {
        report.adjacent_memory_stage.ran = false;
    }
    const auto t_taskgen_start = stage_now();
    DensityEstimator density_est;
    DensityResult density = density_est.analyze(board_);
    ms_pre_density = stage_ms(t_taskgen_start, stage_now());
    const auto t_pre_tasks = stage_now();

    // ---- Connection tasks from RouteTrees (on the escape-augmented board) --
    // Two-terminal nets with escape copper now yield has_copper_target tasks
    // whose dst is the committed stub endpoint (portal), so no second
    // raw-pad task is generated.
    // Issue #12: pair member nets never produce individual tasks. Their two
    // tasks are replaced by one atomic PairCorridorTask sized for both
    // traces + gap + external clearance. Invalid pairs are reported as
    // failures (no silent fallback to independent routing).
    std::vector<ConnectionTask> tasks;
    std::vector<std::string> pair_invalid_reasons;
    std::vector<int> pair_invalid_ids;
    if (board_.diffpairs.empty()) {
        for (const auto& net : board_.nets) {
            if (distinct_pad_count(board_, net) < 2) continue;
            RouteTree tree = build_route_tree(board_, net.id);
            for (auto& t : tree.tasks) tasks.push_back(t);
        }
    } else {
        tasks = build_global_tasks_with_pairs(board_, pair_invalid_reasons,
                                              pair_invalid_ids);
        for (std::size_t i = 0; i < pair_invalid_ids.size(); ++i) {
            RouteFailure f;
            int pid = pair_invalid_ids[i];
            f.is_pair_corridor = true;
            f.pair_id = pid;
            f.reason = "pair_invalid:" + pair_invalid_reasons[i];
            for (const auto& pr : board_.diffpairs) {
                if (pr.id == pid) {
                    f.net = pr.net_p;
                    const NetInfo* n = board_.find_net(pr.net_p);
                    f.net_name = n ? n->name : "?";
                    f.pair_other_net = pr.net_n;
                    f.pair_name = pr.name;
                    // One entry per member so per-net failure queries work.
                    RouteFailure g = f;
                    g.net = pr.net_n;
                    const NetInfo* nn = board_.find_net(pr.net_n);
                    g.net_name = nn ? nn->name : "?";
                    report.failures.push_back(std::move(g));
                    break;
                }
            }
            report.failures.push_back(std::move(f));
        }
    }
    // Centre-out boost (Prompt 2): depth outranks density but never legality.
    // NOTE (issue #1): is_escape_stub ownership is real now (escape stubs
    // committed above with task_pos=-1). Global routes must NOT infer escape
    // status from centre depth; only the committed stubs carry the flag.
    ms_pre_tasks = stage_ms(t_pre_tasks, stage_now());
    const auto t_pre_depth = stage_now();
    std::map<TermId, int> depth_of;
    {
        FinePitchDetector detector;
        CentreDepthAnalyzer cda;
        for (const auto& fp : detector.detect(board_, resolver_, ctx)) {
            for (const auto& [tid, d] : cda.analyze(board_, fp)) depth_of[tid] = d;
        }
    }
    auto task_max_depth = [&](const ConnectionTask& t) {
        int da = 0, db = 0;
        auto it = depth_of.find(t.a);
        if (it != depth_of.end()) da = it->second;
        it = depth_of.find(t.b);
        if (it != depth_of.end()) db = it->second;
        // Issue #12: the deeper member sets the corridor depth.
        if (t.is_pair_corridor) {
            it = depth_of.find(t.pair_a_other);
            if (it != depth_of.end()) da = std::max(da, it->second);
            it = depth_of.find(t.pair_b_other);
            if (it != depth_of.end()) db = std::max(db, it->second);
        }
        return std::max(da, db);
    };
    std::vector<int> fail_count(tasks.size(), 0);
    // Bounded "second wind" counter per task (see the deferral block).
    std::vector<int> second_wind(tasks.size(), 0);
    std::vector<Corridor> corridors(tasks.size());
    // S1: corridor cache per board generation (Stream-1 probable_corridor
    // calls only; cache lives on our side). probable_corridor depends only
    // on terminals/nets/rules (endpoint bbox + width/2 + max clearance +
    // scarcity) — never on committed traces/vias — so a task key hit is
    // valid across epochs/generations. This memoizes the internal
    // width/clearance lookups too. The HierarchyCache clip tube below is
    // likewise shared across epochs/branches (Stream-1 API, self-
    // invalidating on board signature).
    std::unordered_map<std::string, Corridor> corridor_cache;
    auto corridor_key_of = [](const ConnectionTask& t) {
        std::string k = std::to_string(t.net) + ":" + std::to_string(t.a) +
                        ":" + std::to_string(t.b) + ":";
        k += t.has_copper_target ? std::to_string(t.copper_point.x) + "," +
                                       std::to_string(t.copper_point.y) + "," +
                                       std::to_string(t.copper_layer)
                                 : "-";
        k += ":";
        k += t.has_plane_target ? std::to_string(t.plane_id) + "," +
                                      std::to_string(t.plane_point.x) + "," +
                                      std::to_string(t.plane_point.y) + "," +
                                      std::to_string(t.plane_layer) + "," +
                                      std::to_string(t.plane_island)
                                : "-";
        k += t.is_pair_corridor ? ":pair" + std::to_string(t.pair_id) : ":nopair";
        return k;
    };
    auto cached_corridor = [&](const ConnectionTask& t) {
        std::string k = corridor_key_of(t);
        auto it = corridor_cache.find(k);
        if (it != corridor_cache.end()) return it->second;
        Corridor c = probable_corridor(board_, resolver_, t, ctx);
        corridor_cache.emplace(std::move(k), c);
        return c;
    };
    auto refresh_difficulties = [&](const std::vector<int>& idx) {
        for (int i : idx) {
            DifficultyVector dv = compute_difficulty(board_, resolver_, tasks[i], ctx,
                                                     density.terminal_density, depth_of,
                                                     fail_count[i]);
            tasks[i].difficulty = dv.total;
            // Distance-first scheduling key. Refreshed with difficulty because
            // the routing target (copper/plane contact) moves as nets commit.
            tasks[i].span_mm = dv.span_mm;
        }
    };
    std::vector<int> all_idx(tasks.size());
    for (std::size_t i = 0; i < tasks.size(); ++i) all_idx[i] = static_cast<int>(i);
    ms_pre_depth = stage_ms(t_pre_depth, stage_now());
    const auto t_pre_diff = stage_now();
    refresh_difficulties(all_idx);
    ms_pre_diff = stage_ms(t_pre_diff, stage_now());
    const auto t_pre_corr = stage_now();
    for (std::size_t i = 0; i < tasks.size(); ++i)
        corridors[i] = cached_corridor(tasks[i]);
    ms_pre_corr = stage_ms(t_pre_corr, stage_now());
    ms_taskgen = stage_ms(t_taskgen_start, stage_now());

    report.stats.tasks_total = static_cast<int>(tasks.size());
    report.stats.nets_total = static_cast<int>(board_.nets.size());
    // Issue #3: 0 = auto (all CPUs); explicit --threads wins. Workers affect
    // concurrency only: batch membership is a pure function of the scheduler
    // order + interference weights, so geometry stays identical at 1/2/4/N.
    // Layer cost multipliers for A*.
    std::vector<double> layer_mult;
    {
        int max_id = 0;
        for (const auto& l : board_.layers) max_id = std::max(max_id, l.id);
        layer_mult.assign(max_id + 1, 1.0);
        for (const auto& l : board_.layers)
            if (l.id >= 0 && l.id < static_cast<int>(layer_mult.size()))
                layer_mult[l.id] = l.cost_multiplier > 0 ? l.cost_multiplier : 1.0;
    }

    CongestionMap congestion;
    congestion.init(board_);
    ReservationSet reservations;
    // Issue #10: one hierarchical-guidance cache for the whole run. The
    // snapshot is constant inside an epoch (workers share it); the cache
    // self-invalidates on board-signature change, so epochs and recovery
    // branches reuse obstacle data exactly where the board permits.
    HierarchyCache hier_cache;

    bool timed_out = false;
    bool budget_hit = false;

    std::vector<char> task_done(tasks.size(), 0);
    // Issue #4: superseded tasks were replaced by regenerated tree growth
    // after a commit/rip-up. They are ignored for failures/connectivity and
    // excluded from the active task count; only active tasks route.
    std::vector<char> task_superseded(tasks.size(), 0);
    std::vector<int> remaining = all_idx;
    // Last epoch in which each task was given a worker attempt (-1 = never).
    std::vector<int> last_epoch(tasks.size(), -1);
    std::map<std::pair<NetId, std::pair<TermId, TermId>>, CandidateRoute> last_attempt;
    std::map<std::pair<NetId, std::pair<TermId, TermId>>, int> attempt_counts;  // P5
    auto attempt_key = [](const ConnectionTask& t) {
        return std::make_pair(t.net, std::make_pair(std::min(t.a, t.b), std::max(t.a, t.b)));
    };

    std::vector<char> net_ok(board_.nets.size(), 1);
    auto net_index = [&](NetId id) -> int {
        for (std::size_t i = 0; i < board_.nets.size(); ++i)
            if (board_.nets[i].id == id) return static_cast<int>(i);
        return -1;
    };

    // (owned was declared with the escape stage above and already holds
    // committed escape stubs; greedy commits append below.)

    // ---- Issue #4: route-tree growth helpers ----
    auto is_multi_net = [&](NetId net) -> bool {
        const NetInfo* n = board_.find_net(net);
        return n && n->terminals.size() > 2;
    };
    auto active_tasks_total = [&]() -> int {
        int c = 0;
        for (std::size_t i = 0; i < tasks.size(); ++i)
            if (!task_superseded[i]) ++c;
        return c;
    };
    // Regenerate one net's tasks from current committed components. Only
    // affected multi-terminal nets are touched (§4). Returns true when the
    // remaining set changed.
    // Issue #67: build_route_tree is O(elements^2) per net (collect_net_copper
    // pairs every pad/trace/via against every other). Measured on the SDR
    // board: /GND with 767 terminals + 523 traces costs **2745 ms per call**,
    // and regenerate_net is entered for every accepted net of every epoch.
    // Rip-up does not only append, so a plain COUNT is not a sound fingerprint
    // (removing one trace and adding another leaves it unchanged). Hash the
    // actual geometry instead: the scan is O(all traces) rather than
    // O(elements^2), and an unchanged hash proves the same copper, hence the
    // same tree, hence nothing to do.
    struct NetRegenMemo {
        std::uint64_t copper = 0;
    };
    std::map<NetId, NetRegenMemo> regen_memo;
    auto copper_fingerprint = [&](NetId net) -> std::uint64_t {
        std::uint64_t h = 1469598103934665603ULL;  // FNV-1a 64 offset basis
        auto mix = [&h](std::uint64_t v) {
            h ^= v;
            h *= 1099511628211ULL;
        };
        mix(static_cast<std::uint64_t>(1));
        for (const auto& tr : board_.traces) {
            if (tr.net != net) continue;
            mix(static_cast<std::uint64_t>(tr.segment().a.x));
            mix(static_cast<std::uint64_t>(tr.segment().a.y));
            mix(static_cast<std::uint64_t>(tr.segment().b.x));
            mix(static_cast<std::uint64_t>(tr.segment().b.y));
            mix(static_cast<std::uint64_t>(tr.layer) + 1);
            mix(static_cast<std::uint64_t>(tr.width_nm));
        }
        mix(static_cast<std::uint64_t>(2));
        for (const auto& v : board_.vias) {
            if (v.net != net) continue;
            mix(static_cast<std::uint64_t>(v.pos.x));
            mix(static_cast<std::uint64_t>(v.pos.y));
            mix(static_cast<std::uint64_t>(v.top_layer) + 1);
            mix(static_cast<std::uint64_t>(v.bottom_layer) + 1);
            mix(static_cast<std::uint64_t>(v.outer_d_nm));
        }
        return h;
    };
    // Issue #67 follow-up: arb_regen_ms on the SDR board stays 210 s of a 600 s
    // budget even with the fingerprint memo in place, so the memo is not the
    // owner. Split the remainder by phase instead of guessing at it.
    const bool regen_timing = std::getenv("COPPERLINE_REGEN_TIMING") != nullptr;
    std::uint64_t rg_calls = 0, rg_memo_hits = 0, rg_fp_ns = 0, rg_tree_ns = 0,
                  rg_comps_ns = 0, rg_task_ns = 0, rg_diff_ns = 0;
    auto now_ns = []() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    };
    auto regenerate_net = [&](NetId net) -> bool {
        if (!is_multi_net(net)) return false;
        ++rg_calls;
        const auto t_fp = now_ns();
        // Issue #67: the expensive call comes FIRST nothing -- check the memo
        // before paying for build_route_tree.
        const std::uint64_t copper_now = copper_fingerprint(net);
        rg_fp_ns += static_cast<std::uint64_t>(now_ns() - t_fp);
        {
            auto memo_it = regen_memo.find(net);
            if (memo_it != regen_memo.end() && memo_it->second.copper == copper_now) {
                ++rg_memo_hits;
                return false;  // copper untouched: same tree, same answers
            }
        }
        std::vector<int> old_rem;
        for (int ti : remaining)
            if (tasks[ti].net == net) old_rem.push_back(ti);
        const auto t_tree = now_ns();
        RouteTree fresh = build_route_tree(board_, net);
        rg_tree_ns += static_cast<std::uint64_t>(now_ns() - t_tree);
        auto key_of = [](const ConnectionTask& t) {
            std::string key = std::to_string(t.a) + ":" + std::to_string(t.b) + ":";
            key += t.has_copper_target
                       ? std::to_string(t.copper_point.x) + "," +
                             std::to_string(t.copper_point.y) + "," +
                             std::to_string(t.copper_layer)
                       : "-";
            key += ":";
            key += t.has_plane_target
                       ? std::to_string(t.plane_id) + "," +
                             std::to_string(t.plane_point.x) + "," +
                             std::to_string(t.plane_point.y) + "," +
                             std::to_string(t.plane_layer) + "," +
                             std::to_string(t.plane_island)
                       : "-";
            return key;
        };
        // Issue #66: one grouping for the whole net. `task_already_connected`
        // rebuilds all same-net copper per call (collect_net_copper pairs every
        // element against every other), and this lambda is called once per
        // affected net per epoch while the loops below test EVERY fresh task.
        // Measured on the SDR board: arb_regen_ms 209230 of a 210256 ms
        // arbiter; on the devboard 159837 of 162597.
        const auto t_comps = now_ns();
        const NetConnectivity nc = net_connectivity(board_, net);
        rg_comps_ns += static_cast<std::uint64_t>(now_ns() - t_comps);
        std::vector<std::string> old_keys;
        for (int ti : old_rem) old_keys.push_back(key_of(tasks[ti]));
        std::sort(old_keys.begin(), old_keys.end());
        std::vector<std::string> fresh_keys;
        const auto t_task = now_ns();
        for (auto& t : fresh.tasks) {
            if (task_satisfied_in(board_, t, nc)) continue;
            fresh_keys.push_back(key_of(t));
        }
        rg_task_ns += static_cast<std::uint64_t>(now_ns() - t_task);
        std::sort(fresh_keys.begin(), fresh_keys.end());
        // Remember the copper either way: the tree for THIS copper has now
        // been built, so a later entry with the same copper needs no rebuild.
        regen_memo[net].copper = copper_now;
        if (old_keys == fresh_keys) return false;
        // Supersede stale tasks for this net.
        {
            std::set<int> old_set(old_rem.begin(), old_rem.end());
            std::vector<int> kept;
            for (int ti : remaining)
                if (!old_set.count(ti))
                    kept.push_back(ti);
                else {
                    task_superseded[ti] = 1;
                    task_done[ti] = 1;
                }
            remaining = std::move(kept);
        }
        for (auto& t : fresh.tasks) {
            if (task_satisfied_in(board_, t, nc)) continue;
            ConnectionTask nt = t;
            int pos = static_cast<int>(tasks.size());
            nt.index = static_cast<int>(fresh.tasks.size() > 0 ? pos : pos);
            tasks.push_back(nt);
            task_done.push_back(0);
            task_superseded.push_back(0);
            fail_count.push_back(0);
            second_wind.push_back(0);
            last_epoch.push_back(-1);
            const auto t_diff = now_ns();
            DifficultyVector dv = compute_difficulty(board_, resolver_, tasks.back(), ctx,
                                                     density.terminal_density, depth_of, 0);
            rg_diff_ns += static_cast<std::uint64_t>(now_ns() - t_diff);
            tasks.back().difficulty = dv.total;
            tasks.back().span_mm = dv.span_mm;
            // S1: corridor push per commit rebuilds only affected nets (this
            // loop); the cache above dedups identical regenerated tasks. S8:
            // no per-net global aggregate here — tasks_total is refreshed
            // once per affected set by the caller (see both call sites).
            corridors.push_back(cached_corridor(tasks.back()));
            remaining.push_back(pos);
        }
        return true;
    };

    int epoch = 0;
    int stalled = 0;
    int threads_used_max = 1;
    // Concurrency is bounded by BOTH the thread request and the memory budget.
    // Measured peak on drone-arm main is 225 + 136 x workers MB, so a 400 MB
    // budget permits exactly one in-flight candidate; without this the pool
    // ran 8 and peaked at 1202-1312 MB. Committed geometry is unaffected --
    // the batch scheduler is worker-count independent by contract, and 1
    // worker reproduced 52/89 tasks / 35 epochs identical to 8.
    const int workers_cap = std::max(
        1, memory_bounded_workers(effective_threads, options_.memory_budget_bytes));

    // ---- Issue #14: board-maturity adaptive search budgets ----
    // Recomputed every greedy epoch and every recovery generation from live
    // board state. A single EffectiveSearchBudget is consumed by A*, the
    // hierarchical guidance, the batch scheduler, reservation/history
    // pressure and recovery (route-K/beam/depth fields are provisioned for
    // #8/#22). Disabled -> legacy fixed budgets (OPEN_BOARD params).
    BoardMaturityState maturity_state;
    EffectiveSearchBudget active_budget;
    bool have_budget = false;
    std::vector<double> recent_accept;  // accepted/candidates, last 4 epochs
    const double escape_done_frac =
        report.escape_stage.pads_total > 0
            ? static_cast<double>(report.escape_stage.pads_escaped) /
                  static_cast<double>(report.escape_stage.pads_total)
            : 1.0;
    auto maturity_timeout_remaining = [&]() -> double {
        if (!(options_.timeout_s > 0)) return -1.0;
        double left = std::chrono::duration<double>(
                          deadline - std::chrono::steady_clock::now())
                          .count();
        return left > 0 ? left : 0.0;
    };
    auto gather_maturity = [&](int stalled_epochs, int ripups, int rec_gens) {
        MaturityInput in;
        in.occupancy_frac =
            options_.maturity.enabled ? copper_occupancy_frac(board_) : 0.0;
        // Issue #14: only observed contention counts as hotspots
        // (history-weighted score at or above the floor). Present-corridor
        // pressure is speculative — every remaining task paints its corridor
        // — while history accumulates only on rejections, failures and
        // recovery, i.e. where routing actually fought. Healthy disjoint
        // routing therefore stays cheap.
        std::vector<Hotspot> hs = congestion.hotspots();
        int nhot = 0;
        double press = 0;
        for (const auto& h : hs) {
            double score = 3.0 * h.history;
            if (score >= options_.maturity.thresholds.hotspot_score_floor) {
                ++nhot;
                press += score;
            }
        }
        in.hotspot_count = nhot;
        in.hotspot_pressure = press;
        double dsum = 0;
        for (int ti : remaining) dsum += tasks[ti].difficulty;
        in.mean_remaining_difficulty =
            remaining.empty() ? 0.0 : dsum / static_cast<double>(remaining.size());
        if (recent_accept.empty()) {
            in.acceptance_rate = 1.0;
        } else {
            double s = 0;
            for (double v : recent_accept) s += v;
            in.acceptance_rate = s / static_cast<double>(recent_accept.size());
        }
        in.stalled_epochs = stalled_epochs;
        in.ripup_count = ripups;
        in.recovery_generations = rec_gens;
        in.fine_pitch_done_frac = escape_done_frac;
        in.remaining_count = static_cast<int>(remaining.size());
        int tot = active_tasks_total();
        in.total_tasks = tot > 0 ? tot : 1;
        in.remaining_frac = remaining.empty()
                                ? 0.0
                                : static_cast<double>(remaining.size()) /
                                      static_cast<double>(in.total_tasks);
        return in;
    };
    // Latched run-level judgments. `board_scale_run` (raw backlog count) gates the
    // coarse-to-fine guidance policy; `board_scale_dense_run` (tasks per mm^2)
    // gates the graph clamp. Both are computed ONCE from the INITIAL backlog and
    // held for the whole run so the policies cannot flip back on as the backlog
    // drains -- see effective_budget_for_phase.
    bool board_scale_run = false;
    bool board_scale_dense_run = false;
    bool board_scale_latched = false;
    auto refresh_budget = [&](int stalled_epochs, int ripups, int rec_gens,
                              int log_epoch, bool is_rec, int gen) {
        if (!board_scale_latched) {
            const int initial_backlog = static_cast<int>(remaining.size());
            board_scale_run = initial_backlog >= kGuidanceDisableRemaining;
            // Density needs the board's own extent; a degenerate board (either
            // dimension 0) leaves the arm off rather than dividing by zero.
            const double area_mm2 =
                (board_.width_nm > 0 && board_.height_nm > 0)
                    ? (static_cast<double>(board_.width_nm) / 1e6) *
                          (static_cast<double>(board_.height_nm) / 1e6)
                    : 0.0;
            board_scale_dense_run = board_scale_dense(initial_backlog, area_mm2);
            board_scale_latched = true;
        }
        if (!options_.maturity.enabled) {
            // Legacy fixed budgets: OPEN_BOARD params over the base config.
            MaturityInput in = gather_maturity(0, 0, 0);
            in.occupancy_frac = 0.0;
            in.hotspot_count = 0;
            in.hotspot_pressure = 0.0;
            in.mean_remaining_difficulty = 0.0;
            in.acceptance_rate = 1.0;
            in.stalled_epochs = 0;
            in.ripup_count = 0;
            in.recovery_generations = 0;
            in.fine_pitch_done_frac = 1.0;
            maturity_state.phase = MaturityPhase::OPEN_BOARD;
            maturity_state.metrics = in;
            maturity_state.phase_entry_remaining = in.remaining_count;
            maturity_state.escalated_by_stall = false;
        } else {
            MaturityInput in = gather_maturity(stalled_epochs, ripups, rec_gens);
            const BoardMaturityState* prev = have_budget ? &maturity_state : nullptr;
            maturity_state = update_maturity(in, options_.maturity.thresholds, prev,
                                             options_.maturity.improvement_frac);
        }
        active_budget = effective_budget_for_phase(
            maturity_state, options_.astar, options_.hierarchy,
            options_.maturity.caps, options_.memory_budget_bytes,
            options_.per_task_bytes, effective_threads,
            maturity_timeout_remaining(), static_cast<int>(remaining.size()),
            board_scale_run, board_scale_dense_run);
        have_budget = true;
        MaturityLogEntry e;
        e.epoch = log_epoch;
        e.is_recovery = is_rec;
        e.generation = gen;
        e.state = maturity_state;
        e.budget = active_budget;
        report.maturity_log.push_back(e);
        report.maturity = maturity_state;
        report.budget = active_budget;
        report.has_budget = true;
    };

    // Issue #43: the greedy loop must YIELD to the recovery stage instead of
    // eating the whole clock. Before Issue #39 the loop quit early on a stall,
    // which accidentally left recovery time on the clock; now that a stall no
    // longer terminates, the loop runs to the deadline and sets timed_out, and
    // recovery's own `!timed_out` guard then prevents it from ever running
    // (measured: generations=0, branches_evaluated=0, modes_attempted=[] on
    // drone-arm, where the stage used to run 4 generations).
    //
    // Recovery is the only stage that can relocate already-committed copper, so
    // it must get a slice. Same mechanism as escape_deadline_fraction: the
    // greedy loop is capped at a fraction of the total span and the remainder is
    // reserved for recovery. 0 restores the un-reserved behaviour.
    std::chrono::steady_clock::time_point greedy_deadline = deadline;
    if (deadline != std::chrono::steady_clock::time_point::max() &&
        options_.greedy_deadline_fraction > 0.0 &&
        options_.greedy_deadline_fraction < 1.0) {
        const auto span = deadline - t0;
        greedy_deadline =
            t0 + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                     std::chrono::duration<double>(span) *
                     options_.greedy_deadline_fraction);
    }

    while (!remaining.empty() && epoch < options_.max_epochs) {
        if (std::chrono::steady_clock::now() > greedy_deadline) {
            // NOT timed_out: the run still has clock left, and the recovery
            // stage below is entitled to it. Only a true global-deadline
            // overrun is reported as a timeout.
            if (std::chrono::steady_clock::now() > deadline) timed_out = true;
            break;
        }
        const auto t_epoch_start = stage_now();
        refresh_difficulties(remaining);
        // Issue #4: drop tasks whose endpoints are already joined by
        // committed copper (redundant after tree growth). Deterministic.
        {
            // Issue #70 follow-up: this sweep asks about EVERY remaining task
            // every epoch, and the plane branch of task_already_connected
            // rebuilds the whole net's copper (collect_net_copper is
            // O(elements^2)). Measured on the SDR board: 148 s of the 276 s
            // `batch_ms` was spent here, outside `workers_ms`. Build each
            // affected net's connectivity once and answer from it; a net with
            // no remaining task is never built.
            std::map<NetId, NetConnectivity> epoch_conn;
            for (int ti : remaining) {
                if (task_superseded[ti]) continue;
                const NetId n = tasks[ti].net;
                if (epoch_conn.find(n) == epoch_conn.end())
                    epoch_conn.emplace(n, net_connectivity(board_, n));
            }
            std::vector<int> still;
            for (int ti : remaining) {
                if (task_superseded[ti]) continue;
                if (task_already_connected_in(board_, tasks[ti], epoch_conn)) {
                    task_done[ti] = 1;
                } else {
                    still.push_back(ti);
                }
            }
            remaining = std::move(still);
            if (remaining.empty()) break;
            refresh_difficulties(remaining);
        }
        std::vector<ConnectionTask> ordered_tasks;
        std::vector<int> ordered_idx;
        {
            // Deprioritise tasks that keep failing: after kDeferAfterFailures
            // attempts a task sinks to the back of the queue so routable work
            // is not starved. When *only* those remain we no longer give up
            // outright: each task gets a bounded number of "second wind"
            // passes with a reset failure count (recovery may have freed the
            // blocking copper in the meantime). Only after that does the run
            // report the task as unroutable, which is the honest moment to
            // stop.
            constexpr int kDeferAfterFailures = 6;
            constexpr int kMaxSecondWind = 3;
            auto is_deferred = [&](int ti) {
                return ti >= 0 && ti < static_cast<int>(fail_count.size()) &&
                       fail_count[ti] >= kDeferAfterFailures;
            };
            std::vector<int> order;
            order.reserve(remaining.size());
            for (int ti : remaining)
                if (!is_deferred(ti)) order.push_back(ti);
            if (order.empty()) {
                int rearmed = 0;
                for (int ti : remaining) {
                    if (ti < 0 || ti >= static_cast<int>(second_wind.size()))
                        continue;
                    if (second_wind[ti] >= kMaxSecondWind) continue;
                    second_wind[ti]++;
                    fail_count[ti] = 0;
                    ++rearmed;
                }
                if (rearmed == 0) {
                    // Every remaining task has exhausted its retries.
                    break;
                }
                report.stats.deferred_retries += rearmed;
                for (int ti : remaining) order.push_back(ti);
            }
            std::sort(order.begin(), order.end(), [&](int a, int b) {
                bool sa = last_epoch[a] < epoch - 1;
                bool sb = last_epoch[b] < epoch - 1;
                if (sa != sb) return sa > sb;
                // Never-tried tasks go before retries. Without this tier the
                // batch alternates between two pools of failing tasks and a
                // task late in the order can go a whole run without a single
                // attempt: p6 attempted 30 of 91 tasks across 13 epochs and
                // reported 61 "unattempted". fail_count is zero until a task's
                // first attempt, so this is exactly "has it ever been tried".
                bool fa = a >= 0 && a < static_cast<int>(fail_count.size()) &&
                          fail_count[a] == 0;
                bool fb = b >= 0 && b < static_cast<int>(fail_count.size()) &&
                          fail_count[b] == 0;
                if (fa != fb) return fa;
                // Issue #1: centre-out eligibility is structural, not just a
                // difficulty bonus. Deeper fine-pitch tasks order before
                // shallower ones so outer-ring routing cannot leapfrog a
                // deeper unresolved pad.
                int da = task_max_depth(tasks[a]);
                int db = task_max_depth(tasks[b]);
                if (da != db) return da > db;
                // Distance-first: within the starvation and centre-out tiers,
                // attack the shortest endpoint span first and work outward to
                // the longer hauls. Difficulty still breaks distance ties, so
                // a wide/dense short net outranks a narrow short one.
                if (tasks[a].span_mm != tasks[b].span_mm)
                    return tasks[a].span_mm < tasks[b].span_mm;
                if (tasks[a].difficulty != tasks[b].difficulty)
                    return tasks[a].difficulty > tasks[b].difficulty;
                if (tasks[a].net != tasks[b].net) return tasks[a].net < tasks[b].net;
                if (tasks[a].a != tasks[b].a) return tasks[a].a < tasks[b].a;
                if (tasks[a].b != tasks[b].b) return tasks[a].b < tasks[b].b;
                if (tasks[a].has_copper_target != tasks[b].has_copper_target)
                    return tasks[a].has_copper_target < tasks[b].has_copper_target;
                if (tasks[a].copper_point.x != tasks[b].copper_point.x)
                    return tasks[a].copper_point.x < tasks[b].copper_point.x;
                if (tasks[a].copper_point.y != tasks[b].copper_point.y)
                    return tasks[a].copper_point.y < tasks[b].copper_point.y;
                if (tasks[a].copper_layer != tasks[b].copper_layer)
                    return tasks[a].copper_layer < tasks[b].copper_layer;
                // Issue #16: plane targets order deterministically after
                // copper targets (island, plane, entry, layer).
                if (tasks[a].has_plane_target != tasks[b].has_plane_target)
                    return tasks[a].has_plane_target < tasks[b].has_plane_target;
                if (tasks[a].plane_island != tasks[b].plane_island)
                    return tasks[a].plane_island < tasks[b].plane_island;
                if (tasks[a].plane_id != tasks[b].plane_id)
                    return tasks[a].plane_id < tasks[b].plane_id;
                if (tasks[a].plane_point.x != tasks[b].plane_point.x)
                    return tasks[a].plane_point.x < tasks[b].plane_point.x;
                if (tasks[a].plane_point.y != tasks[b].plane_point.y)
                    return tasks[a].plane_point.y < tasks[b].plane_point.y;
                return tasks[a].plane_layer < tasks[b].plane_layer;
            });
            for (int i : order) {
                ordered_idx.push_back(i);
                ordered_tasks.push_back(tasks[i]);
            }
        }
        // Issue #3: interference-aware greedy batch over the scheduler order
        // (starvation/depth/difficulty/net/a/b above, with fail_count age
        // bonuses folded into difficulty by refresh_difficulties). Starts from
        // the highest-value eligible task, then adds each later task in order
        // when its max interference vs the selected set stays below the
        // configurable threshold. One task per net per epoch (issue #4: same-
        // net tasks must see each other's copper). When the batch cannot
        // fill, the threshold relaxes progressively; a final infinite pass
        // guarantees workers never idle and deferred tasks eventually run.
        // Corridor buffers are reused across epochs (built once, appended for
        // regenerated tasks); interference rows stream on demand with no dense
        // N^2 allocation, and the width respects the memory bound.
        //
        // Issue #14: maturity is recomputed from the live board BEFORE batch
        // selection so the single effective budget drives the batch width,
        // the epoch A*/hierarchy configs, reservation strength and history
        // growth below. Greedy epochs never rip, so ripups/gens are 0 here.
        refresh_budget(stalled, 0, 0, epoch, false, -1);
        AStarConfig epoch_astar = options_.astar;
        epoch_astar.max_expansions = active_budget.astar_max_expansions;
        epoch_astar.weight_factor = active_budget.weight_factor;
        HierarchyConfig epoch_hier = options_.hierarchy;
        // Board-scale backlogs skip coarse-to-fine guidance (maturity policy,
        // see kGuidanceDisableRemaining): it costs more than it steers there.
        epoch_hier.enabled = options_.hierarchy.enabled && active_budget.hier_enabled;
        epoch_hier.max_coarse_expansions = active_budget.hier_max_coarse_expansions;
        epoch_hier.max_window_attempts = active_budget.hier_window_attempts;
        epoch_hier.tube_half_nm = active_budget.hier_tube_half_nm;
        epoch_hier.max_grid_cells = active_budget.hier_max_grid_cells;
        BatchSchedOptions bsched;
        // Issue #71: batch width is the length of the SELECTION LIST, not a
        // memory allocation. What a candidate costs in memory is borne by the
        // worker that plans it, and memory_bounded_workers already charges
        // kPerCandidateBytes for each of those. Charging the same constant
        // again against the batch width double-counted it, and because batch
        // width DIVIDES the work per epoch, the error compounded: on
        // pico-radio (273 tasks, 12-epoch gate, --route-k 4 pinned, 4 workers
        // in every arm) a 512 MB budget clamped the batch to 4 and reached
        // 13/340 connected, while 2048 MB left it at 21 and reached 203/340.
        // Memory stays bounded by the worker pool below; the width is bounded
        // by the maturity budget and the backlog.
        bsched.batch_width = static_cast<int>(active_budget.batch_width);
        bsched.interference_threshold = options_.batch_interference_threshold;
        bsched.relax_factor = options_.batch_relax_factor;
        bsched.max_relax_steps = options_.batch_max_relax_steps;
        bsched.memory_budget_bytes = options_.memory_budget_bytes;
        bsched.per_task_bytes = options_.per_task_bytes;
        BatchSelection bsel =
            select_interference_batch(ordered_idx, tasks, corridors, bsched);
        std::vector<int> batch_idx = bsel.selected;
        std::size_t batch_n = batch_idx.size();
        for (int ti : batch_idx) last_epoch[ti] = epoch;

        congestion.reset_present();
        for (int i : remaining) {
            double w = 1.0 + tasks[i].difficulty / 20.0;
            congestion.add_present_corridor(corridors[i].rect, w);
        }
        std::vector<Corridor> rem_corr;
        std::vector<double> rem_diff;
        std::map<int, std::size_t> rem_pos;
        for (std::size_t k = 0; k < ordered_idx.size(); ++k) {
            rem_pos[ordered_idx[k]] = k;
            rem_corr.push_back(corridors[ordered_idx[k]]);
            rem_diff.push_back(tasks[ordered_idx[k]].difficulty);
        }
        reservations.build(ordered_tasks, rem_corr, rem_diff);
        // Issue #14: maturity-driven reservation strength (soft cost only).
        reservations.set_strength(active_budget.reservation_strength);

        auto epoch_t0 = std::chrono::steady_clock::now();
        ms_batch += stage_ms(t_epoch_start, epoch_t0);
        std::vector<CandidateRoute> candidates(batch_n);
        const Board& snapshot = board_;
        const std::size_t traces_before = snapshot.traces.size();
        const std::size_t vias_before = snapshot.vias.size();
        int workers = std::max(1, std::min<int>(workers_cap, static_cast<int>(batch_n)));
        threads_used_max = std::max(threads_used_max, workers);
        auto worker_fn = [&](int w) {
            for (std::size_t k = w; k < batch_n; k += workers) {
                // Issue #34: the batch is dispatched as one unit, so without a
                // check here a batch that starts at t=deadline-1 still processes
                // every remaining task in full and lands the whole batch after
                // the clock expires -- that is the residual overrun measured
                // after the portfolio was gated (microarch, --timeout 10
                // --threads 4: 12.9 s, spread evenly across --no-hierarchy
                // 10.9 / --route-k 1 12.5 / --no-impact 13.7, i.e. no single
                // feature dominates any more). Stop taking tasks once the run
                // clock expires; the untouched entries keep their default
                // not-found candidate and are reported as budget outcomes.
                if (deadline != std::chrono::steady_clock::time_point::max() &&
                    std::chrono::steady_clock::now() >= deadline)
                    break;
                int ti = batch_idx[k];
                // Issue #8 + #9: dense phases spend the maturity route-K on
                // a deterministic diverse portfolio. Issue #9 scores every
                // exactly-legal member with the future-obstruction scorer
                // (remaining-task corridors, density, electrical burden) and
                // commits the lexicographic best (legal, obstruction, cost,
                // signature). Disabled (--no-impact) reverts to the cheapest
                // legal member under the identical legality gate. Pair
                // corridors stay single (atomic).
                auto score_single_for_recovery = [&](CandidateRoute& c) {
                    // Expose the obstruction on single-path candidates too
                    // so multi-ply recovery (#22) reads it without recompute.
                    if (!options_.impact.enabled || !c.found) return;
                    ImpactContext sctx;
                    sctx.board = &snapshot;
                    sctx.resolver = &resolver_;
                    sctx.ctx = &ctx;
                    for (int rj : remaining) {
                        if (rj == ti) continue;
                        sctx.remaining_tasks.push_back(tasks[rj]);
                        sctx.remaining_corridors.push_back(corridors[rj]);
                    }
                    sctx.terminal_density = density.terminal_density;
                    sctx.centre_depth = depth_of;
                    sctx.congestion = &congestion;
                    auto scorer = make_impact_scorer(options_.impact);
                    ImpactScore s = scorer->score(c, sctx);
                    c.impact_obstruction = s.total;
                    c.has_impact_score = true;
                    c.impact_detail = s.to_json();
                };
                // Issue #4: maturity graph budget for this epoch (higher
                // maturity -> larger max_bases / k_nearest; OPEN keeps
                // the legacy 384/16 defaults). Lives outside the worker
                // lambda body so every thread shares the identical object.
                SparseGraphBudget epoch_graph_budget;
        epoch_graph_budget.max_bases = active_budget.graph_max_bases;
        epoch_graph_budget.k_nearest = active_budget.graph_k_nearest;
        // Octilinear output (--octilinear): the graph must not offer a direct
        // arbitrary-angle line-of-sight edge, so every consumer of this
        // budget (epoch A*, last-resort rebuild, portfolio) stays grid-only.
        epoch_graph_budget.octilinear = options_.strategy_orthogonal;
        // Issue #34: every graph this budget drives (epoch A*, last-resort
        // rebuild, portfolio members) stops growing once the run clock expires.
        epoch_graph_budget.deadline = deadline;
                // Issue #34: the route-K portfolio is the single largest cost in
                // the worker stage and had no clock check at all -- K full
                // build+search attempts per task, every one of them started
                // regardless of how much budget was left. Measured on microarch
                // (--timeout 10 --threads 1): --route-k 1 finished with a 16.8 s
                // overrun where the default K took 52.9 s, i.e. the portfolio
                // accounted for 36 s of a 52.9 s overshoot. Once the deadline has
                // passed there is no time to compare K alternatives, so take the
                // single-candidate path: it bails immediately via the checks in
                // route_candidate_task and the task is reported as a budget
                // outcome rather than the run silently blowing its budget.
                if (active_budget.route_k > 1 && !tasks[ti].is_pair_corridor &&
                    !(deadline != std::chrono::steady_clock::time_point::max() &&
                      std::chrono::steady_clock::now() >= deadline)) {
                    PortfolioOptions po;
                    po.requested_k = active_budget.route_k;
                    po.max_k = options_.maturity.caps.max_route_k;
                    po.memory_budget_bytes = options_.memory_budget_bytes;
                    po.per_task_bytes = options_.per_task_bytes;
                    po.per_alt_bytes = kPerPortfolioAltBytes;
                    po.batch_width = active_budget.batch_width;
                    po.budget_route_k = active_budget.route_k;
                    po.threads_requested = effective_threads;
                    po.astar = epoch_astar;
                    po.hier = epoch_hier;
                    po.has_graph_budget = true;
                    po.graph_budget = epoch_graph_budget;
                    PortfolioResult pf = build_portfolio(
                        snapshot, resolver_, tasks[ti], rem_pos[ti],
                        tasks[ti].difficulty, ctx, layer_mult, epoch_astar,
                        congestion, reservations, epoch_hier, &hier_cache, po);
                    if (!pf.candidates.empty()) {
                        int best = 0;
                        std::vector<ImpactScore> iscores;
                        if (options_.impact.enabled) {
                            // Streamed scoring: remaining corridors borrowed,
                            // O(1) scratch per candidate, no dense matrices.
                            ImpactContext ictx;
                            ictx.board = &snapshot;
                            ictx.resolver = &resolver_;
                            ictx.ctx = &ctx;
                            for (int rj : remaining) {
                                if (rj == ti) continue;
                                ictx.remaining_tasks.push_back(tasks[rj]);
                                ictx.remaining_corridors.push_back(corridors[rj]);
                            }
                            ictx.terminal_density = density.terminal_density;
                            ictx.centre_depth = depth_of;
                            ictx.congestion = &congestion;
                            ImpactOptions iopt = options_.impact;
                            iopt.threads_requested = effective_threads;
                            iopt.memory_budget_bytes = options_.memory_budget_bytes;
                            std::vector<CandidateRoute> routes;
                            routes.reserve(pf.candidates.size());
                            for (const auto& pc : pf.candidates) routes.push_back(pc.route);
                            best = score_and_select(routes, ictx, iopt, iscores);
                            if (best < 0) best = 0;
                        }
                        candidates[k] = pf.candidates[best].route;
                        // Full portfolio search work, not just the winner.
                        candidates[k].expansions = pf.total_expansions;
                        candidates[k].hierarchy.coarse_expansions =
                            pf.coarse_expansions;
                        candidates[k].hierarchy.attempted = true;
                        if (options_.impact.enabled && !iscores.empty() &&
                            best < (int)iscores.size()) {
                            candidates[k].impact_obstruction = iscores[best].total;
                            candidates[k].has_impact_score = true;
                            candidates[k].impact_detail = iscores[best].to_json();
                        }
                    } else {
                        candidates[k] = route_candidate_task(
                            snapshot, resolver_, tasks[ti], rem_pos[ti],
                            tasks[ti].difficulty, ctx, layer_mult, epoch_astar,
                            congestion, reservations, epoch_hier, &hier_cache,
                            &epoch_graph_budget, &phase_timing);
                        score_single_for_recovery(candidates[k]);
                    }
                } else {
                    candidates[k] = route_candidate_task(
                        snapshot, resolver_, tasks[ti], rem_pos[ti],
                        tasks[ti].difficulty, ctx, layer_mult, epoch_astar,
                        congestion, reservations, epoch_hier, &hier_cache,
                        &epoch_graph_budget, &phase_timing);
                    score_single_for_recovery(candidates[k]);
                }
            }
        };
        if (workers == 1) {
            worker_fn(0);
        } else {
            std::vector<std::thread> pool;
            std::atomic<bool> worker_oom{false};
            for (int w = 0; w < workers; ++w)
                pool.emplace_back([&worker_fn, w, &worker_oom]() {
                    try {
                        worker_fn(w);
                    } catch (const std::bad_alloc&) {
                        worker_oom.store(true);
                    }
                });
            for (auto& th : pool) th.join();
            if (worker_oom.load()) throw std::bad_alloc();
        }
        const auto t_workers_end = stage_now();
        ms_workers += stage_ms(epoch_t0, t_workers_end);
        if (snapshot.traces.size() != traces_before || snapshot.vias.size() != vias_before) {
            RouteFailure f;
            f.reason = "internal_worker_mutation";
            f.blockers.push_back("worker mutated committed snapshot");
            report.failures.push_back(std::move(f));
            break;
        }

        ArbiterResult arb = arbitrate(candidates, board_, resolver_, ctx);
        // Per-candidate commit gate: the arbiter checks each candidate against
        // the committed board and the already-accepted set, but a batch can
        // still land copper the independent verifier rejects (seen as
        // -0.08mm trace/trace gaps). Commit one accepted candidate at a time,
        // validate it against the live board, and roll back only that
        // candidate. The run degrades to an honest INCOMPLETE instead of a
        // hard-rule VIOLATION, and legal candidates in the batch survive.
        {
            // Account hierarchy aggregates and rejected-candidate expansions
            // once (commit_candidates does this for every candidate).
            const auto t_arb_commit = stage_now();
            ArbiterResult accounting;
            accounting.rejected = arb.rejected;
            accounting.reject_reason = arb.reject_reason;
            commit_candidates(board_, candidates, accounting, report.stats);
            ms_arb_commit += stage_ms(t_arb_commit, stage_now());

            const auto t_arb_gate = stage_now();
            ArbiterResult gated;
            gated.rejected = arb.rejected;
            gated.reject_reason = arb.reject_reason;
            // Cheap prefilter: only candidates whose copper can touch another
            // accepted candidate need the expensive verifier probe. Building
            // the element index per candidate made routing several times
            // slower on large boards.
            std::map<std::size_t, Rect> boxes;
            for (std::size_t k : arb.accepted) {
                Rect area{};
                bool first = true;
                for (const auto& s : candidates[k].traces) {
                    const Rect sb = s.segment().bounds().expanded(s.width_nm / 2);
                    area = first ? sb : rect_union(area, sb);
                    first = false;
                }
                for (const auto& vv : candidates[k].vias) {
                    const Rect vb = Rect::from_center_size(vv.pos, vv.outer_d_nm,
                                                           vv.outer_d_nm);
                    area = first ? vb : rect_union(area, vb);
                    first = false;
                }
                if (!first) boxes[k] = area.expanded(mm_to_nm(0.5));
            }
            BoardVerifier epoch_gate;
            for (std::size_t k : arb.accepted) {
                const CandidateRoute& c = candidates[k];
                bool ambiguous = false;
                auto bit = boxes.find(k);
                if (bit != boxes.end()) {
                    for (std::size_t other : arb.accepted) {
                        if (other == k) continue;
                        auto oit = boxes.find(other);
                        if (oit != boxes.end() && oit->second.intersects(bit->second)) {
                            ambiguous = true;
                            break;
                        }
                    }
                }
                const std::size_t t0 = board_.traces.size();
                const std::size_t v0 = board_.vias.size();
                const std::size_t len0 = report.stats.length_nm;
                for (const auto& s : c.traces) {
                    prov_trace("epoch", s);
                    board_.traces.push_back(s);
                }
                for (const auto& vv : c.vias) {
                    prov_via("epoch", vv);
                    board_.vias.push_back(vv);
                }
                const bool illegal =
                    ambiguous && epoch_gate.has_local_violation(
                                     board_, resolver_, ctx, c.task.net, bit->second);
                if (illegal) {
                    board_.traces.resize(t0);
                    board_.vias.resize(v0);
                    report.stats.length_nm = len0;
                    report.stats.via_count = static_cast<int>(board_.vias.size());
                    gated.rejected.push_back(k);
                    gated.reject_reason.push_back("epoch_illegal");
                    report.stats.expansions_total += c.expansions;
                    continue;
                }
                for (const auto& s : c.traces)
                    report.stats.length_nm += euclid_len_nm(s.a, s.b);
                report.stats.via_count += static_cast<int>(c.vias.size());
                report.stats.tasks_routed++;
                report.stats.expansions_total += c.expansions;
                gated.accepted.push_back(k);
            }
            ms_arb_gate += stage_ms(t_arb_gate, stage_now());
            arb = std::move(gated);
        }
        // Record ownership for the accepted candidates (deterministic).
        // Issue #1: global routes are never escape stubs; only the
        // pre-committed escape stage owns is_escape_stub=true geometry.
        // Issue #12: accepted pair corridors are owned atomically as one
        // object (both members live or die together).
        for (std::size_t k : arb.accepted) {
            const CandidateRoute& c = candidates[k];
            int ti = batch_idx[k];
            OwnedRoute o;
            o.task = tasks[ti];
            o.task_pos = ti;
            o.traces = c.traces;
            o.vias = c.vias;
            o.epoch_committed = epoch;
            o.stable_epochs = 0;
            o.is_escape_stub = false;
            o.is_pair_corridor = tasks[ti].is_pair_corridor;
            o.pair_id = tasks[ti].pair_id;
            o.protection =
                route_protection_score(false, tasks[ti].difficulty, 0,
                                       /*is_fixed=*/false, RecoveryMode::FAST);
            owned.push_back(o);
        }
        for (auto& o : owned) o.stable_epochs++;
        report.stats.candidates_total += static_cast<int>(batch_n);
        report.stats.candidates_accepted += static_cast<int>(arb.accepted.size());
        report.stats.candidates_rejected += static_cast<int>(arb.rejected.size());

        std::vector<char> in_batch(tasks.size(), 0);
        for (int ti : batch_idx) in_batch[ti] = 1;
        // Bucket the arbiter verdicts so the report can say WHICH gate is
        // throwing work away. Long detail (the offending net pair, the
        // clearance that failed) is useless in aggregate and would bloat the
        // report; the prefix is what identifies the fix.
        for (const auto& why : arb.reject_reason) {
            const std::size_t colon = why.find(':');
            const std::string bucket = colon == std::string::npos ? why : why.substr(0, colon);
            report.stats.reject_reasons[bucket] += 1;
            // Keep a few distinct full strings: the bucket names the gate, the
            // string names the offending geometry.
            if (report.stats.reject_reason_samples.size() < 24 &&
                std::find(report.stats.reject_reason_samples.begin(),
                          report.stats.reject_reason_samples.end(),
                          why) == report.stats.reject_reason_samples.end())
                report.stats.reject_reason_samples.push_back(why);
        }
        std::map<int, std::string> reject_reason;
        for (std::size_t k = 0; k < arb.rejected.size(); ++k) {
            int ti = batch_idx[arb.rejected[k]];
            reject_reason[ti] = arb.reject_reason[k];
        }
        for (std::size_t k = 0; k < batch_n; ++k) {
            int ti = batch_idx[k];
            last_attempt[attempt_key(tasks[ti])] = candidates[k];
            attempt_counts[attempt_key(tasks[ti])]++;  // Prompt 5: failure report
        }
        for (std::size_t k = 0; k < arb.rejected.size(); ++k) {
            const CandidateRoute& c = candidates[arb.rejected[k]];
            // Issue #14: Pathfinder history growth scales with maturity.
            const double hg = active_budget.history_growth;
            if (c.found) {
                for (const auto& t : c.traces) congestion.add_history_segment(t.segment(), 1.0 * hg);
                for (const auto& vv : c.vias)
                    congestion.add_history_rect(
                        Rect::from_center_size(vv.pos, vv.outer_d_nm, vv.outer_d_nm), 1.0 * hg);
            } else {
                int ti = batch_idx[arb.rejected[k]];
                congestion.add_history_rect(corridors[ti].rect, 0.5 * hg);
                if (c.fail_reason == "budget_exhausted") budget_hit = true;
            }
        }

        // Issue #66: group each affected net's copper ONCE for this epoch
        // instead of once per task. `task_already_connected` rebuilds the whole
        // net (collect_net_copper is O(elements^2)) and this loop asks it about
        // every still-open task of every affected net.
        std::map<NetId, NetConnectivity> epoch_comps;
        std::set<NetId> accepted_nets;
        for (std::size_t k : arb.accepted) accepted_nets.insert(tasks[batch_idx[k]].net);
        for (NetId n : accepted_nets) epoch_comps[n] = net_connectivity(board_, n);
        std::vector<int> next_remaining;
        for (int ti : remaining) {
            bool accepted = false;
            for (std::size_t k : arb.accepted) {
                if (batch_idx[k] == ti) {
                    accepted = true;
                    break;
                }
            }
            // An accepted candidate that still leaves the task unconnected is
            // a failure in effect: without this the task is retried forever
            // (fail_count never rises) and the run spins to the deadline.
            // Pair-corridor tasks are exempt: their connectivity is completed
            // by materialization, not by the accepted corridor itself.
            bool satisfied = false;
            if (accepted) {
                if (tasks[ti].is_pair_corridor) {
                    satisfied = true;
                } else {
                    auto it = epoch_comps.find(tasks[ti].net);
                    satisfied = it != epoch_comps.end()
                                    ? task_satisfied_in(board_, tasks[ti], it->second)
                                    : task_already_connected(board_, tasks[ti]);
                }
            }
            if (satisfied) {
                task_done[ti] = 1;
            } else {
                if (ti < (int)in_batch.size() && in_batch[ti]) fail_count[ti]++;
                next_remaining.push_back(ti);
            }
        }
        remaining = std::move(next_remaining);

        // Issue #4: grow affected multi-terminal nets from the new copper.
        // Only nets with an accepted commit are regenerated (§4). S8: the
        // active-task aggregate is refreshed once here, not per net.
        if (!arb.accepted.empty()) {
            std::set<NetId> affected;
            for (std::size_t k : arb.accepted) affected.insert(tasks[batch_idx[k]].net);
            const auto t_arb_regen = stage_now();
            bool grown = false;
            for (NetId net : affected) grown = regenerate_net(net) || grown;
            if (grown) report.stats.tasks_total = active_tasks_total();
            ms_arb_regen += stage_ms(t_arb_regen, stage_now());
        }
        if (regen_timing && (epoch % 1) == 0) {
            std::fprintf(stderr,
                         "[regen] epoch %d calls %llu memo_hits %llu fp %.1f tree %.1f "
                         "comps %.1f tasks %.1f diff %.1f (ms)\n",
                         epoch, (unsigned long long)rg_calls,
                         (unsigned long long)rg_memo_hits, rg_fp_ns / 1e6,
                         rg_tree_ns / 1e6, rg_comps_ns / 1e6, rg_task_ns / 1e6,
                         rg_diff_ns / 1e6);
        }

        auto epoch_t1 = std::chrono::steady_clock::now();
        ms_arbiter += stage_ms(t_workers_end, epoch_t1);
        EpochInfo info;
        info.epoch = epoch;
        info.batch_size = static_cast<int>(batch_n);
        info.candidates = static_cast<int>(batch_n);
        info.accepted = static_cast<int>(arb.accepted.size());
        info.rejected = static_cast<int>(arb.rejected.size());
        std::int64_t ep_exp = 0;
        for (const auto& c : candidates) ep_exp += c.expansions;
        info.expansions = ep_exp;
        info.workers = workers;
        info.time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(epoch_t1 - epoch_t0).count();
        // Issue #3: batch IDs + pairwise scores + width/threshold stats.
        info.batch_task_ids = bsel.selected;
        info.interference_pairs = bsel.pair_scores;
        info.interference_threshold_used = bsel.threshold_used;
        info.interference_relax_steps = bsel.relax_steps;
        info.interference_max = bsel.max_interference;
        info.interference_mean = bsel.mean_interference;
        info.effective_batch_width = bsel.effective_width;
        // Issue #14: phase + maturity metrics + effective hyperparams.
        info.maturity_phase = maturity_phase_name(maturity_state.phase);
        info.maturity = maturity_state.to_json();
        info.budget = active_budget.to_json();
        report.epochs.push_back(info);
        if (options_.progress) {
            JsonValue ev = info.to_json();
            ev["event"] = "epoch";
            ev["remaining"] = static_cast<double>(remaining.size());
            options_.progress(ev);
        }
        // Issue #14: acceptance history feeds the next epoch's maturity.
        recent_accept.push_back(batch_n > 0 ? static_cast<double>(arb.accepted.size()) /
                                                  static_cast<double>(batch_n)
                                            : 1.0);
        if (recent_accept.size() > 4) recent_accept.erase(recent_accept.begin());

        if (arb.accepted.empty()) {
            // The stall detector is a signal about the tasks being TRIED, not
            // about the board. Breaking here while untried work remains is how
            // a run used to report 61 of 91 tasks "unattempted": the batch kept
            // replaying the same front-of-queue tasks, they kept failing, and
            // five empty epochs ended the run with budget still on the clock.
            // A task is untried while its failure count is still zero, so keep
            // going as long as one exists; the deferral rule above keeps
            // sinking the failing tasks until the batch reaches the untried
            // ones.
            bool untried_left = false;
            for (int ti : remaining) {
                if (ti < 0 || ti >= static_cast<int>(fail_count.size())) continue;
                if (fail_count[ti] == 0) {
                    untried_left = true;
                    break;
                }
            }
            // Issue #39: the stall detector used to END THE RUN after five
            // zero-accept epochs, which on drone-arm meant quitting at 423 s of a
            // 600 s budget with 177 s still on the clock (measured: dr4 ended
            // INCOMPLETE at 423244 ms with 59 epochs of 1 worker each). Every
            // epoch re-tunes the congestion history and re-derives the maturity
            // budget, so a task that failed once is not hopeless -- it is only
            // hopeless once the clock is gone.
            //
            // This only applies when there IS a deadline. With no --timeout the
            // deadline is time_point::max(), so "keep going until the clock runs
            // out" would spin forever; that hung test_engine, which runs
            // unbounded. Without a deadline the old terminating behaviour is
            // still the only sane one.
            if (!untried_left && ++stalled > kMaxStalledEpochs) {
                if (deadline == std::chrono::steady_clock::time_point::max() ||
                    std::chrono::steady_clock::now() > deadline) {
                    break;
                }
                stalled = kMaxStalledEpochs;  // stay at the threshold, keep going
            }
        } else {
            stalled = 0;
        }
        ++epoch;
    }

    // ---- Prompt 4: rip-up/reroute meta-search after greedy stalls ----
    RecoveryInfo rec;
    TranspositionTable transposition;
    HistoryHeuristic history;
    std::string pv_key;
    std::map<std::pair<NetId, std::pair<TermId, TermId>>, int> ripup_attempts;
    // Seed transposition with the post-greedy state.
    transposition.record(state_hash128(board_, tasks, remaining), (int)remaining.size());
    const auto t_recovery_start = stage_now();
    if (!remaining.empty() && options_.enable_ripup && !timed_out) {
        StallDetector stall;
        stall.stalled_epochs = stalled;
        int max_gen = std::max(0, options_.max_ripup_generations);
        for (int gen = 0; gen < max_gen && !remaining.empty(); ++gen) {
            if (std::chrono::steady_clock::now() > deadline) {
                timed_out = true;
                break;
            }
            RecoveryMode mode = recovery_mode_for_generation(gen);
            std::string mode_name = recovery_mode_name(mode);
            if (std::find(rec.modes_attempted.begin(), rec.modes_attempted.end(), mode_name) ==
                rec.modes_attempted.end())
                rec.modes_attempted.push_back(mode_name);
            // Count the attempt here, not on commit: a generation that finds no
            // improving branch is still a rip-up attempt, and the failure
            // report must say what was actually tried.
            ++rec.generations;
            AStarConfig mode_cfg;
            HierarchyConfig rec_hier;
            int width = 0;
            int breadth = 0;
            {
                // Issue #14: maturity recomputed per recovery generation from
                // live copper/stall/rip-up state. The generation consumes the
                // single effective budget: the mode escalation multiplies the
                // maturity-scaled A* headroom, and maturity floors deepen the
                // branch/rip search on dense boards only (OPEN floors equal
                // the legacy generation schedule). Explicit user caps win.
                refresh_budget(stall.stalled_epochs, rec.ripups, rec.generations,
                               static_cast<int>(report.epochs.size()), true, gen);
                AStarConfig budget_base = options_.astar;
                budget_base.max_expansions = active_budget.astar_max_expansions;
                budget_base.weight_factor = active_budget.weight_factor;
                mode_cfg = astar_config_for_mode(budget_base, mode);
                rec_hier = options_.hierarchy;
                rec_hier.max_coarse_expansions =
                    active_budget.hier_max_coarse_expansions;
                rec_hier.max_window_attempts = active_budget.hier_window_attempts;
                rec_hier.tube_half_nm = active_budget.hier_tube_half_nm;
                rec_hier.max_grid_cells = active_budget.hier_max_grid_cells;
                width = std::min(std::max(branch_width_for_generation(gen),
                                          active_budget.recovery_branches),
                                 options_.max_ripup_branches);
                breadth = std::max(max_rip_breadth_for_generation(gen),
                                   active_budget.ripup_breadth);
                if (breadth > options_.maturity.caps.max_rip_breadth)
                    breadth = options_.maturity.caps.max_rip_breadth;
            }
            // Issue #22: effective multi-ply depth/beam for this generation.
            // Requested values come from EngineOptions (0 = auto = defaults);
            // maturity allowance + explicit caps + memory bound the effective
            // values. Stored boards stay within depth*beam streaming caps.
            int req_depth = options_.recovery_depth <= 0 ? kDefaultMultiplyDepth
                                                         : options_.recovery_depth;
            int req_beam = options_.recovery_beam <= 0 ? kDefaultMultiplyBeam
                                                       : options_.recovery_beam;
            int eff_depth =
                effective_multiply_depth(req_depth, active_budget, options_.maturity.caps);
            int eff_beam = effective_multiply_beam(req_beam, active_budget,
                                                   options_.maturity.caps,
                                                   options_.memory_budget_bytes);
            while (eff_depth * eff_beam > kMaxStoredMultiplyNodes && eff_beam > 1)
                --eff_beam;
            if (rec.multiply_depth_requested == kDefaultMultiplyDepth &&
                rec.multiply_beam_requested == kDefaultMultiplyBeam &&
                rec.generations == 0) {
                rec.multiply_depth_requested = req_depth;
                rec.multiply_beam_requested = req_beam;
            } else {
                rec.multiply_depth_requested = req_depth;
                rec.multiply_beam_requested = req_beam;
            }
            rec.multiply_depth_effective = eff_depth;
            rec.multiply_beam_effective = eff_beam;

            // Refresh difficulties so previous failures + congestion count.
            refresh_difficulties(remaining);
            DependencyGraph graph;
            // S2: blocker attribution (the O(remaining x copper) corridor
            // rescan inside attribute_blockers_detailed) runs in parallel
            // indexed slots; graph assembly stays serial in failed-task
            // order with the identical collapse + sort as
            // build_dependency_graph (recovery.cpp), so the committed branch
            // choice (and the reported dependency_graph) never varies with
            // --threads. workers == 1 keeps the original serial call.
            int attr_workers =
                std::max(1, std::min<int>(workers_cap, static_cast<int>(remaining.size())));
            if (attr_workers <= 1) {
                graph = build_dependency_graph(board_, resolver_, ctx, tasks,
                                               remaining, last_attempt);
            } else {
                threads_used_max = std::max(threads_used_max, attr_workers);
                std::vector<std::vector<BlockerHit>> attr_hits(remaining.size());
                auto attr_fn = [&](int w) {
                    for (std::size_t fi = static_cast<std::size_t>(w);
                         fi < remaining.size();
                         fi += static_cast<std::size_t>(attr_workers)) {
                        // Recovery attribution is O(remaining x copper); honor
                        // the global deadline inside it so one generation
                        // cannot overrun a bounded run by minutes.
                        if (std::chrono::steady_clock::now() > deadline) return;
                        int ti = remaining[fi];
                        const ConnectionTask& task = tasks[ti];
                        const Terminal* ta = board_.find_terminal(task.a);
                        TraceRule rule = resolver_.traceRule(
                            task.net, ta ? ta->layer : 0, kAnyRegion);
                        auto it = last_attempt.find(
                            std::make_pair(task.net,
                                           std::make_pair(std::min(task.a, task.b),
                                                          std::max(task.a, task.b))));
                        const CandidateRoute* last =
                            it != last_attempt.end() ? &it->second : nullptr;
                        attr_hits[fi] = attribute_blockers_detailed(
                            board_, task, rule.pref_width_nm, last);
                    }
                };
                std::vector<std::thread> attr_pool;
                std::atomic<bool> attr_oom{false};
                for (int w = 0; w < attr_workers; ++w)
                    attr_pool.emplace_back([&attr_fn, w, &attr_oom]() {
                        try {
                            attr_fn(w);
                        } catch (const std::bad_alloc&) {
                            attr_oom.store(true);
                        }
                    });
                for (auto& th : attr_pool) th.join();
                if (attr_oom.load()) throw std::bad_alloc();
                // Serial assembly: verbatim mirror of build_dependency_graph
                // over the precomputed per-task hits (collapse to one edge
                // per blocker net, deterministic; same final sort).
                for (int ti : remaining) graph.failed.push_back(tasks[ti]);
                for (std::size_t fi = 0; fi < remaining.size(); ++fi) {
                    const ConnectionTask& task = tasks[remaining[fi]];
                    std::map<NetId, DependencyEdge> best;
                    for (const auto& h : attr_hits[fi]) {
                        if (h.kind != "trace" && h.kind != "pad" && h.kind != "via") {
                            if (h.kind == "keepout" || h.kind == "frontier" ||
                                h.kind == "bounds") {
                                DependencyEdge e;
                                e.failed_pos = static_cast<int>(fi);
                                e.failed_net = task.net;
                                e.blocker_net = -1;
                                e.blocker_desc = h.desc;
                                e.weight = 0.0;
                                graph.edges.push_back(e);
                            }
                            continue;
                        }
                        auto b = best.find(h.net);
                        double wgt = static_cast<double>(h.area);
                        if (b == best.end() || wgt > b->second.weight) {
                            DependencyEdge e;
                            e.failed_pos = static_cast<int>(fi);
                            e.failed_net = task.net;
                            e.blocker_net = h.net;
                            e.blocker_desc = h.desc;
                            e.weight = wgt;
                            best[h.net] = e;
                        }
                    }
                    for (const auto& kv : best) graph.edges.push_back(kv.second);
                }
                std::sort(graph.edges.begin(), graph.edges.end(),
                          [](const DependencyEdge& a, const DependencyEdge& b) {
                              if (a.weight != b.weight) return a.weight > b.weight;
                              if (a.failed_net != b.failed_net)
                                  return a.failed_net < b.failed_net;
                              return a.blocker_net < b.blocker_net;
                          });
            }
            rec.last_graph = graph;
            if (graph.edges.empty()) break;  // keepout-only: nothing to rip
            if (std::chrono::steady_clock::now() > deadline) {
                timed_out = true;
                break;
            }

            std::vector<ConnectionTask> failed_tasks = graph.failed;
            std::vector<RipupMove> moves = generate_ripup_moves(
                failed_tasks, graph, owned, history, pv_key, mode, width, breadth,
                deadline);
            if (moves.empty()) break;
            if (std::chrono::steady_clock::now() > deadline) {
                timed_out = true;
                break;
            }

            // Count rip-up attempts per failed task for the failure report.
            for (const auto& m : moves) {
                auto k = std::make_pair(m.failed_task.net, std::make_pair(std::min(m.failed_task.a, m.failed_task.b),
                                                                          std::max(m.failed_task.a, m.failed_task.b)));
                ripup_attempts[k]++;
            }

            // Parallel speculative branches: indexed slots, deterministic pick.
            int branch_n = (int)moves.size();
            int workers = std::max(1, std::min<int>(workers_cap, branch_n));
            threads_used_max = std::max(threads_used_max, workers);
            std::vector<BranchResult> results(branch_n);
            auto branch_fn = [&](int w) {
                for (int b = w; b < branch_n; b += workers) {
                    // Deadline-responsive: a branch is a full reroute, so stop
                    // starting new ones once the global budget is spent (the
                    // unevaluated slots are skipped by the selection pass).
                    if (std::chrono::steady_clock::now() > deadline) break;
                    const RipupMove& m = moves[b];
                    // Surviving owned copper (rip set removed). O(N) mask
                    // membership (no per-branch std::set allocations), one
                    // reserved pass over owned.
                    std::vector<char> rip(owned.size(), 0);
                    for (int oi : m.owned_idx)
                        if (oi >= 0 && static_cast<std::size_t>(oi) < owned.size())
                            rip[static_cast<std::size_t>(oi)] = 1;
                    std::vector<OwnedRoute> surviving;
                    surviving.reserve(owned.size());
                    for (std::size_t i = 0; i < owned.size(); ++i)
                        if (!rip[i]) surviving.push_back(owned[i]);
                    // Tasks to retry: the failed task + every ripped task.
                    // Issue #1: ripped escape stubs (task_pos=-1) map to the
                    // global tasks covering their terminal/net so the pad can
                    // reconnect; raw -1 indices are never routed.
                    std::vector<int> to_route;
                    to_route.push_back(remaining[m.failed_pos]);
                    for (int oi : m.owned_idx) {
                        int tp = owned[oi].task_pos;
                        if (tp >= 0) {
                            to_route.push_back(tp);
                        } else {
                            TermId stub_term = owned[oi].task.a;
                            NetId stub_net = owned[oi].task.net;
                            for (std::size_t ti = 0; ti < tasks.size(); ++ti) {
                                if (task_superseded[ti]) continue;
                                if (task_done[ti]) continue;
                                if (tasks[ti].net != stub_net) continue;
                                if (tasks[ti].a == stub_term || tasks[ti].b == stub_term)
                                    to_route.push_back(static_cast<int>(ti));
                            }
                        }
                    }
                    std::sort(to_route.begin(), to_route.end());
                    to_route.erase(std::unique(to_route.begin(), to_route.end()),
                                   to_route.end());
                    int failed_ti = remaining[m.failed_pos];
                    BranchResult r = reroute_branch(
                        board_, fixed_traces, fixed_vias, surviving, to_route, failed_ti,
                        tasks, remaining, corridors, resolver_, ctx, layer_mult, mode_cfg,
                        congestion, mode_name, m, rec_hier, &hier_cache,
                        active_budget.reservation_strength, deadline);
                    // Issue #18: no transposition access on worker threads.
                    // The worker returns the outcome + exact remaining_task_ids
                    // and exact hash; pruning/recording happens serially on
                    // the arbiter after join, in move-index order.
                    results[b] = r;
                }
            };
            if (workers == 1) {
                branch_fn(0);
            } else {
                std::vector<std::thread> pool;
                std::atomic<bool> worker_oom{false};
                for (int w = 0; w < workers; ++w)
                    pool.emplace_back([&branch_fn, w, &worker_oom]() {
                        try {
                            branch_fn(w);
                        } catch (const std::bad_alloc&) {
                            worker_oom.store(true);
                        }
                    });
                for (auto& th : pool) th.join();
                if (worker_oom.load()) throw std::bad_alloc();
            }
            // Recovery candidates are worker searches too. Preserve the best
            // failed-task frontier from the speculative branches so an
            // unsuccessful generation is reported as searched/blocked rather
            // than "no worker candidate produced". Branch order is stable;
            // ties retain the earliest branch for thread-count determinism.
            {
                auto better_evidence = [](const CandidateRoute& a,
                                          const CandidateRoute& b) {
                    if (a.found != b.found) return a.found;
                    // Issue #34: a negative gap means A* never searched (no
                    // usable src/dst node), which is the WEAKEST evidence, not
                    // the strongest. Normalise before comparing so a
                    // never-searched branch cannot masquerade as a near miss.
                    const auto rank = [](Coord d) {
                        return d < 0 ? std::numeric_limits<Coord>::max() : d;
                    };
                    const Coord ad = rank(a.closest_goal_dist_nm);
                    const Coord bd = rank(b.closest_goal_dist_nm);
                    if (ad != bd) return ad < bd;
                    return a.expansions > b.expansions;
                };
                for (int bi = 0; bi < branch_n; ++bi) {
                    if (!results[bi].has_failed_attempt) continue;
                    const CandidateRoute& evidence = results[bi].failed_attempt;
                    int ti = moves[bi].failed_pos >= 0 &&
                                     moves[bi].failed_pos < (int)remaining.size()
                                 ? remaining[moves[bi].failed_pos]
                                 : -1;
                    if (ti < 0) continue;
                    const auto key = attempt_key(tasks[ti]);
                    auto old = last_attempt.find(key);
                    if (old == last_attempt.end() ||
                        better_evidence(evidence, old->second))
                        last_attempt[key] = evidence;
                    attempt_counts[key]++;
                }
            }
            // Deterministic single-thread transposition pass, in move-index
            // order, using the exact (hash, remaining-set) state identity.
            for (int b = 0; b < branch_n; ++b) {
                BranchResult& r = results[b];
                if (!r.evaluated) continue;
                int undone = (int)r.remaining_task_ids.size();
                if (transposition.should_prune(r.hash, undone)) {
                    r.pruned = true;
                } else {
                    transposition.record(r.hash, undone);
                }
            }
            rec.branches_evaluated += branch_n;
            int pruned = 0;
            for (const auto& r : results)
                if (r.pruned) ++pruned;
            rec.branches_pruned += pruned;

            // Deterministic one-ply selection: first strictly-best wins.
            int one_ply_best = -1;
            for (int b = 0; b < branch_n; ++b) {
                if (!results[b].evaluated || results[b].pruned) continue;
                if (one_ply_best < 0 || branch_better(results[b], results[one_ply_best]))
                    one_ply_best = b;
            }
            if (one_ply_best < 0) {
                rec.transposition_hits = transposition.hits();
                // Every branch repeated a state the transposition table has
                // already seen. That is not evidence the task is impossible:
                // escalate to the next (stronger) recovery mode, which widens
                // A* and reshapes the children, and press the failed corridors
                // harder. Only the strongest mode may stop the search.
                if (mode == RecoveryMode::EXHAUSTIVE_LOCAL) break;
                for (int ti : remaining)
                    congestion.add_history_rect(corridors[ti].rect,
                                                2.0 * active_budget.history_growth);
                stall.note_epoch(0);
                continue;
            }
            // Issue #22: bounded multi-ply lookahead over immutable branch
            // states. Depth=1 reproduces one-ply exactly (no lookahead).
            // Otherwise the beam search ranks leaves by the same global
            // objective and returns the first action of the best PV; only
            // that first action's one-ply branch is committed below, then
            // the engine replans from the new real board. Budget exhaustion
            // falls back to the one-ply best.
            int best = one_ply_best;
            {
                rec.multiply_threads_effective =
                    std::max(rec.multiply_threads_effective, workers);
                if (eff_depth > 1) {
                    MultiPlyContext mctx;
                    mctx.tasks = &tasks;
                    mctx.corridors = &corridors;
                    mctx.resolver = &resolver_;
                    mctx.ectx = &ctx;
                    mctx.layer_mult = &layer_mult;
                    mctx.astar_cfg = mode_cfg;
                    mctx.congestion_tpl = congestion;
                    mctx.mode_name = mode_name;
                    mctx.hier_cfg = rec_hier;
                    mctx.hier_cache = &hier_cache;
                    mctx.reservation_strength = active_budget.reservation_strength;
                    mctx.fixed_traces = fixed_traces;
                    mctx.fixed_vias = fixed_vias;
                    mctx.last_attempt = last_attempt;
                    mctx.history = history;
                    mctx.pv_key = pv_key;
                    mctx.mode = mode;
                    mctx.max_moves = width;
                    mctx.max_breadth = breadth;
                    MultiPlyConfig mcfg;
                    mcfg.depth = eff_depth;
                    mcfg.beam = eff_beam;
                    mcfg.max_nodes = options_.max_multiply_nodes;
                    mcfg.max_moves_per_node = width;
                    mcfg.max_breadth = breadth;
                    mcfg.threads = workers;
                    MultiPlyResult mpres = multiply_beam_search(
                        moves, results, mctx, mcfg, transposition, deadline);
                    report.stats.expansions_total += mpres.expansions_total;
                    rec.multiply_nodes_evaluated += mpres.nodes_evaluated;
                    rec.multiply_nodes_pruned += mpres.nodes_pruned;
                    rec.branches_evaluated += mpres.nodes_evaluated;
                    rec.branches_pruned += mpres.nodes_pruned;
                    if (mpres.searched) {
                        if (!mpres.fallback_to_one_ply &&
                            mpres.best_first_move >= 0 &&
                            mpres.best_first_move < branch_n &&
                            results[mpres.best_first_move].evaluated &&
                            !results[mpres.best_first_move].pruned) {
                            best = mpres.best_first_move;
                            rec.multiply_fallback_to_one_ply = false;
                        } else {
                            best = one_ply_best;
                            rec.multiply_fallback_to_one_ply = true;
                        }
                        // Diagnostics: best PV reasons + leaf hash (last
                        // generation wins; cumulative nodes above).
                        rec.multiply_pv.clear();
                        rec.multiply_best_hash.clear();
                        if (!mpres.fallback_to_one_ply && mpres.has_best_leaf) {
                            for (const auto& mv : mpres.best_pv)
                                rec.multiply_pv.push_back(mv.reason);
                            rec.multiply_best_hash =
                                mpres.best_leaf.hash.to_hex();
                        } else {
                            rec.multiply_pv.push_back(moves[best].reason);
                            rec.multiply_best_hash =
                                results[best].hash.to_hex();
                        }
                    } else {
                        best = one_ply_best;
                        rec.multiply_fallback_to_one_ply = true;
                        rec.multiply_pv.clear();
                        rec.multiply_pv.push_back(moves[best].reason);
                        rec.multiply_best_hash = results[best].hash.to_hex();
                    }
                } else {
                    best = one_ply_best;
                    rec.multiply_pv.clear();
                    rec.multiply_pv.push_back(moves[best].reason);
                    rec.multiply_best_hash = results[best].hash.to_hex();
                }
            }
            const BranchResult& win = results[best];
            // Progress test: the failed task must be among newly_done AND
            // every ripped task must have been rerouted (net remaining
            // strictly decreases). Committing a branch that strands ripped
            // copper would regress connectivity, violating the lexicographic
            // objective.
            int failed_ti = remaining[moves[best].failed_pos];
            bool failed_done = std::find(win.newly_done.begin(), win.newly_done.end(),
                                         failed_ti) != win.newly_done.end();
            (void)failed_done;  // superseded by failed_task_connected below (Issue #37)
            // Validate the exact task owners of ripped copper. A count can
            // falsely bless a branch that rerouted unrelated tasks, and can
            // reject one task that owned multiple records. Escape stubs have
            // task_pos=-1; mirror reroute_branch's terminal-to-task expansion.
            std::vector<int> required_task_ids{failed_ti};
            for (int oi : moves[best].owned_idx) {
                if (oi < 0 || oi >= static_cast<int>(owned.size())) {
                    required_task_ids.push_back(-1);
                    continue;
                }
                const OwnedRoute& victim = owned[oi];
                if (victim.task_pos >= 0) {
                    required_task_ids.push_back(victim.task_pos);
                    continue;
                }
                const TermId stub_term = victim.task.a;
                for (std::size_t ti = 0; ti < tasks.size(); ++ti) {
                    if (task_superseded[ti] || task_done[ti] ||
                        tasks[ti].net != victim.task.net)
                        continue;
                    if (tasks[ti].a == stub_term || tasks[ti].b == stub_term)
                        required_task_ids.push_back(static_cast<int>(ti));
                }
            }
            std::sort(required_task_ids.begin(), required_task_ids.end());
            required_task_ids.erase(
                std::unique(required_task_ids.begin(), required_task_ids.end()),
                required_task_ids.end());
            bool fully_rerouted = branch_rerouted_required(win, required_task_ids);
            // Issue #37: the gate used to require every required task to appear
            // in `newly_done`, which is the set routed INSIDE this branch. That
            // over-rejects: a ripped task that this branch did not have to
            // re-route (because the winner reroutes a different but equally
            // valid owner set) is simply still done, and it is absent from
            // newly_done while being absent from the unfinished set too. The
            // authoritative statement of "no stranded copper" is membership in
            // `remaining_task_ids`, which reroute_branch computes exactly as
            // (gen_remaining u to_route) \ newly_done. So test that set
            // directly: nothing required may be left unfinished.
            //
            // This is what made recovery inert: measured ripups=0 across
            // generations=4 on every board, because every candidate branch
            // failed the newly_done test and EXHAUSTIVE_LOCAL then declared
            // budget_hit and abandoned the run with the clock unspent.
            auto still_unfinished = [&](int ti) {
                return ti >= 0 &&
                       std::find(win.remaining_task_ids.begin(), win.remaining_task_ids.end(),
                                 ti) != win.remaining_task_ids.end();
            };
            bool no_stranded_copper = true;
            for (int required : required_task_ids) {
                if (still_unfinished(required)) {
                    no_stranded_copper = false;
                    break;
                }
            }
            const bool failed_task_connected = !still_unfinished(failed_ti);
            // Issue #37: `must_reroute` (the newly_done test) is deliberately NOT
            // part of this condition any more. It demanded that every required
            // task be re-routed INSIDE this branch, which over-rejects: a ripped
            // owner the winner rerouted by keeping equivalent copper is still
            // connected, so it is legitimately absent from both newly_done and
            // remaining_task_ids. Testing remaining_task_ids directly is the
            // authoritative "no stranded copper" statement, and it is what makes
            // recovery live at all -- with the old test every branch was rejected
            // (measured ripups=0 across generations=4 on every board) and
            // EXHAUSTIVE_LOCAL then set budget_hit and abandoned the run.
            (void)fully_rerouted;
            if (!failed_task_connected || !no_stranded_copper) {
                // No branch reconnected its failed task: escalate (stronger
                // history pressure on the failed corridors) and widen next gen.
                // Issue #14: history growth scales with maturity.
                for (int ti : remaining)
                    congestion.add_history_rect(corridors[ti].rect,
                                                1.0 * active_budget.history_growth);
                if (mode == RecoveryMode::EXHAUSTIVE_LOCAL) {
                    // Exhaustive still failed: record and stop (report budget).
                    for (const auto& r : results) report.stats.expansions_total += r.expansions;
                    budget_hit = true;
                    break;
                }
                for (const auto& r : results) report.stats.expansions_total += r.expansions;
                stall.note_epoch(0);
                continue;
            }
            // Commit the winning branch atomically: replace copper + ownership.
            // Issue #4: capture ripped nets BEFORE replacing owned.
            std::set<NetId> ripped_nets;
            for (int oi : moves[best].owned_idx)
                if (oi >= 0 && oi < (int)owned.size()) ripped_nets.insert(owned[oi].task.net);
            board_ = win.board;
            resolver_.rebind(&board_);
            owned = win.owned;
            for (auto& o : owned) {
                // Recompute protection under the winning mode; stable routes
                // accumulate protection over generations. Issue #1: escape
                // stubs (task_pos=-1) keep real escape protection; never
                // index tasks[-1].
                o.stable_epochs++;
                double diff = 0.0;
                if (o.task_pos >= 0 && o.task_pos < static_cast<int>(tasks.size()))
                    diff = tasks[o.task_pos].difficulty;
                o.protection = route_protection_score(o.is_escape_stub, diff,
                                                      o.stable_epochs, false, mode);
            }
            // Update done/remaining deterministically.
            // Issue #19: only false->true transitions count toward
            // tasks_routed. Rerouted ripped routes were already counted in
            // the greedy phase; re-adding them would let tasks_routed exceed
            // tasks_total after multiple generations.
            // Issue #4: superseded tasks never count toward routed.
            for (int ti : win.newly_done) task_done[ti] = 1;
            {
                int routed = 0;
                for (std::size_t i = 0; i < task_done.size(); ++i)
                    if (task_done[i] && !task_superseded[i]) ++routed;
                // Newly routed ripped tasks were already counted: clamp to
                // active total so regen never inflates the counter.
                int active = 0;
                for (char s : task_superseded)
                    if (!s) ++active;
                report.stats.tasks_total = active;
                report.stats.tasks_routed = std::min(routed, active);
            }
            // Fail counts: only the tasks involved in this move that are
            // still not done count another failure (avoids inflating every
            // remaining task's difficulty each generation).
            {
                int failed_pos_ti = remaining[moves[best].failed_pos];
                if (!task_done[failed_pos_ti]) fail_count[failed_pos_ti]++;
            }
            std::vector<int> next;
            for (int ti : remaining)
                if (!task_done[ti]) next.push_back(ti);
            remaining = std::move(next);
            // Issue #4: rip-up changes components; regenerated tasks reflect
            // the new topology. Only affected nets are touched.
            {
                std::set<NetId> affected = ripped_nets;
                for (int ti : win.newly_done) affected.insert(tasks[ti].net);
                for (const auto& o : win.owned) affected.insert(o.task.net);
                affected.insert(moves[best].failed_task.net);
                if (moves[best].blocker_net >= 0) affected.insert(moves[best].blocker_net);
                bool grown = false;
                for (NetId net : affected) grown = regenerate_net(net) || grown;
                if (grown) {
                    int active = active_tasks_total();
                    report.stats.tasks_total = active;
                }
                // Refresh remaining after regen (regenerate_net already
                // rebuilt it); drop any newly-redundant tasks.
                std::vector<int> still;
                for (int ti : remaining) {
                    if (task_superseded[ti]) continue;
                    if (task_already_connected(board_, tasks[ti])) {
                        task_done[ti] = 1;
                    } else {
                        still.push_back(ti);
                    }
                }
                remaining = std::move(still);
            }
            // History reward + PV reuse for the next generation.
            {
                const RipupMove& m = moves[best];
                history.reward(HistoryHeuristic::move_key(m.failed_task, m.blocker_net), 1.0);
                pv_key = HistoryHeuristic::move_key(m.failed_task, m.blocker_net);
            }
            report.stats.expansions_total += win.expansions;
            // Count all branches' search work (not just the winner).
            for (int b = 0; b < branch_n; ++b) {
                if (b == best) continue;
                report.stats.expansions_total += results[b].expansions;
            }
            // S7: incremental stats — the winning branch already measured its
            // global copper (length_nm/via_count over surviving + rerouted
            // owned). Reuse it O(1) instead of rescanning all owned routes.
            // Identical values: win.owned becomes owned verbatim above.
            report.stats.length_nm = win.length_nm;
            report.stats.via_count = win.via_count;
            // Epoch log entry for the generation (agents observe it).
            // Continue numbering past the greedy epochs (no duplicates).
            {
                EpochInfo info;
                info.epoch = static_cast<int>(report.epochs.size());
                epoch = info.epoch + 1;
                info.batch_size = (int)win.newly_done.size();
                info.candidates = branch_n;
                info.accepted = (int)win.newly_done.size();
                info.rejected = branch_n - 1;
                info.expansions = win.expansions;
                info.workers = workers;
                info.time_ms = 0;
                // Issue #14: the generation's maturity/budget snapshot.
                info.maturity_phase = maturity_phase_name(maturity_state.phase);
                info.maturity = maturity_state.to_json();
                info.budget = active_budget.to_json();
                report.epochs.push_back(info);
                if (options_.progress) {
                    JsonValue ev = info.to_json();
                    ev["event"] = "epoch";
                    ev["recovery_mode"] = mode_name;
                    ev["remaining"] = static_cast<double>(remaining.size());
                    options_.progress(ev);
                }
            }
            rec.ripups += (int)moves[best].owned_idx.size();
            stall.reset();
            // Strengthen history around the repaired region so later
            // generations avoid the same corridor fight.
            // Issue #14: history growth scales with maturity.
            for (int ti : win.newly_done)
                congestion.add_history_rect(corridors[ti].rect,
                                            0.5 * active_budget.history_growth);
        }
    }
    rec.transposition_hits = transposition.hits();
    report.recovery = rec;
    ms_recovery = stage_ms(t_recovery_start, stage_now());
    const auto t_materialize_start = stage_now();

    // ---- Issue #12: post-route pair materialization ----
    // Corridors were reserved with the ordinary global search. Now each
    // routed corridor is replaced by its two coupled members, atomically:
    // both commit after exact legality, or neither does and the pair is
    // marked for corridor re-route/recovery (no one-member-only copper).
    // Single-threaded, pair-id order: deterministic across thread counts.
    // P/N never enter cleanup before this gate (there is no optimizer yet,
    // so the guarantee is structural: materializer output is committed
    // verbatim, never passed through generic bend removal).
    report.diffpairs.clear();
    if (!board_.diffpairs.empty()) {
        std::vector<DiffPair> pairs_sorted = board_.diffpairs;
        std::sort(pairs_sorted.begin(), pairs_sorted.end(),
                  [](const DiffPair& a, const DiffPair& b) { return a.id < b.id; });
        // Map pair id -> corridor task position (if any).
        std::map<int, int> pair_task_pos;
        for (std::size_t i = 0; i < tasks.size(); ++i) {
            if (tasks[i].is_pair_corridor) pair_task_pos[tasks[i].pair_id] = (int)i;
        }
        for (const auto& pr : pairs_sorted) {
            PairReport prep;
            prep.pair_id = pr.id;
            prep.name = pr.name;
            prep.net_p = pr.net_p;
            prep.net_n = pr.net_n;
            const NetInfo* np = board_.find_net(pr.net_p);
            const NetInfo* nn = board_.find_net(pr.net_n);
            prep.net_p_name = np ? np->name : "?";
            prep.net_n_name = nn ? nn->name : "?";
            prep.gap_mm = nm_to_mm(pr.gap_nm);
            prep.gap_tol_mm = nm_to_mm(pr.gap_tol_nm);
            prep.occupied_width_mm = nm_to_mm(diffpair_occupied_width(board_, resolver_, pr, ctx));
            prep.corridor_routed = false;
            prep.materialized = false;

            auto tp_it = pair_task_pos.find(pr.id);
            bool invalid = false;
            for (int bad : pair_invalid_ids) {
                if (bad == pr.id) {
                    invalid = true;
                    break;
                }
            }
            if (invalid || tp_it == pair_task_pos.end()) {
                prep.status = "CORRIDOR_FAILED";
                report.diffpairs.push_back(prep);
                continue;
            }
            int ti = tp_it->second;
            if (!task_done[ti] || task_superseded[ti]) {
                prep.status = "CORRIDOR_FAILED";
                report.diffpairs.push_back(prep);
                continue;
            }
            // Locate the owned corridor.
            int owned_idx = -1;
            for (std::size_t i = 0; i < owned.size(); ++i) {
                if (owned[i].task_pos == ti) {
                    owned_idx = (int)i;
                    break;
                }
            }
            if (owned_idx < 0) {
                prep.status = "CORRIDOR_FAILED";
                report.diffpairs.push_back(prep);
                continue;
            }
            prep.corridor_routed = true;
            PairCorridor corr;
            corr.pair_id = pr.id;
            corr.net_p = pr.net_p;
            corr.net_n = pr.net_n;
            corr.center_traces = owned[owned_idx].traces;
            corr.center_vias = owned[owned_idx].vias;
            corr.occupied_width_nm = diffpair_occupied_width(board_, resolver_, pr, ctx);

            // Remove the temporary corridor copper (exact match) so the
            // pair is validated against real foreign copper.
            auto erase_traces = [&](const std::vector<TraceSeg>& rm) {
                for (const auto& s : rm) {
                    for (auto it = board_.traces.begin(); it != board_.traces.end(); ++it) {
                        if (it->net == s.net && it->layer == s.layer &&
                            it->a == s.a && it->b == s.b && it->width_nm == s.width_nm) {
                            board_.traces.erase(it);
                            break;
                        }
                    }
                }
            };
            auto erase_vias = [&](const std::vector<Via>& rm) {
                for (const auto& s : rm) {
                    for (auto it = board_.vias.begin(); it != board_.vias.end(); ++it) {
                        if (it->net == s.net && it->pos == s.pos &&
                            it->top_layer == s.top_layer &&
                            it->bottom_layer == s.bottom_layer &&
                            it->outer_d_nm == s.outer_d_nm &&
                            it->hole_d_nm == s.hole_d_nm) {
                            board_.vias.erase(it);
                            break;
                        }
                    }
                }
            };
            erase_traces(owned[owned_idx].traces);
            erase_vias(owned[owned_idx].vias);
            resolver_.rebind(&board_);

            MaterializedPair mat =
                materialize_pair(board_, resolver_, ctx, pr, corr);
            if (!mat.ok) {
                // Atomic revert: nothing committed. Revoke the corridor
                // task and mark both members for re-route/recovery.
                task_done[ti] = false;
                if (report.stats.tasks_routed > 0) report.stats.tasks_routed--;
                owned.erase(owned.begin() + owned_idx);
                resolver_.rebind(&board_);
                RouteFailure f;
                f.net = pr.net_p;
                f.net_name = prep.net_p_name;
                f.a = tasks[ti].a;
                f.b = tasks[ti].b;
                f.reason = "materialization_failed:" + mat.reason;
                fill_pair_fields(f, tasks[ti], board_);
                f.blockers.push_back("pair_materialization:" + mat.reason);
                if (mat.has_gap_violation_at) {
                    f.blockers.push_back(
                        "gap_violation_at_mm=" +
                        std::to_string(nm_to_mm(mat.gap_violation_at.x)) + "," +
                        std::to_string(nm_to_mm(mat.gap_violation_at.y)));
                }
                f.ripup_attempts = rec.generations > 0 ? rec.generations : 1;
                f.modes_attempted = rec.modes_attempted;
                {
                    const Terminal* tta = board_.find_terminal(tasks[ti].a);
                    TraceRule rule = resolver_.traceRule(
                        pr.net_p, tta ? tta->layer : 0, kAnyRegion);
                    f.required_width_mm =
                        nm_to_mm(diffpair_occupied_width(board_, resolver_, pr, ctx));
                    f.width_source = "pair_corridor";
                    f.width_model = "pair_corridor";
                    WidthDetails wd = resolver_.widthDetails(
                        pr.net_p, tta ? tta->layer : 0, ctx);
                    f.copper_weight_oz = wd.copper_weight_oz;
                    f.temp_rise_c = wd.temp_rise_c;
                    f.blockers = attribute_blockers(board_, tasks[ti],
                                                    rule.pref_width_nm,
                                                    nullptr);
                    f.blockers.push_back("pair_materialization:" + mat.reason);
                }
                report.failures.push_back(std::move(f));
                {
                    // Companion entry for the N member (per-net queries).
                    RouteFailure g = f;
                    g.net = pr.net_n;
                    g.net_name = prep.net_n_name;
                    g.a = tasks[ti].pair_a_other;
                    g.b = tasks[ti].pair_b_other;
                    report.failures.push_back(std::move(g));
                }
                int ni = net_index(pr.net_p);
                if (ni >= 0) net_ok[ni] = 0;
                ni = net_index(pr.net_n);
                if (ni >= 0) net_ok[ni] = 0;
                prep.status = "MATERIALIZATION_FAILED:" + mat.reason;
                report.diffpairs.push_back(prep);
                continue;
            }
            // Atomic commit of both members, gated like epoch/escape copper:
            // materialization runs after the routing loop, so without this
            // check a corridor can be written that the verifier rejects.
            const std::size_t t_before = board_.traces.size();
            const std::size_t v_before = board_.vias.size();
            const std::size_t len_before = report.stats.length_nm;
            Rect mat_area{};
            bool mat_first = true;
            for (const auto& s : mat.traces_p) {
                const Rect sb = s.segment().bounds().expanded(s.width_nm / 2);
                mat_area = mat_first ? sb : rect_union(mat_area, sb);
                mat_first = false;
            }
            for (const auto& s : mat.traces_n) {
                const Rect sb = s.segment().bounds().expanded(s.width_nm / 2);
                mat_area = mat_first ? sb : rect_union(mat_area, sb);
                mat_first = false;
            }
            for (const auto& s : mat.traces_p) {
                prov_trace("pair", s);
                board_.traces.push_back(s);
            }
            for (const auto& s : mat.traces_n) {
                prov_trace("pair", s);
                board_.traces.push_back(s);
            }
            for (const auto& v : mat.vias_p) {
                prov_via("pair", v);
                board_.vias.push_back(v);
            }
            for (const auto& v : mat.vias_n) {
                prov_via("pair", v);
                board_.vias.push_back(v);
            }
            {
                BoardVerifier pair_gate;
                if (!mat_first &&
                    (pair_gate.has_local_violation(board_, resolver_, ctx,
                                                   pr.net_p, mat_area) ||
                     pair_gate.has_local_violation(board_, resolver_, ctx,
                                                   pr.net_n, mat_area))) {
                    board_.traces.resize(t_before);
                    board_.vias.resize(v_before);
                    report.stats.length_nm = len_before;
                    report.stats.via_count = static_cast<int>(board_.vias.size());
                    prep.status = "MATERIALIZATION_FAILED:illegal_overlap";
                    report.diffpairs.push_back(prep);
                    continue;
                }
            }
            OwnedRoute po;
            po.task = tasks[ti];
            po.task_pos = ti;
            po.traces.insert(po.traces.end(), mat.traces_p.begin(), mat.traces_p.end());
            po.traces.insert(po.traces.end(), mat.traces_n.begin(), mat.traces_n.end());
            po.vias.insert(po.vias.end(), mat.vias_p.begin(), mat.vias_p.end());
            po.vias.insert(po.vias.end(), mat.vias_n.begin(), mat.vias_n.end());
            po.epoch_committed = owned[owned_idx].epoch_committed;
            po.stable_epochs = owned[owned_idx].stable_epochs;
            po.is_escape_stub = false;
            po.is_pair_corridor = true;
            po.pair_id = pr.id;
            po.protection = owned[owned_idx].protection;
            owned[owned_idx] = po;
            resolver_.rebind(&board_);
            prep.materialized = true;
            prep.status = "MATERIALIZED";
            prep.length_p_mm = nm_to_mm(mat.length_p_nm);
            prep.length_n_mm = nm_to_mm(mat.length_n_nm);
            prep.skew_mm = nm_to_mm(mat.skew_nm);
            prep.worst_gap_err_mm = nm_to_mm(mat.worst_gap_err_nm);
            prep.has_gap_location = mat.has_gap_violation_at;
            prep.gap_x_mm = nm_to_mm(mat.gap_violation_at.x);
            prep.gap_y_mm = nm_to_mm(mat.gap_violation_at.y);
            prep.gap_layer = mat.traces_p.empty() ? 0 : mat.traces_p.front().layer;
            prep.via_pairs = (int)corr.center_vias.size();
            prep.vias_p = static_cast<int>(mat.vias_p.size());
            prep.vias_n = static_cast<int>(mat.vias_n.size());
            prep.via_mismatch.clear();
            report.diffpairs.push_back(prep);
        }
        // Recompute length/via stats from final ownership (corridor copper
        // replaced by materialized members; failures revoked theirs).
        report.stats.length_nm = 0;
        report.stats.via_count = 0;
        for (const auto& o : owned) {
            for (const auto& t : o.traces) report.stats.length_nm += euclid_len_nm(t.a, t.b);
            report.stats.via_count += (int)o.vias.size();
        }
        {
            int routed = 0;
            for (std::size_t i = 0; i < task_done.size(); ++i)
                if (task_done[i] && !task_superseded[i]) ++routed;
            int active = 0;
            for (char s : task_superseded)
                if (!s) ++active;
            report.stats.tasks_total = active;
            report.stats.tasks_routed = std::min(routed, active);
        }
    }

    // ---- Issue #15: post-route length/skew tuning ----
    // Dedicated LengthTuner stage, invoked ONLY after global routing
    // closure and #12 pair materialization above. Single-threaded
    // post-phase in (pair-id, net-id) order: deterministic across thread
    // counts. Each accepted transaction re-verifies the full BoardVerifier
    // gate; infeasible targets yield explicit diagnostics and leave
    // unrelated copper untouched. Committed tuning geometry is marked
    // tuning_exempt so #17 simplification/cleanup must not collapse it.
    {
        bool closed = true;
        for (std::size_t i = 0; i < tasks.size(); ++i) {
            if (!task_superseded[i] && !task_done[i]) {
                closed = false;
                break;
            }
        }
        const auto t_tuning_start = stage_now();
        LengthTuner tuner(&board_, &resolver_, &ctx, options_.tuning);
        report.tuning = tuner.run(closed);
        report.tuning.effective_threads = options_.threads > 0 ? options_.threads : 1;
        if (!report.tuning.tuned_nets.empty()) {
            for (auto& task : tasks) {
                bool touched = false;
                for (NetId n : report.tuning.tuned_nets) {
                    if (task.net == n || task.pair_other_net == n) {
                        touched = true;
                        break;
                    }
                }
                if (touched) task.tuning_exempt = true;
            }
            resolver_.rebind(&board_);
            // Recompute copper stats from committed geometry (tuning adds
            // trace length without new tasks/vias).
            report.stats.length_nm = 0;
            for (const auto& t : board_.traces)
                report.stats.length_nm += euclid_len_nm(t.a, t.b);
            report.stats.via_count = static_cast<int>(board_.vias.size());
        }
        ms_materialize = stage_ms(t_materialize_start, t_tuning_start);
        ms_tuning = stage_ms(t_tuning_start, stage_now());
    }

    report.stats.epochs_count = static_cast<int>(report.epochs.size());
    report.stats.threads_used = threads_used_max;

    // Issue #16: plane-access report from committed ownership. Each routed
    // plane task contributes its chosen plane/layer/island, entry geometry,
    // via bundle size and current-capacity margin. Sorted by (net,
    // terminal) so identical inputs hash identically.
    report.plane_access.clear();
    for (const auto& o : owned) {
        if (!o.task.has_plane_target) continue;
        PlaneAccessInfo p;
        p.net = o.task.net;
        const NetInfo* ninfo = board_.find_net(o.task.net);
        p.net_name = ninfo ? ninfo->name : "?";
        p.terminal = o.task.a;
        p.plane_id = o.task.plane_id;
        p.plane_layer = o.task.plane_layer;
        p.island = o.task.plane_island;
        p.entry = o.task.plane_point;
        p.via_count = static_cast<int>(o.vias.size());
        bool dummy = false;
        p.required_current_a =
            ninfo ? resolver_.current().effective_current(*ninfo, board_.defaults, dummy)
                  : 0.0;
        if (!o.vias.empty()) {
            p.via_style = o.vias.front().via_class;
            ViaStyle st;
            if (!p.via_style.empty() && resolver_.lookup_via_style(p.via_style, st)) {
                p.via_capacity_a =
                    st.max_current_a * std::max(1, static_cast<int>(o.vias.size()));
            }
        } else {
            // Direct same-layer copper entry: no via bottleneck.
            p.via_style = "direct_copper";
            p.via_capacity_a = p.required_current_a;
        }
        p.current_margin_a = p.via_capacity_a - p.required_current_a;
        report.plane_access.push_back(p);
    }
    std::sort(report.plane_access.begin(), report.plane_access.end(),
              [](const PlaneAccessInfo& a, const PlaneAccessInfo& b) {
                  if (a.net != b.net) return a.net < b.net;
                  return a.terminal < b.terminal;
              });

    // Issue #11: per-net controlled-impedance resolutions for the report.
    // Only nets with targets appear; deterministic net-id order.
    report.impedance.clear();
    for (const auto& net : board_.nets) {
        if (!resolver_.impedance().has_target(net)) continue;
        report.impedance.push_back(resolver_.impedanceResolution(net.id, ctx));
    }

    // Failures for everything left unrouted.
    const auto t_attribution_start = stage_now();
    // B5: memoize the endpoint pin-density scan per task midpoint. The
    // count depends only on (midpoint, terminals); terminals are fixed for
    // the whole attribution loop, so repeated midpoints share one
    // O(terminals) scan. Values are identical to the inline scan.
    std::map<std::pair<Coord, Coord>, int> pin_density_cache;
    for (std::size_t i = 0; i < tasks.size(); ++i) {
        if (task_done[i]) continue;
        if (task_superseded[i]) continue;
        const ConnectionTask& task = tasks[i];
        bool already = false;
        for (const auto& f : report.failures) {
            if (f.net == task.net && ((f.a == task.a && f.b == task.b) ||
                                      (f.a == task.b && f.b == task.a))) {
                already = true;
                break;
            }
        }
        if (already) continue;
        RouteFailure f;
        f.net = task.net;
        const NetInfo* n = board_.find_net(task.net);
        f.net_name = n ? n->name : "?";
        f.a = task.a;
        f.b = task.b;
        fill_plane_fields(f, task);
        fill_pair_fields(f, task, board_);
        auto it = last_attempt.find(attempt_key(task));
        const CandidateRoute* last = it != last_attempt.end() ? &it->second : nullptr;
        // Issue #43: an unfinished task on a run whose clock ran out was never given a
        // fair attempt, so `timeout` is the honest reason -- not "unattempted"
        // (which implies the scheduler starved it) and not "unreachable" (which
        // claims the geometry is impossible). The greedy loop now yields to
        // recovery rather than clearing `remaining`, so this attribution is what
        // reports the deadline.
        //
        // ONLY when there was no attempt at all: a task that was genuinely
        // searched and failed keeps its real diagnosis (expansions, frontier,
        // fallback reason), because that evidence is what the next fix is built
        // from. Blanket-labelling every leftover "timeout" would throw it away.
        if (timed_out && !last) {
            f.reason = "timeout";
            report.failures.push_back(std::move(f));
            int ni = net_index(task.net);
            if (ni >= 0) net_ok[ni] = 0;
            continue;
        }
        if (!last) {
            f.reason = "unattempted";
            // A task whose pad could not escape has a definitive cause; say
            // so instead of reporting a vague "unattempted".
            auto ea = escape_infeasible_reason.find(task.a);
            auto eb = escape_infeasible_reason.find(task.b);
            if (ea != escape_infeasible_reason.end() ||
                eb != escape_infeasible_reason.end()) {
                f.reason = "escape_infeasible";
                f.best_partial = "pad escape infeasible: " +
                                 (ea != escape_infeasible_reason.end()
                                      ? ea->second
                                      : eb->second);
            }
            if (n) {
                bool dummy = false;
                f.required_current_a =
                    resolver_.current().effective_current(*n, board_.defaults, dummy);
                auto ordered = ViaBundlePlanner::ordered_styles(
                    resolver_, task.net,
                    LayerSpan{board_.layers.front().id, board_.layers.back().id});
                if (!ordered.empty()) {
                    f.via_style = ordered.front().name;
                    f.vias_required =
                        ViaBundlePlanner::required_count(resolver_, ordered.front(),
                                                         task.net);
                }
            }
        } else if (last && !last->found) {
            f.reason = last->fail_reason.empty() ? "unreachable" : last->fail_reason;
            if (f.reason == "budget_exhausted") budget_hit = true;
            f.expansions = last->expansions;
            fill_hierarchy_fields(f, last);
            f.required_current_a = last->required_current_a;
            f.via_style = last->via_style;
            f.vias_required = last->vias_required;
            f.via_reason = last->via_reason;
            f.frontier = diagnose_task(task, *last);
            f.has_frontier = true;
        } else if (last && last->found) {
            f.reason = "conflict";
            fill_hierarchy_fields(f, last);
            f.required_current_a = last->required_current_a;
            f.via_style = last->via_style;
            f.vias_required = last->vias_required;
            f.via_reason = last->via_reason;
            f.frontier = diagnose_task(task, *last);
            f.has_frontier = true;
        } else {
            f.reason = "unreachable";
        }
        // If recovery ran but this task stayed unrouted, record attempts.
        auto rk = std::make_pair(task.net, std::make_pair(std::min(task.a, task.b),
                                                          std::max(task.a, task.b)));
        auto rit = ripup_attempts.find(rk);
        f.ripup_attempts = rit != ripup_attempts.end() ? rit->second : (rec.generations > 0 ? 1 : 0);
        f.modes_attempted = rec.modes_attempted;
        // Prompt 5 agent-stable attribution: endpoints, density, attempts.
        {
            const Terminal* ta = board_.find_terminal(task.a);
            const Terminal* tb = board_.find_terminal(task.b);
            if (ta) {
                f.src_component = ta->component;
                f.src_pin = ta->pin;
            }
            if (tb) {
                f.dst_component = tb->component;
                f.dst_pin = tb->pin;
            }
            int depth = -1;
            auto da = escape_centre_depth.find(task.a);
            if (da != escape_centre_depth.end()) depth = std::max(depth, da->second);
            auto db = escape_centre_depth.find(task.b);
            if (db != escape_centre_depth.end()) depth = std::max(depth, db->second);
            f.centre_depth = depth;
            // Endpoint pin density: terminals within 5 mm of the task
            // midpoint, per mm^2. Deterministic, integer-geometry based.
            if (ta && tb) {
                Coord mx = (ta->pos.x + tb->pos.x) / 2;
                Coord my = (ta->pos.y + tb->pos.y) / 2;
                auto mkey = std::make_pair(mx, my);
                auto mhit = pin_density_cache.find(mkey);
                int n;
                if (mhit != pin_density_cache.end()) {
                    n = mhit->second;
                } else {
                    Coord r = mm_to_nm(5.0);
                    __int128 r2 = (__int128)r * r;
                    n = 0;
                    for (const auto& t : board_.terminals) {
                        __int128 dx = (__int128)t.pos.x - mx;
                        __int128 dy = (__int128)t.pos.y - my;
                        if (dx * dx + dy * dy <= r2) n++;
                    }
                    pin_density_cache[mkey] = n;
                }
                f.pin_density = n / (3.14159265358979 * 25.0);
            }
            auto cit = attempt_counts.find(attempt_key(task));
            // Count actual worker invocations, including speculative recovery
            // branches. Rip-up move count remains separately available above.
            f.candidate_count = cit != attempt_counts.end() ? cit->second : 0;
            for (const auto& l : board_.layers) f.attempted_layers.push_back(l.id);
            for (const auto& vs :
                 resolver_.allowedVias(task.net, LayerSpan{board_.layers.front().id,
                                                          board_.layers.back().id}))
                f.attempted_via_classes.push_back(vs.name);
            if (f.has_frontier) {
                char buf[128];
                std::snprintf(buf, sizeof(buf), "frontier_gap_mm=%.4f expansions=%lld",
                              nm_to_mm(f.frontier.closest_goal_dist_nm),
                              (long long)f.expansions);
                f.best_partial = buf;
            } else if (!last) {
                f.best_partial = "unattempted: no worker candidate produced";
            } else {
                f.best_partial = "candidate_rejected_by_arbiter";
            }
        }
        const Terminal* ta = board_.find_terminal(task.a);
        TraceRule rule = resolver_.traceRule(
            task.net, ta ? ta->layer : 0, kAnyRegion);
        f.required_width_mm = nm_to_mm(rule.pref_width_nm);
        f.width_source = rule.width_source;
        f.width_model = rule.width_source;
        if (task.is_pair_corridor) {
            // Issue #12: report the atomic envelope, not one member.
            for (const auto& pr : board_.diffpairs) {
                if (pr.id == task.pair_id) {
                    f.required_width_mm =
                        nm_to_mm(diffpair_occupied_width(board_, resolver_, pr, ctx));
                    f.width_source = "pair_corridor";
                    f.width_model = "pair_corridor";
                    break;
                }
            }
        }
        {
            WidthDetails wd = resolver_.widthDetails(task.net, ta ? ta->layer : 0, ctx);
            f.width_model = wd.model;
            f.copper_weight_oz = wd.copper_weight_oz;
            f.temp_rise_c = wd.temp_rise_c;
        }
        // Issue #11: controlled-impedance accounting on every failure so
        // agents see target/selection/error/conflict without extra calls.
        if (const NetInfo* fn = board_.find_net(task.net);
            fn && resolver_.impedance().has_target(*fn)) {
            ImpedanceResolution zir = resolver_.impedanceResolution(task.net, ctx);
            f.has_impedance = true;
            f.target_impedance_ohms = zir.target_ohms;
            f.impedance_tolerance_pct = zir.tolerance_frac * 100.0;
            f.impedance_layer = zir.selected_layer;
            f.impedance_width_mm = nm_to_mm(zir.selected_width_nm);
            f.impedance_model = zir.selected_model;
            f.estimated_impedance_ohms = zir.estimated_ohms;
            f.impedance_error_pct = zir.rel_error * 100.0;
            f.impedance_conflict = zir.conflict;
            f.impedance_detail = zir.conflict_detail;
            if (zir.conflict && f.reason != "impedance_current_conflict" &&
                f.reason != "impedance_infeasible") {
                f.blockers.push_back("impedance_current_conflict:" +
                                     zir.conflict_detail);
            }
        }
        f.blockers = attribute_blockers(board_, task, rule.pref_width_nm, last);
        // Issue #1: carry unresolved escape records into the route report so
        // agents see why a dense pad never escaped. Prevents silent bypass:
        // a shallower pad's success never erases a deeper pad's record
        // (escape_stage.unresolved_* is authoritative and append-only).
        auto ea = escape_infeasible_reason.find(task.a);
        if (ea != escape_infeasible_reason.end())
            f.blockers.push_back("escape_infeasible:" + ea->second);
        auto eb = escape_infeasible_reason.find(task.b);
        if (eb != escape_infeasible_reason.end() && eb->first != task.a)
            f.blockers.push_back("escape_infeasible:" + eb->second);
        report.failures.push_back(std::move(f));
        int ni = net_index(task.net);
        if (ni >= 0) net_ok[ni] = 0;
        // Issue #12: a corridor failure strands both members.
        if (task.is_pair_corridor) {
            ni = net_index(task.pair_other_net);
            if (ni >= 0) net_ok[ni] = 0;
        }
    }

    for (char ok : net_ok)
        if (ok) report.stats.nets_routed++;

    report.connected_terminals = 0;
    for (const auto& net : board_.nets) {
        if (distinct_pad_count(board_, net) < 2) {
            report.connected_terminals += static_cast<int>(net.terminals.size());
            continue;
        }
        bool all_ok = true;
        for (std::size_t i = 0; i < tasks.size(); ++i) {
            if (task_superseded[i]) continue;
            // Issue #12: pair members share their corridor task.
            bool covers = tasks[i].net == net.id ||
                          (tasks[i].is_pair_corridor &&
                           tasks[i].pair_other_net == net.id);
            if (!covers || task_done[i]) continue;
            all_ok = false;
            break;
        }
        if (all_ok) report.connected_terminals += static_cast<int>(net.terminals.size());
    }

    auto t1 = std::chrono::steady_clock::now();
    report.stats.time_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
    report.hotspots = congestion.hotspots();
    // S7: single final hash — deferred until after the optimizer stage
    // below. Neither status classification nor the verifier gate consumes
    // board_hash/state_hash, so hashing once at the end is identical and
    // saves a full copper+task rescan on COMPLETE boards. Per-epoch report
    // JSON stays lazy: EpochInfo JSON is built once per epoch for the
    // final log, and progress NDJSON only when a callback is set.

    if (report.failures.empty()) {
        report.status = "COMPLETE";
    } else if (timed_out) {
        report.status = "TIMEOUT";
    } else if (budget_hit) {
        report.status = "BUDGET_EXHAUSTED";
    } else {
        report.status = "INCOMPLETE";
    }
    report.result_category = result_category(report.status);
    ms_attribution = stage_ms(t_attribution_start, stage_now());
    // Issue #2: independently verify committed copper before returning
    // COMPLETE. Bookkeeping alone must never declare success.
    // Issue #13: the route JSON pair entries carry verifier-measured values
    // (lengths/skew/gap/location/vias from committed copper, not router
    // metadata) so post-cleanup constraint drift is visible. A verifier
    // pair failure downgrades a MATERIALIZED entry and the gate above
    // already refused COMPLETE.
    {
        BoardVerifier verifier;
        const auto t_verify_start = stage_now();
        VerifyResult vr = verifier.verify(board_, resolver_, ctx);
        ms_verify = stage_ms(t_verify_start, stage_now());
        for (auto& prep : report.diffpairs) {
            for (const auto& vd : vr.pairs) {
                if (vd.pair_id != prep.pair_id) continue;
                prep.length_p_mm = vd.length_p_mm;
                prep.length_n_mm = vd.length_n_mm;
                prep.skew_mm = vd.skew_mm;
                prep.worst_gap_err_mm = vd.worst_gap_err_mm;
                prep.has_gap_location = vd.has_gap_location;
                prep.gap_x_mm = vd.gap_x_mm;
                prep.gap_y_mm = vd.gap_y_mm;
                prep.gap_layer = vd.gap_layer;
                prep.vias_p = vd.vias_p;
                prep.vias_n = vd.vias_n;
                prep.via_mismatch = vd.via_mismatch;
                if (!vd.ok && prep.status == "MATERIALIZED")
                    prep.status = "VERIFIER_FAILED:" + vd.status;
                else if (!vd.ok && prep.status.rfind("MATERIALIZATION_FAILED",
                                                     0) != 0 &&
                           prep.status.rfind("CORRIDOR_FAILED", 0) != 0 &&
                           prep.status.rfind("VERIFIER_FAILED", 0) != 0)
                    prep.status = "VERIFIER_FAILED:" + vd.status;
                break;
            }
        }
        apply_verifier_gate(report, vr);
    }
    // Prompt 5: transactional cleanup optimizer. Runs ONLY after complete
    // legal connectivity (engine + independent verifier agree). Every
    // transform re-verifies and reverts on harm; stats/hashes refresh after.
    const auto t_optimizer_start = stage_now();
    if (report.status == "COMPLETE" && report.verification.ok) {
        OptimizerOptions oo = options_.optimizer;
        // Phase 3 item 19: strategy "straighten": true enables the pass.
        oo.straighten = oo.straighten || options_.strategy_straighten;
        // Phase 3 item 24: strategy "via_miser": true selects Via Miser mode.
        oo.via_miser = oo.via_miser || options_.strategy_via_miser;
        // Phase 3 item 20: strategy "orthogonal": true enables corner miters.
        oo.orthogonal = oo.orthogonal || options_.strategy_orthogonal;
        // Phase 3 item 18: strategy "clean_pad_entries": true enables the pass.
        oo.clean_pad_entries =
            oo.clean_pad_entries || options_.strategy_clean_pad_entries;
        // Phase 3 items 22/23: hug / spread packing.
        oo.hug = oo.hug || options_.strategy_hug;
        oo.spread = oo.spread || options_.strategy_spread;
        // Bound optimizer scratch by the router memory budget.
        oo.max_candidates = std::min<std::size_t>(
            oo.max_candidates, options_.memory_budget_bytes / (4 * options_.per_task_bytes));
        if (oo.max_candidates < 8) oo.max_candidates = 8;
        CleanupOptimizer opt(&board_, &resolver_, ctx, oo);
        report.optimizer = opt.run();
        resolver_.rebind(&board_);
        if (report.optimizer.ran) {
            report.stats.length_nm = 0;
            for (const auto& s : board_.traces)
                report.stats.length_nm += euclid_len_nm(s.a, s.b);
            report.stats.via_count = static_cast<int>(board_.vias.size());
            BoardVerifier recheck;
            VerifyResult vr2 = recheck.verify(board_, resolver_, ctx);
            apply_verifier_gate(report, vr2);
            for (auto& f : report.failures) f.category = report.result_category;
        }
    } else {
        report.optimizer.enabled = options_.optimizer.enabled;
        report.optimizer.gate_reason =
            std::string("gated: status=") + report.status +
            (report.verification.ok ? "" : " (verifier not ok)");
    }
    // S7: the single final hash (covers both optimizer-ran and gated-off
    // paths; verifier gating semantics above are unchanged).
    ms_optimizer = stage_ms(t_optimizer_start, stage_now());
    const auto t_hash_start = stage_now();
    report.board_hash = geometry_hash(board_);
    report.state_hash = state_hash128(board_, tasks, remaining);
    ms_hash = stage_ms(t_hash_start, stage_now());
    if (options_.progress) {
        JsonValue done = JsonValue::object();
        done["event"] = "done";
        done["status"] = report.status;
        done["result_category"] = report.result_category;
        done["board_hash"] = report.board_hash;
        done["state_hash"] = report.state_hash.to_hex();
        done["connected_terminals"] = static_cast<double>(report.connected_terminals);
        done["remaining_terminals"] =
            static_cast<double>(report.total_terminals - report.connected_terminals);
        options_.progress(done);
    }
    (void)options_.seed;
    if (options_.time_stages) {
        const SparseBuildPhases gbp = sparse_graph_build_phases();
        std::fprintf(
            stderr,
            "{\"event\":\"stage_timings\",\"escape_ms\":%.3f,"
            "\"taskgen_ms\":%.3f,\"batch_ms\":%.3f,\"workers_ms\":%.3f,"
            "\"arbiter_ms\":%.3f,\"recovery_ms\":%.3f,"
            "\"materialize_ms\":%.3f,\"tuning_ms\":%.3f,"
            "\"attribution_ms\":%.3f,\"verify_ms\":%.3f,"
            "\"optimizer_ms\":%.3f,\"hash_ms\":%.3f,"
            "\"guide_ms\":%.3f,\"graph_ms\":%.3f,\"soft_ms\":%.3f,"
            "\"astar_ms\":%.3f,\"fill_ms\":%.3f,\"task_calls\":%lld,"
            "\"pre_density_ms\":%.3f,\"pre_tasks_ms\":%.3f,\"pre_depth_ms\":%.3f,"
            "\"pre_diff_ms\":%.3f,\"pre_corr_ms\":%.3f,"
            "\"arb_commit_ms\":%.3f,\"arb_gate_ms\":%.3f,"
            "\"arb_regen_ms\":%.3f,"
            "\"gb_obstacles_ms\":%.3f,\"gb_bases_ms\":%.3f,"
            "\"gb_nodes_ms\":%.3f,\"gb_edges_ms\":%.3f,"
            "\"gb_via_ms\":%.3f,\"gb_final_ms\":%.3f,\"gb_calls\":%lld,"
            "\"gb_nodes_total\":%lld,\"gb_edges_total\":%lld,"
            "\"gb_aligned_edges\":%lld,\"gb_knn_edges\":%lld,\"gb_via_edges\":%lld,"
            "\"threads\":%d,\"epochs\":%d,\"tasks_total\":%d}\n",
            ms_escape, ms_taskgen, ms_batch, ms_workers, ms_arbiter,
            ms_recovery, ms_materialize, ms_tuning, ms_attribution,
            ms_verify, ms_optimizer, ms_hash,
            phase_timing.guidance_ns.load(std::memory_order_relaxed) / 1e6,
            phase_timing.build_ns.load(std::memory_order_relaxed) / 1e6,
            phase_timing.soft_ns.load(std::memory_order_relaxed) / 1e6,
            phase_timing.astar_ns.load(std::memory_order_relaxed) / 1e6,
            phase_timing.materialize_ns.load(std::memory_order_relaxed) / 1e6,
            static_cast<long long>(
                phase_timing.calls.load(std::memory_order_relaxed)),
            ms_pre_density, ms_pre_tasks, ms_pre_depth, ms_pre_diff, ms_pre_corr,
            ms_arb_commit, ms_arb_gate, ms_arb_regen,
            gbp.obstacles_ns / 1e6, gbp.bases_ns / 1e6, gbp.nodes_ns / 1e6,
            gbp.edges_ns / 1e6, gbp.via_ns / 1e6, gbp.finalize_ns / 1e6,
            static_cast<long long>(gbp.calls),
            static_cast<long long>(gbp.nodes_total),
            static_cast<long long>(gbp.edges_total),
            static_cast<long long>(gbp.aligned_edges),
            static_cast<long long>(gbp.knn_edges),
            static_cast<long long>(gbp.via_edges), effective_threads,
            static_cast<int>(report.epochs.size()), report.stats.tasks_total);
    }
    return report;
}

}  // namespace copperline
