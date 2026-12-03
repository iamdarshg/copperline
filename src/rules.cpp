#include "router/rules.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace copperline {

Coord WidthClassModel::evaluate(const NetInfo& net, const BoardDefaults& def,
                                const ElectricalContext& ctx) const {
    if (net.width_class.empty()) return -1;
    auto it = classes_.find(net.width_class);
    if (it == classes_.end()) return -1;
    // Width classes carry their own current ceiling (issue #5): a class whose
    // max_current_a sits below the net's design current must not be selected.
    // Current still flows from the net so that reporting stays honest; nets
    // without stated current fall back to the board default.
    double current = def.default_current_a;
    if (net.has_peak) current = net.peak_a;
    else if (net.has_current) current = net.current_a;
    (void)ctx;
    if (current > it->second.max_current_a) return -1;
    return it->second.min_width_nm;
}

IpcEstimateModel::IpcEstimateModel(double mm_per_amp, double min_mm, double max_mm)
    : mm_per_amp_(mm_per_amp), min_nm_(mm_to_nm(min_mm)), max_nm_(mm_to_nm(max_mm)) {}

Coord IpcEstimateModel::evaluate(const NetInfo& net, const BoardDefaults& def,
                                  const ElectricalContext&) const {
    if (!enabled) return -1;
    // Absent current metadata means board defaults (spec): the estimator must
    // not invent current from the default. It only scales stated current.
    if (!net.has_peak && !net.has_current) return -1;
    (void)def;
    double current = net.has_peak ? net.peak_a : net.current_a;
    if (current <= 0) return -1;
    Coord w = mm_to_nm(current * mm_per_amp_);
    return std::clamp(w, min_nm_, max_nm_);
}

// ---- IPC-2221 ampacity model (issue #7) ----

namespace {

// IPC-2221 section 6.2 constants: I = k * dT^0.44 * A^0.725.
constexpr double kAmpacityKExternal = 0.048;
constexpr double kAmpacityKInternal = 0.024;
constexpr double kAmpacityExpB = 0.44;
constexpr double kAmpacityExpC = 0.725;
constexpr double kMilsPerOz = 1.37;   // 1 oz Cu ~= 1.37 mil ~= 34.8 um
constexpr double kMmPerMil = 0.0254;

}  // namespace

AmpacityModel::AmpacityModel(double min_mm, double max_mm)
    : min_nm_(mm_to_nm(min_mm)), max_nm_(mm_to_nm(max_mm)) {}

double AmpacityModel::width_mm_for(double current_a, double copper_oz, double temp_rise_c,
                                   bool internal) {
    if (current_a <= 0 || copper_oz <= 0 || temp_rise_c <= 0) return -1.0;
    double k = internal ? kAmpacityKInternal : kAmpacityKExternal;
    double area_sq_mils =
        std::pow(current_a / (k * std::pow(temp_rise_c, kAmpacityExpB)), 1.0 / kAmpacityExpC);
    double width_mils = area_sq_mils / copper_mils(copper_oz);
    return width_mils * kMmPerMil;
}

Coord AmpacityModel::evaluate_for(double current_a, double copper_oz, double temp_rise_c,
                                  bool internal) const {
    double w_mm = width_mm_for(current_a, copper_oz, temp_rise_c, internal);
    if (w_mm < 0) return -1;
    return std::clamp(mm_to_nm(w_mm), min_nm_, max_nm_);
}

Coord AmpacityModel::evaluate(const NetInfo& net, const BoardDefaults& def,
                              const ElectricalContext& ctx) const {
    if (!enabled) return -1;
    // Same honesty rule as the legacy model: only stated current is scaled.
    if (!net.has_peak && !net.has_current) return -1;
    double current = net.has_peak ? net.peak_a : net.current_a;
    if (current <= 0) return -1;
    double oz = ctx.copper_weight_oz > 0 ? ctx.copper_weight_oz : def.copper_weight_oz;
    double dt = ctx.temp_rise_c > 0 ? ctx.temp_rise_c : def.temp_rise_c;
    return evaluate_for(current, oz, dt, /*internal=*/false);
}

CurrentCapacitySystem::CurrentCapacitySystem() : classes_(std::map<std::string, WidthClass>()) {}

void CurrentCapacitySystem::set_classes(std::map<std::string, WidthClass> classes) {
    classes_ = WidthClassModel(std::move(classes));
}

double CurrentCapacitySystem::effective_current(const NetInfo& net, const BoardDefaults& def,
                                                bool& default_used) const {
    default_used = false;
    if (net.has_peak) return net.peak_a;
    if (net.has_current) return net.current_a;
    default_used = true;
    return def.default_current_a;
}

bool CurrentCapacitySystem::ampacity_enabled() const {
    if (!ampacity_.enabled) return false;
    // The ampacity model is the default inferred estimator. An explicit
    // legacy "ipc" sidecar block (without a companion "ampacity" block)
    // keeps selecting the legacy linear model for backward compatibility.
    if (has_ipc_config_ && !has_ampacity_config_) return false;
    return true;
}

double CurrentCapacitySystem::effective_temp_rise(const Board& board,
                                                  const ElectricalContext& ctx) const {
    if (ctx.temp_rise_c > 0) return ctx.temp_rise_c;
    if (thermal_temp_c_ > 0) return thermal_temp_c_;
    return board.defaults.temp_rise_c;
}

double CurrentCapacitySystem::effective_copper_oz(const Board& board, LayerId layer,
                                                   const ElectricalContext& ctx) const {
    for (const auto& l : board.layers) {
        if (l.id == layer && l.copper_weight_oz > 0) return l.copper_weight_oz;
    }
    if (ctx.copper_weight_oz > 0) return ctx.copper_weight_oz;
    if (thermal_copper_oz_ > 0) return thermal_copper_oz_;
    return board.defaults.copper_weight_oz;
}

bool CurrentCapacitySystem::effective_internal(const Board& board, LayerId layer) const {
    for (const auto& l : board.layers) {
        if (l.id != layer) continue;
        if (l.has_internal_flag) return l.is_internal;
    }
    if (board.layers.size() <= 2) return false;
    // Stackup inference: the first/last entries are the outer (external)
    // copper; anything sandwiched between them is internal.
    if (!board.layers.empty() &&
        (layer == board.layers.front().id || layer == board.layers.back().id))
        return false;
    for (const auto& l : board.layers) {
        if (l.id == layer) return true;  // known middle layer
    }
    return false;  // unknown layer: conservative external assumption
}

ElectricalContext CurrentCapacitySystem::default_context(const Board& board) const {
    ElectricalContext ctx;
    ctx.temp_rise_c = effective_temp_rise(board, ctx);
    // Copper is layer-dependent; report the board-level fallback here and
    // let effective_copper_oz() refine per layer.
    ctx.copper_weight_oz =
        thermal_copper_oz_ > 0 ? thermal_copper_oz_ : board.defaults.copper_weight_oz;
    return ctx;
}

WidthDetails CurrentCapacitySystem::width_details(const NetInfo& net, const Board& board,
                                                  LayerId layer,
                                                  const ElectricalContext& ctx) const {
    WidthDetails d;
    bool def_used = false;
    d.current_a = effective_current(net, board.defaults, def_used);
    d.default_current_used = def_used;
    d.temp_rise_c = effective_temp_rise(board, ctx);
    d.copper_weight_oz = effective_copper_oz(board, layer, ctx);
    d.internal_layer = effective_internal(board, layer);

    Coord w = explicit_.evaluate(net, board.defaults, ctx);
    if (w >= 0) {
        d.model = "explicit";
        d.width_nm = w;
        return d;
    }
    w = classes_.evaluate(net, board.defaults, ctx);
    if (w >= 0) {
        d.model = "width_class";
        d.width_nm = w;
        return d;
    }
    if (ampacity_enabled()) {
        if (net.has_peak || net.has_current) {
            double current = net.has_peak ? net.peak_a : net.current_a;
            if (current > 0) {
                d.model = "ampacity";
                d.width_nm = ampacity_.evaluate_for(current, d.copper_weight_oz, d.temp_rise_c,
                                                   d.internal_layer);
                return d;
            }
        }
    } else {
        w = ipc_.evaluate(net, board.defaults, ctx);
        if (w >= 0) {
            d.model = "ipc_estimate";
            d.width_nm = w;
            return d;
        }
    }
    d.model = "board_default";
    // Hard minimum, NOT the interactive default. KiCad's net-class
    // `track_width` is only the width its interactive router starts at; the
    // DRC constraint is design_settings.rules.min_track_width, which real
    // boards routinely set below it (0.08mm vs a 0.10mm class default on the
    // dev board, 0.10 vs 0.15 on the SDR). Enforcing the interactive default
    // as a minimum reported thousands of phantom width violations on boards
    // KiCad's own DRC passes clean. The router still PREFERS wider copper --
    // that is `pref_width`, not this.
    d.width_nm = board.defaults.min_track_width_nm > 0
                     ? board.defaults.min_track_width_nm
                     : board.defaults.trace_width_nm;
    return d;
}

Coord CurrentCapacitySystem::required_min_width(const NetInfo& net, const BoardDefaults& def,
                                                 const ElectricalContext& ctx,
                                                 std::string& source) const {
    Coord w = explicit_.evaluate(net, def, ctx);
    if (w >= 0) {
        source = "explicit";
        return w;
    }
    w = classes_.evaluate(net, def, ctx);
    if (w >= 0) {
        source = "width_class";
        return w;
    }
    if (ampacity_enabled()) {
        w = ampacity_.evaluate(net, def, ctx);
        if (w >= 0) {
            source = "ampacity";
            return w;
        }
    } else {
        w = ipc_.evaluate(net, def, ctx);
        if (w >= 0) {
            source = "ipc_estimate";
            return w;
        }
    }
    source = "board_default";
    // See width_details(): the hard DRC floor, not the interactive default.
    return def.min_track_width_nm > 0 ? def.min_track_width_nm : def.trace_width_nm;
}

Coord CurrentCapacitySystem::required_min_width(const NetInfo& net, const Board& board,
                                                 LayerId layer, const ElectricalContext& ctx,
                                                 std::string& source) const {
    WidthDetails d = width_details(net, board, layer, ctx);
    source = d.model;
    return d.width_nm;
}

bool CurrentCapacitySystem::neckdown_legal(const NetInfo& net, Coord neck_width_nm,
                                           Coord length_nm, const BoardDefaults& def,
                                           const ElectricalContext& ctx) const {
    std::string source;
    Coord required = required_min_width(net, def, ctx, source);
    if (neck_width_nm >= required) return true;  // not actually a neckdown
    if (!net.allow_neckdown) return false;       // never invent narrowing
    if (neck_width_nm < net.neck_width_nm) return false;
    if (net.neck_max_len_nm > 0 && length_nm > net.neck_max_len_nm) return false;
    return true;
}

bool CurrentCapacitySystem::neckdown_legal(const NetInfo& net, Coord neck_width_nm,
                                           Coord length_nm, const Board& board,
                                           LayerId layer,
                                           const ElectricalContext& ctx) const {
    std::string source;
    Coord required = required_min_width(net, board, layer, ctx, source);
    if (neck_width_nm >= required) return true;  // not actually a neckdown
    if (!net.allow_neckdown) return false;       // never invent narrowing
    if (neck_width_nm < net.neck_width_nm) return false;
    if (net.neck_max_len_nm > 0 && length_nm > net.neck_max_len_nm) return false;
    return true;
}

bool CurrentCapacitySystem::via_style_ok(const ViaStyle& style, const NetInfo& net,
                                         const BoardDefaults& def,
                                         const ElectricalContext&) const {
    bool dummy = false;
    double i = effective_current(net, def, dummy);
    return i <= style.max_current_a;
}

int CurrentCapacitySystem::vias_required(const ViaStyle& style, const NetInfo& net,
                                         const BoardDefaults& def,
                                         const ElectricalContext&) const {
    bool dummy = false;
    double i = effective_current(net, def, dummy);
    if (style.max_current_a <= 0) return 1;
    return std::max(1, static_cast<int>(std::ceil(i / style.max_current_a)));
}

// ---- Controlled-impedance models (issue #11) ----

double MicrostripModel::estimate_ohms(double w_mm, double h_mm, double er,
                                      double t_mm) const {
    if (w_mm <= 0 || h_mm <= 0 || er <= 0 || t_mm < 0) return -1.0;
    double denom = 0.8 * w_mm + t_mm;
    if (denom <= 0) return -1.0;
    double arg = 5.98 * h_mm / denom;
    if (arg <= 1.0) return -1.0;  // outside the approximation's domain
    return 87.0 / std::sqrt(er + 1.41) * std::log(arg);
}

double StriplineModel::estimate_ohms(double w_mm, double h_mm, double er,
                                     double t_mm) const {
    if (w_mm <= 0 || h_mm <= 0 || er <= 0 || t_mm < 0) return -1.0;
    double b_mm = 2.0 * h_mm;  // symmetric plane spacing
    double denom = 0.8 * w_mm + t_mm;
    if (denom <= 0) return -1.0;
    double arg = 1.9 * b_mm / denom;
    if (arg <= 1.0) return -1.0;
    return 60.0 / std::sqrt(er) * std::log(arg);
}

ImpedanceSystem::ImpedanceSystem()
    : min_nm_(mm_to_nm(0.05)), max_nm_(mm_to_nm(5.0)) {}

double ImpedanceSystem::tolerance_for(const NetInfo& net) const {
    if (net.has_impedance_tolerance) return net.impedance_tolerance_frac;
    return default_tolerance_frac_;
}

const ImpedanceModel& ImpedanceSystem::model_for_name(const std::string& name) const {
    if (name == "stripline") return stripline_;
    return microstrip_;
}

namespace {

// Outer stackup layers (first/last entries) are microstrip; sandwiched
// layers are stripline. Mirrors the ampacity internal/external inference.
bool stackup_is_outer(const Board& board, LayerId layer) {
    if (board.layers.size() <= 2) return true;
    if (!board.layers.empty() &&
        (layer == board.layers.front().id || layer == board.layers.back().id))
        return true;
    return false;
}

const Layer* find_layer(const Board& board, LayerId layer) {
    for (const auto& l : board.layers)
        if (l.id == layer) return &l;
    return nullptr;
}

}  // namespace

std::string ImpedanceSystem::model_name_for(const Board& board,
                                            const Layer& layer) const {
    if (!model_override_.empty()) return model_override_;
    if (!layer.impedance_model.empty()) return layer.impedance_model;
    return stackup_is_outer(board, layer.id) ? "microstrip" : "stripline";
}

bool ImpedanceSystem::layer_eligible(const Board& board, const NetInfo& net,
                                     const Layer& layer) const {
    (void)board;
    if (!enabled_ || !net.has_impedance) return false;
    if (layer.layer_type != "signal") return false;
    if (!layer.has_dielectric_thickness || layer.dielectric_thickness_nm <= 0)
        return false;
    if (!layer.has_dielectric_er || layer.dielectric_er <= 0) return false;
    if (!net.impedance_layers.empty() &&
        std::find(net.impedance_layers.begin(), net.impedance_layers.end(),
                  layer.id) == net.impedance_layers.end())
        return false;
    return true;
}

std::vector<LayerId> ImpedanceSystem::eligible_layers(const Board& board,
                                                      const NetInfo& net) const {
    std::vector<LayerId> out;
    for (const auto& l : board.layers)
        if (layer_eligible(board, net, l)) out.push_back(l.id);
    std::sort(out.begin(), out.end());
    return out;
}

double ImpedanceSystem::copper_mm_for(const Board& board, const Layer& layer,
                                      double copper_weight_oz) const {
    (void)board;
    if (layer.has_copper_thickness && layer.copper_thickness_nm > 0)
        return nm_to_mm(layer.copper_thickness_nm);
    if (copper_weight_oz > 0) return copper_weight_oz * 0.0348;  // 1 oz ~= 34.8 um
    return 0.0348;
}

double ImpedanceSystem::estimate_ohms(const Board& board, const Layer& layer,
                                      Coord width_nm, double copper_weight_oz,
                                      std::string* model_out) const {
    if (!enabled_) return -1.0;
    // Eligibility here is purely stackup-based (no net filter): the verifier
    // and solver ask per (net, layer) through the net-aware wrappers below.
    if (layer.layer_type != "signal") return -1.0;
    if (!layer.has_dielectric_thickness || layer.dielectric_thickness_nm <= 0)
        return -1.0;
    if (!layer.has_dielectric_er || layer.dielectric_er <= 0) return -1.0;
    std::string model = model_name_for(board, layer);
    if (model_out) *model_out = model;
    double w_mm = nm_to_mm(width_nm);
    double h_mm = nm_to_mm(layer.dielectric_thickness_nm);
    double t_mm = copper_mm_for(board, layer, copper_weight_oz);
    return model_for_name(model).estimate_ohms(w_mm, h_mm, layer.dielectric_er, t_mm);
}

Coord ImpedanceSystem::solve_width(const Board& board, const Layer& layer,
                                   double target_ohms, double copper_weight_oz,
                                   std::string* model_out) const {
    if (target_ohms <= 0) return -1;
    if (layer.layer_type != "signal") return -1;
    if (!layer.has_dielectric_thickness || layer.dielectric_thickness_nm <= 0)
        return -1;
    if (!layer.has_dielectric_er || layer.dielectric_er <= 0) return -1;
    std::string model = model_name_for(board, layer);
    if (model_out) *model_out = model;
    const ImpedanceModel& m = model_for_name(model);
    double h_mm = nm_to_mm(layer.dielectric_thickness_nm);
    double t_mm = copper_mm_for(board, layer, copper_weight_oz);
    auto z_at = [&](Coord w_nm) {
        return m.estimate_ohms(nm_to_mm(w_nm), h_mm, layer.dielectric_er, t_mm);
    };
    // Z decreases monotonically in w: bracket the target. Out-of-domain
    // (-1) at an edge means the target is unreachable from that side. Note
    // the approximation is only valid for arg > 1, which caps the wide end:
    // clamp hi into the valid domain before bracketing.
    double z_lo = z_at(min_nm_);  // narrow -> high Z
    if (z_lo < 0) return -1;
    Coord hi = max_nm_;
    double z_hi = z_at(hi);  // wide -> low Z
    while (z_hi < 0 && hi > min_nm_) {
        hi = min_nm_ + (hi - min_nm_) / 2;
        z_hi = z_at(hi);
    }
    if (z_hi < 0) return -1;
    if (target_ohms > z_lo || target_ohms < z_hi) return -1;
    Coord lo = min_nm_;
    for (int i = 0; i < 80; ++i) {
        Coord mid = lo + (hi - lo) / 2;
        if (mid == lo || mid == hi) break;
        double z = z_at(mid);
        if (z < 0) return -1;
        if (z > target_ohms) lo = mid;  // need wider (lower Z)
        else hi = mid;
    }
    Coord best = lo + (hi - lo) / 2;
    // Snap check: 1 nm quantization never matters against percent tolerances,
    // but confirm the snapped width still brackets (deterministic).
    double z_best = z_at(best);
    if (z_best < 0) return -1;
    return best;
}

void ImpedanceSystem::tolerance_band(const Board& board, const Layer& layer,
                                     double target_ohms, double tol_frac,
                                     double copper_weight_oz, Coord& w_lo_nm,
                                     Coord& w_hi_nm) const {
    w_lo_nm = solve_width(board, layer, target_ohms * (1.0 + tol_frac),
                          copper_weight_oz);
    w_hi_nm = solve_width(board, layer, target_ohms * (1.0 - tol_frac),
                          copper_weight_oz);
}

double ImpedanceSystem::layer_multiplier(const Board& board, const NetInfo& net,
                                         LayerId layer, LayerId selected_layer) const {
    if (!has_target(net)) return 1.0;
    const Layer* l = find_layer(board, layer);
    if (!l || !layer_eligible(board, net, *l)) return 2.0;
    if (layer == selected_layer) return 0.7;
    if (net.has_impedance_ref_plane && l->has_ref_plane &&
        l->ref_plane_layer == net.impedance_ref_plane)
        return 0.8;
    return 0.85;
}

JsonValue ImpedanceResolution::to_json() const {
    JsonValue o = JsonValue::object();
    o["has_target"] = has_target;
    if (!has_target) return o;
    o["net"] = static_cast<double>(net);
    o["net_name"] = net_name;
    o["target_ohms"] = target_ohms;
    o["tolerance_pct"] = tolerance_frac * 100.0;
    o["feasible"] = feasible;
    o["conflict"] = conflict;
    if (!conflict_detail.empty()) o["conflict_detail"] = conflict_detail;
    if (feasible) {
        o["selected_layer"] = static_cast<double>(selected_layer);
        o["selected_width_mm"] = nm_to_mm(selected_width_nm);
        o["model"] = selected_model;
        o["estimated_ohms"] = estimated_ohms;
        o["tolerance_error_pct"] = rel_error * 100.0;
        o["current_min_mm"] = nm_to_mm(current_min_nm);
        o["current_source"] = current_source;
    }
    JsonValue opts = JsonValue::array();
    for (const auto& op : options) {
        JsonValue e = JsonValue::object();
        e["layer"] = static_cast<double>(op.layer);
        e["model"] = op.model;
        e["width_mm"] = nm_to_mm(op.width_nm);
        e["raw_width_mm"] = nm_to_mm(op.raw_width_nm);
        e["estimated_ohms"] = op.estimated_ohms;
        e["target_ohms"] = op.target_ohms;
        e["tolerance_error_pct"] = op.rel_error * 100.0;
        e["in_tolerance"] = op.in_tolerance;
        e["current_conflict"] = op.current_conflict;
        opts.as_array().push_back(e);
    }
    o["options"] = opts;
    return o;
}

VoltageClearanceModel::VoltageClearanceModel() {
    table_.push_back({0.0, mm_to_nm(0.15)});
}

void VoltageClearanceModel::set_table(std::vector<VoltageTableEntry> table) {
    table_ = std::move(table);
    std::sort(table_.begin(), table_.end(),
              [](const auto& a, const auto& b) { return a.delta_v_min < b.delta_v_min; });
}

void VoltageClearanceModel::add_class_pair(const std::string& a, const std::string& b,
                                           Coord clearance_nm) {
    auto key = std::minmax(a, b);
    class_pairs_[key] = clearance_nm;
}

void VoltageClearanceModel::add_net_pair(const std::string& a_net, const std::string& b_net,
                                         Coord clearance_nm) {
    net_pairs_.push_back({{a_net, b_net}, clearance_nm});
}

ClearanceResolution VoltageClearanceModel::resolve(
    double v_a, bool has_a, const std::string& class_a, const std::string& name_a, double v_b,
    bool has_b, const std::string& class_b, const std::string& name_b, const NetInfo* info_a,
    const NetInfo* info_b) const {
    // Stage 1: candidate selection with fixed precedence
    //   explicit pair rule > class pair > voltage-difference table > board default.
    ClearanceResolution r;
    bool have_pair = false;
    Coord pair_c = 0;
    for (const auto& [pair, c] : net_pairs_) {
        if ((pair.first == name_a && pair.second == name_b) ||
            (pair.first == name_b && pair.second == name_a)) {
            have_pair = true;
            pair_c = c;
            break;
        }
    }
    if (have_pair) {
        r.candidate_nm = pair_c;
        r.candidate_source = "pair_rule";
    } else {
        Coord c = default_nm_;
        std::string src = "board_default";
        if (has_a && has_b && !table_.empty()) {
            // The voltage-difference table is authoritative when both voltages are
            // known: most specific applicable rule wins over the board default.
            double delta = std::fabs(v_a - v_b);
            const VoltageTableEntry* best = nullptr;
            for (const auto& e : table_) {
                if (delta >= e.delta_v_min) best = &e;
            }
            if (best) {
                c = best->clearance_nm;
                src = "voltage_table";
            }
        }
        if (!class_a.empty() && !class_b.empty()) {
            auto it = class_pairs_.find(std::minmax(class_a, class_b));
            if (it != class_pairs_.end()) {
                c = it->second;
                src = "class_pair";
            }
        }
        r.candidate_nm = c;
        r.candidate_source = src;
    }
    // Stage 2: hard-floor enforcement. Neither net's explicit minimum may be
    // undercut, regardless of which stage-1 source was selected.
    Coord floor = 0;
    if (info_a && info_a->has_min_clearance) floor = std::max(floor, info_a->min_clearance_nm);
    if (info_b && info_b->has_min_clearance) floor = std::max(floor, info_b->min_clearance_nm);
    r.floor_nm = floor;
    r.floor_applied = (floor > r.candidate_nm);
    r.value_nm = r.floor_applied ? floor : r.candidate_nm;
    r.source = r.floor_applied ? "net_floor" : r.candidate_source;
    return r;
}

Coord VoltageClearanceModel::required(double v_a, bool has_a, const std::string& class_a,
                                      const std::string& name_a, double v_b, bool has_b,
                                      const std::string& class_b, const std::string& name_b,
                                      const NetInfo* info_a, const NetInfo* info_b,
                                      std::string& source) const {
    ClearanceResolution r = resolve(v_a, has_a, class_a, name_a, v_b, has_b, class_b, name_b,
                                    info_a, info_b);
    source = r.source;
    return r.value_nm;
}

RuleResolver::RuleResolver(const Board* board, CurrentCapacitySystem current,
                           ImpedanceSystem impedance, VoltageClearanceModel voltage,
                           std::vector<ViaStyle> via_styles)
    : board_(board),
      current_(std::move(current)),
      impedance_(std::move(impedance)),
      voltage_(std::move(voltage)),
      via_styles_(std::move(via_styles)) {}

RuleResolver RuleResolver::defaults_for(const Board& board) {
    CurrentCapacitySystem current;
    ImpedanceSystem impedance;
    VoltageClearanceModel voltage;
    voltage.set_default(board.defaults.clearance_nm);
    ViaStyle std_style;
    std_style.name = "STD";
    std_style.outer_nm = board.defaults.via_outer_nm;
    std_style.hole_nm = board.defaults.via_hole_nm;
    std_style.max_current_a = 2.0;
    return RuleResolver(&board, std::move(current), std::move(impedance),
                        std::move(voltage), {std_style});
}

RuleResolver RuleResolver::from_config(const Board& board, const JsonValue& config) {
    if (!config.is_object()) throw BoardError(InputKind::kRule, "config root must be an object");
    CurrentCapacitySystem current;
    ImpedanceSystem impedance;
    VoltageClearanceModel voltage;
    voltage.set_default(board.defaults.clearance_nm);
    std::vector<ViaStyle> styles;

    if (const JsonValue* wc = config.find("width_classes")) {
        if (!wc->is_array()) throw BoardError(InputKind::kRule, "width_classes must be array");
        std::map<std::string, WidthClass> classes;
        for (const auto& e : wc->as_array()) {
            WidthClass c;
            c.name = e.get_string("name");
            if (c.name.empty()) throw BoardError(InputKind::kRule, "width class missing name");
            double w = e.get_number("min_width_mm", -1);
            if (w <= 0) throw BoardError(InputKind::kRule, "width class needs min_width_mm > 0");
            c.min_width_nm = mm_to_nm(w);
            c.max_current_a = e.get_number("max_current_a", 1e9);
            classes[c.name] = c;
        }
        current.set_classes(std::move(classes));
    }
    if (const JsonValue* ipc = config.find("ipc")) {
        double k = ipc->get_number("mm_per_amp", 0.75);
        double lo = ipc->get_number("min_mm", 0.15);
        double hi = ipc->get_number("max_mm", 10.0);
        if (!(k > 0) || !(lo > 0) || !(hi >= lo))
            throw BoardError(InputKind::kRule, "bad ipc estimator parameters");
        IpcEstimateModel model(k, lo, hi);
        model.enabled = ipc->get_bool("enabled", true);
        current.set_ipc(model);
    }
    if (const JsonValue* amp = config.find("ampacity")) {
        if (!amp->is_object()) throw BoardError(InputKind::kRule, "ampacity must be an object");
        std::string model_name = amp->get_string("model", "ipc2221");
        if (model_name != "ipc2221")
            throw BoardError(InputKind::kRule,
                             "unknown ampacity model '" + model_name + "' (supported: ipc2221)");
        double lo = amp->get_number("min_mm", 0.15);
        double hi = amp->get_number("max_mm", 10.0);
        if (!(lo > 0) || !(hi >= lo))
            throw BoardError(InputKind::kRule, "bad ampacity width clamps");
        AmpacityModel model(lo, hi);
        model.enabled = amp->get_bool("enabled", true);
        current.set_ampacity(model);
        double dt = amp->get_number("temp_rise_c", -1);
        double oz = amp->get_number("copper_weight_oz", -1);
        if (amp->has("temp_rise_c") && !(dt > 0))
            throw BoardError(InputKind::kRule, "ampacity temp_rise_c must be positive");
        if (amp->has("copper_weight_oz") && !(oz > 0))
            throw BoardError(InputKind::kRule, "ampacity copper_weight_oz must be positive");
        current.set_thermal(amp->has("temp_rise_c") ? dt : -1,
                            amp->has("copper_weight_oz") ? oz : -1);
    }
    // Issue #11: controlled-impedance sidecar block. Selects the estimator
    // family (auto = microstrip outside, stripline inside), the solver width
    // bounds and the fallback tolerance for target-only nets.
    if (const JsonValue* iz = config.find("impedance")) {
        if (!iz->is_object()) throw BoardError(InputKind::kRule, "impedance must be an object");
        impedance.set_enabled(iz->get_bool("enabled", true));
        std::string model = iz->get_string("model", "auto");
        if (model != "auto" && model != "microstrip" && model != "stripline")
            throw BoardError(InputKind::kRule,
                             "unknown impedance model '" + model +
                                 "' (supported: auto, microstrip, stripline)");
        if (model != "auto") impedance.set_model_override(model);
        double lo = iz->get_number("min_width_mm", 0.05);
        double hi = iz->get_number("max_width_mm", 5.0);
        if (!(lo > 0) || !(hi >= lo))
            throw BoardError(InputKind::kRule, "bad impedance width bounds");
        impedance.set_bounds(mm_to_nm(lo), mm_to_nm(hi));
        if (iz->has("tolerance_pct")) {
            double tol = iz->get_number("tolerance_pct", -1);
            if (tol <= 0 || tol >= 100)
                throw BoardError(InputKind::kRule,
                                 "impedance tolerance_pct must be in (0, 100)");
            impedance.set_default_tolerance(tol / 100.0);
        }
    }
    if (const JsonValue* vt = config.find("voltage_table")) {
        if (!vt->is_array()) throw BoardError(InputKind::kRule, "voltage_table must be array");
        std::vector<VoltageTableEntry> table;
        for (const auto& e : vt->as_array()) {
            VoltageTableEntry entry;
            entry.delta_v_min = e.get_number("delta_v_min", 0);
            double cl = e.get_number("clearance_mm", -1);
            if (cl < 0) throw BoardError(InputKind::kRule, "voltage table needs clearance_mm");
            entry.clearance_nm = mm_to_nm(cl);
            table.push_back(entry);
        }
        voltage.set_table(std::move(table));
    }
    if (const JsonValue* cp = config.find("class_pairs")) {
        if (!cp->is_array()) throw BoardError(InputKind::kRule, "class_pairs must be array");
        for (const auto& e : cp->as_array()) {
            std::string a = e.get_string("a"), b = e.get_string("b");
            double cl = e.get_number("clearance_mm", -1);
            if (a.empty() || b.empty() || cl < 0)
                throw BoardError(InputKind::kRule, "class pair needs a/b/clearance_mm");
            voltage.add_class_pair(a, b, mm_to_nm(cl));
        }
    }
    if (const JsonValue* pr = config.find("pair_rules")) {
        if (!pr->is_array()) throw BoardError(InputKind::kRule, "pair_rules must be array");
        for (const auto& e : pr->as_array()) {
            std::string a = e.get_string("a"), b = e.get_string("b");
            double cl = e.get_number("clearance_mm", -1);
            if (a.empty() || b.empty() || cl < 0)
                throw BoardError(InputKind::kRule, "pair rule needs a/b/clearance_mm");
            voltage.add_net_pair(a, b, mm_to_nm(cl));
        }
    }
    if (const JsonValue* vs = config.find("via_classes")) {
        if (!vs->is_array()) throw BoardError(InputKind::kRule, "via_classes must be array");
        for (const auto& e : vs->as_array()) {
            ViaStyle s;
            s.name = e.get_string("name");
            if (s.name.empty()) throw BoardError(InputKind::kRule, "via class missing name");
            double outer = e.get_number("outer_mm", -1), hole = e.get_number("hole_mm", -1);
            if (!(outer > 0) || !(hole > 0) || !(hole < outer))
                throw BoardError(InputKind::kRule, "via class needs 0 < hole < outer");
            s.outer_nm = mm_to_nm(outer);
            s.hole_nm = mm_to_nm(hole);
            s.max_current_a = e.get_number("max_current_a", 2.0);
            styles.push_back(s);
        }
    }
    if (styles.empty()) {
        ViaStyle std_style;
        std_style.name = "STD";
        std_style.outer_nm = board.defaults.via_outer_nm;
        std_style.hole_nm = board.defaults.via_hole_nm;
        styles.push_back(std_style);
    }
    return RuleResolver(&board, std::move(current), std::move(impedance),
                        std::move(voltage), std::move(styles));
}

TraceRule RuleResolver::traceRule(NetId net, LayerId layer, RegionId region) const {
    (void)region;
    const NetInfo* n = board_->find_net(net);
    if (!n) throw std::runtime_error("traceRule: unknown net");
    ElectricalContext ctx = current_.default_context(*board_);
    TraceRule rule;
    rule.min_width_nm = requiredTraceWidth(net, layer, ctx, &rule.width_source);
    rule.pref_width_nm = n->has_pref_width ? std::max(n->pref_width_nm, rule.min_width_nm)
                                           : rule.min_width_nm;
    rule.allow_neckdown = n->allow_neckdown;
    rule.neck_width_nm = n->neck_width_nm;
    rule.neck_max_len_nm = n->neck_max_len_nm;
    return rule;
}

Coord RuleResolver::requiredTraceWidth(NetId net, LayerId layer, const ElectricalContext& ctx,
                                       std::string* source_out) const {
    const NetInfo* n = board_->find_net(net);
    if (!n) throw std::runtime_error("requiredTraceWidth: unknown net");
    std::string cur_source;
    Coord w_cur = current_.required_min_width(*n, *board_, layer, ctx, cur_source);
    if (!impedance_.has_target(*n)) {
        if (source_out) *source_out = cur_source;
        return w_cur;
    }
    // Issue #11: reconcile the impedance solution on THIS layer with the
    // ampacity (#7) minimum. Final width never drops below the current
    // minimum; a minimum above the tolerance band is an explicit conflict
    // (reported, never silently narrowed).
    const Layer* lp = nullptr;
    for (const auto& l : board_->layers)
        if (l.id == layer) lp = &l;
    if (!lp || !impedance_.layer_eligible(*board_, *n, *lp)) {
        if (source_out) *source_out = cur_source;
        return w_cur;
    }
    double oz = current_.effective_copper_oz(*board_, layer, ctx);
    double tol = impedance_.tolerance_for(*n);
    std::string model;
    Coord w_imp = impedance_.solve_width(*board_, *lp, n->target_impedance_ohms, oz,
                                         &model);
    if (w_imp < 0) {
        if (source_out) *source_out = cur_source;
        return w_cur;
    }
    Coord w_lo = -1, w_hi = -1;
    impedance_.tolerance_band(*board_, *lp, n->target_impedance_ohms, tol, oz, w_lo,
                              w_hi);
    if (w_lo >= 0 && w_hi >= 0 && w_cur > w_hi) {
        if (source_out) *source_out = "impedance_conflict";
        return w_cur;
    }
    Coord rec = std::max(w_cur, w_imp);
    if (w_hi >= 0 && rec > w_hi) rec = w_hi;
    if (w_lo >= 0 && rec < w_lo) rec = w_lo;
    if (source_out)
        *source_out = (rec > w_cur) ? ("impedance_" + model) : cur_source;
    return rec;
}

ImpedanceResolution RuleResolver::impedanceResolution(
    NetId net, const ElectricalContext& ctx) const {
    ImpedanceResolution r;
    const NetInfo* n = board_->find_net(net);
    if (!n) throw std::runtime_error("impedanceResolution: unknown net");
    if (!impedance_.has_target(*n)) return r;
    r.has_target = true;
    r.net = net;
    r.net_name = n->name;
    r.target_ohms = n->target_impedance_ohms;
    r.tolerance_frac = impedance_.tolerance_for(*n);
    bool any_solves = false;
    bool any_clean = false;
    int conflicting_layers = 0;
    for (const auto& l : board_->layers) {
        if (!impedance_.layer_eligible(*board_, *n, l)) continue;
        double oz = current_.effective_copper_oz(*board_, l.id, ctx);
        std::string model;
        Coord w_imp =
            impedance_.solve_width(*board_, l, n->target_impedance_ohms, oz, &model);
        if (w_imp < 0) continue;  // target unreachable on this layer
        any_solves = true;
        std::string cur_source;
        Coord w_cur = current_.required_min_width(*n, *board_, l.id, ctx, cur_source);
        Coord w_lo = -1, w_hi = -1;
        impedance_.tolerance_band(*board_, l, n->target_impedance_ohms,
                                  r.tolerance_frac, oz, w_lo, w_hi);
        ImpedanceOption op;
        op.layer = l.id;
        op.model = model;
        op.raw_width_nm = w_imp;
        op.target_ohms = r.target_ohms;
        if (w_lo >= 0 && w_hi >= 0 && w_cur > w_hi) {
            op.current_conflict = true;
            op.width_nm = w_cur;  // never silently narrow: hold the minimum
            op.estimated_ohms = impedance_.estimate_ohms(*board_, l, w_cur, oz);
            op.rel_error = op.estimated_ohms > 0
                               ? std::fabs(op.estimated_ohms - r.target_ohms) /
                                     r.target_ohms
                               : 1.0;
            op.in_tolerance = false;
            conflicting_layers++;
        } else {
            Coord rec = std::max(w_cur, w_imp);
            if (w_hi >= 0 && rec > w_hi) rec = w_hi;
            if (w_lo >= 0 && rec < w_lo) rec = w_lo;
            op.width_nm = rec;
            op.estimated_ohms = impedance_.estimate_ohms(*board_, l, rec, oz);
            op.rel_error = op.estimated_ohms > 0
                               ? std::fabs(op.estimated_ohms - r.target_ohms) /
                                     r.target_ohms
                               : 1.0;
            op.in_tolerance = op.rel_error <= r.tolerance_frac + 1e-9;
            if (op.in_tolerance) any_clean = true;
        }
        r.options.push_back(op);
    }
    // Deterministic order: options pushed in board layer order already, but
    // re-sort by layer id to be explicit (board order == id order normally).
    std::sort(r.options.begin(), r.options.end(),
              [](const ImpedanceOption& a, const ImpedanceOption& b) {
                  return a.layer < b.layer;
              });
    r.feasible = any_solves && any_clean;
    if (!any_solves) {
        r.conflict = false;
        r.conflict_detail = "no eligible layer solves target " +
                            std::to_string(r.target_ohms) + " ohms within solver bounds";
        return r;
    }
    if (!any_clean) {
        r.conflict = true;
        r.conflict_detail = "current minimum exceeds impedance tolerance band on all " +
                            std::to_string(conflicting_layers) +
                            " feasible layer(s); refusing to narrow below ampacity floor";
        return r;
    }
    // Select: smallest tolerance error, then smallest layer id.
    const ImpedanceOption* best = nullptr;
    for (const auto& op : r.options) {
        if (!op.in_tolerance) continue;
        if (!best || op.rel_error < best->rel_error - 1e-12 ||
            (std::fabs(op.rel_error - best->rel_error) <= 1e-12 &&
             op.layer < best->layer))
            best = &op;
    }
    if (best) {
        r.selected_layer = best->layer;
        r.selected_width_nm = best->width_nm;
        r.selected_model = best->model;
        r.estimated_ohms = best->estimated_ohms;
        r.rel_error = best->rel_error;
        std::string cur_source;
        r.current_min_nm = current_.required_min_width(*n, *board_, best->layer, ctx,
                                                       cur_source);
        r.current_source = cur_source;
    }
    return r;
}

double RuleResolver::impedanceEstimate(NetId net, LayerId layer, Coord width_nm,
                                       const ElectricalContext& ctx,
                                       std::string* model_out) const {
    const NetInfo* n = board_->find_net(net);
    if (!n) throw std::runtime_error("impedanceEstimate: unknown net");
    const Layer* lp = nullptr;
    for (const auto& l : board_->layers)
        if (l.id == layer) lp = &l;
    if (!lp) return -1.0;
    double oz = current_.effective_copper_oz(*board_, layer, ctx);
    return impedance_.estimate_ohms(*board_, *lp, width_nm, oz, model_out);
}

Coord RuleResolver::maxRequiredWidth(NetId net, const ElectricalContext& ctx) const {
    const NetInfo* n = board_->find_net(net);
    if (!n) throw std::runtime_error("maxRequiredWidth: unknown net");
    if (!impedance_.has_target(*n)) {
        // Legacy path: source-layer width is the sizing width.
        const Terminal* t = nullptr;
        for (const auto& term : board_->terminals)
            if (term.net == net) {
                t = &term;
                break;
            }
        LayerId layer = t ? t->layer : (board_->layers.empty() ? 0 : board_->layers.front().id);
        return requiredTraceWidth(net, layer, ctx);
    }
    Coord m = 0;
    for (const auto& l : board_->layers)
        m = std::max(m, requiredTraceWidth(net, l.id, ctx));
    return m;
}

double RuleResolver::impedanceLayerMultiplier(NetId net, LayerId layer) const {
    const NetInfo* n = board_->find_net(net);
    if (!n) return 1.0;
    if (!impedance_.has_target(*n)) return 1.0;
    ElectricalContext ctx = current_.default_context(*board_);
    ImpedanceResolution r = impedanceResolution(net, ctx);
    if (!r.has_target || !r.feasible) return 1.0;
    return impedance_.layer_multiplier(*board_, *n, layer, r.selected_layer);
}

WidthDetails RuleResolver::widthDetails(NetId net, LayerId layer,
                                        const ElectricalContext& ctx) const {
    const NetInfo* n = board_->find_net(net);
    if (!n) throw std::runtime_error("widthDetails: unknown net");
    return current_.width_details(*n, *board_, layer, ctx);
}

ElectricalContext RuleResolver::defaultContext() const {
    return current_.default_context(*board_);
}

ClearanceResolution RuleResolver::clearanceResolution(NetId a, NetId b, LayerId layer,
                                                      const ElectricalContext& ctx) const {
    (void)layer;
    (void)ctx;
    const NetInfo* na = board_->find_net(a);
    const NetInfo* nb = board_->find_net(b);
    // Issue #65 follow-up: a NETLESS pad is real copper on a real board (a
    // mechanical/mounting land, or a pad KiCad shows as `<no net>`), and it is
    // the party most likely to be shorted because nothing owns it. Throwing
    // here is what kept such pads out of both the routing graph and the
    // verifier, so the router happily routed a track through one and DRC then
    // reported `Items shorting two nets (nets <empty> and VCC3V3_PMU)`.
    //
    // There is no net to look up, so there is no pair rule, no class pair and
    // no voltage difference to apply: the board default is the only defensible
    // answer, and it is exactly what the resolver would return for a net that
    // carries no voltage and no class. Treat it that way instead of failing.
    if (!na || !nb) {
        // Netless-vs-netless is the same (absent) net: no clearance applies.
        if (a == b) return ClearanceResolution{};
        ClearanceResolution r;
        r.candidate_nm = voltage_.default_nm();
        r.candidate_source = "board_default";
        r.value_nm = r.candidate_nm;
        r.source = r.candidate_source;
        return r;
    }
    return voltage_.resolve(na->voltage_v, na->has_voltage, na->voltage_class, na->name,
                            nb->voltage_v, nb->has_voltage, nb->voltage_class, nb->name, na, nb);
}

Coord RuleResolver::requiredClearance(NetId a, NetId b, LayerId layer, const ElectricalContext& ctx,
                                      std::string* source_out) const {
    // Warmed fast path: one array read. Value-identical to the resolution
    // below (see warm_clearance_table for why layer/ctx cannot matter).
    if (clearance_table_ != nullptr && a >= 0 && b >= 0 &&
        a < clearance_nets_ && b < clearance_nets_) {
        if (source_out != nullptr) {
            // Only diagnostics ask for the source; fall through to the full
            // resolution so the reported source stays exact.
        } else {
            return (*clearance_table_)[static_cast<std::size_t>(a) *
                                           static_cast<std::size_t>(clearance_nets_) +
                                       static_cast<std::size_t>(b)];
        }
    }
    ClearanceResolution r = clearanceResolution(a, b, layer, ctx);
    if (source_out) *source_out = r.source;
    return r.value_nm;
}

void RuleResolver::warm_clearance_table() {
    if (clearance_table_ != nullptr) return;
    if (board_ == nullptr) return;
    const std::size_t n = board_->nets.size();
    // Bound the table: N*N Coords. 1024 nets = 8 MB, which is inside the
    // 400 MB budget; larger boards keep the direct (cached-by-caller) path.
    if (n == 0 || n > kClearanceTableMaxNets) return;
    auto table = std::make_shared<std::vector<Coord>>(n * n, 0);
    for (std::size_t i = 0; i < n; ++i) {
        const NetInfo* na = board_->find_net(static_cast<NetId>(i));
        // Sparse/reordered ids: only warm when id -> index is the identity
        // mapping the fast path assumes.
        if (na == nullptr || na->id != static_cast<NetId>(i)) return;
        for (std::size_t j = 0; j < n; ++j) {
            ClearanceResolution r =
                clearanceResolution(static_cast<NetId>(i), static_cast<NetId>(j), 0, ElectricalContext{});
            (*table)[i * n + j] = r.value_nm;
        }
    }
    clearance_table_ = std::move(table);
    clearance_nets_ = static_cast<int>(n);
}

std::vector<ViaStyle> RuleResolver::allowedVias(NetId net, LayerSpan span) const {
    (void)span;
    const NetInfo* n = board_->find_net(net);
    if (!n) throw std::runtime_error("allowedVias: unknown net");
    ElectricalContext ctx;
    std::vector<ViaStyle> preferred, other;
    for (const auto& s : via_styles_) {
        if (!current_.via_style_ok(s, *n, board_->defaults, ctx)) continue;  // rejected
        if (!n->via_class.empty() && s.name == n->via_class) preferred.push_back(s);
        else other.push_back(s);
    }
    preferred.insert(preferred.end(), other.begin(), other.end());
    return preferred;
}

bool RuleResolver::select_via(NetId net, LayerSpan span, ViaStyle& out) const {
    auto allowed = allowedVias(net, span);
    if (allowed.empty()) return false;
    out = allowed.front();
    return true;
}

bool RuleResolver::lookup_via_style(const std::string& name, ViaStyle& out) const {
    for (const auto& s : via_styles_) {
        if (s.name == name) {
            out = s;
            return true;
        }
    }
    return false;
}

bool RuleResolver::default_current_used(NetId net) const {
    const NetInfo* n = board_->find_net(net);
    if (!n) return false;
    return !n->has_current && !n->has_peak;
}

}  // namespace copperline
