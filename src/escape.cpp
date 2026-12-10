#include "router/escape.h"
#include "router/edge_clearance.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <thread>
#include <tuple>

#include "router/astar.h"
#include "router/density.h"
#include "router/pad_geometry.h"
#include "router/parallel.h"
#include "router/simplify.h"
#include "router/sparse_graph.h"

namespace copperline {
namespace {

double euclid_nm(Point a, Point b) {
    double dx = static_cast<double>(a.x - b.x);
    double dy = static_cast<double>(a.y - b.y);
    return std::sqrt(dx * dx + dy * dy);
}

constexpr int kExitDx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
constexpr int kExitDy[8] = {0, 1, 1, 1, 0, -1, -1, -1};

inline Coord pitch_fallback(const FinePitchFootprint& fp) {
    return fp.pitch_nm > 0 ? fp.pitch_nm : mm_to_nm(0.8);
}

// Exact pad-vs-segment clearance test: true when the pad's real copper is at
// least `need` away from the segment centreline.
//
// Escape used to test foreign pads as their AABB (`seg_rect_dist2(s,
// o.pad_rect())`), which can only ever over-block: a round pad's box corner
// sits sqrt(2)x further out than its copper, so diagonal exit rays from a pad
// surrounded by round neighbours were rejected as "blocked" long before the
// copper was actually in the way. That is exactly the class of false positive
// the verifier shed in issue #31, and it showed up here as the dominant
// `no_exit_sectors` infeasibility reason. The box test is kept ahead of this
// one because it is cheap and exact when it rejects.
inline bool pad_seg_clear(const Terminal& t, const Segment& s, Coord need) {
    const double gap = pad_seg_dist(t, static_cast<double>(s.a.x),
                                    static_cast<double>(s.a.y),
                                    static_cast<double>(s.b.x),
                                    static_cast<double>(s.b.y));
    // `need` already carries the trace half width (every caller builds it as
    // clearance + half_w), so it is compared directly. 1 nm of slack covers the
    // double round trip in pad_seg_dist and is far below any manufacturing grid.
    return gap + 1.0 >= static_cast<double>(need);
}

// Local window board: escape search is local (pad -> boundary portal), so the
// sparse graph only needs copper intersecting the pad->portal corridor window
// (probe-verified: identical A* outcomes at ~1/5 the nodes). Nets, layers,
// defaults and bounds are kept intact (the rule engine iterates nets by id);
// only geometric obstacles are filtered. Finalists are always re-checked
// against the full board by escape_candidate_legal.
inline Board local_escape_board(const Board& work, const Rect& window) {
    Board local;
    local.width_nm = work.width_nm;
    local.height_nm = work.height_nm;
    local.layers = work.layers;
    local.nets = work.nets;
    local.defaults = work.defaults;
    local.source_format = work.source_format;
    local.source_file = work.source_file;
    for (const auto& t : work.terminals) {
        if (t.pad_rect().intersects(window)) local.terminals.push_back(t);
    }
    // Issue #67: netless pads are copper inside the window too. Omitting them
    // here meant the windowed search could not see the very obstacle the
    // full-board check later rejects the candidate for.
    for (const auto& t : work.mechanical_pads) {
        if (t.pad_rect().intersects(window)) local.mechanical_pads.push_back(t);
    }
    for (const auto& s : work.traces) {
        if (s.segment().bounds().expanded(s.width_nm).intersects(window))
            local.traces.push_back(s);
    }
    for (const auto& v : work.vias) {
        if (Rect::from_center_size(v.pos, v.outer_d_nm, v.outer_d_nm).intersects(window))
            local.vias.push_back(v);
    }
    for (const auto& k : work.keepouts) {
        if (k.rect.intersects(window)) local.keepouts.push_back(k);
    }
    // Pours are copper: the local window must carry them or the fallback search
    // routes straight through foreign plane copper that the full-board check
    // (escape_candidate_legal) then rejects -- wasted work at best, and before
    // this was here the windowed search had no plane obstacles at all. Clipped
    // to the window so the local board stays cheap: only islands that reach the
    // window matter, and they keep their exact polygon (the predicates use
    // exact polygon distance, never the bbox).
    for (const auto& z : work.planes) {
        if (z.bounds().intersects(window)) local.planes.push_back(z);
    }
    return local;
}

}  // namespace

FinePitchDetector::FinePitchDetector(Options options) : options_(options) {
    if (options_.pitch_threshold_nm <= 0)
        options_.pitch_threshold_nm = mm_to_nm(1.27);
    if (options_.min_pins <= 0) options_.min_pins = 8;
}

std::vector<FinePitchFootprint> FinePitchDetector::detect(
    const Board& board, const RuleResolver& resolver, const ElectricalContext& ctx) const {
    std::map<std::string, std::vector<std::size_t>> groups;
    for (std::size_t i = 0; i < board.terminals.size(); ++i) {
        const auto& t = board.terminals[i];
        if (!t.component.empty()) {
            groups["comp:" + t.component].push_back(i);
        } else {
            long long bx = static_cast<long long>(t.pos.x / mm_to_nm(4.0));
            long long by = static_cast<long long>(t.pos.y / mm_to_nm(4.0));
            groups["cell:" + std::to_string(bx) + "," + std::to_string(by)].push_back(i);
        }
    }

    DensityEstimator density_est;
    DensityResult density = density_est.analyze(board);

    std::vector<FinePitchFootprint> out;
    for (const auto& [key, members] : groups) {
        if (members.size() < 4) continue;
        FinePitchFootprint fp;
        if (key.rfind("comp:", 0) == 0)
            fp.component = key.substr(5);
        else
            fp.component = key;
        for (std::size_t i : members) fp.members.push_back(board.terminals[i].id);
        std::sort(fp.members.begin(), fp.members.end());
        fp.pad_count = static_cast<int>(fp.members.size());

        Coord x1 = board.terminals[members[0]].pos.x, y1 = board.terminals[members[0]].pos.y;
        Coord x2 = x1, y2 = y1;
        Coord pw = 0, ph = 0;
        double peak_dens = 0;
        for (std::size_t i : members) {
            const auto& t = board.terminals[i];
            x1 = std::min(x1, t.pos.x);
            y1 = std::min(y1, t.pos.y);
            x2 = std::max(x2, t.pos.x);
            y2 = std::max(y2, t.pos.y);
            pw = std::max(pw, t.pad_w_nm);
            ph = std::max(ph, t.pad_h_nm);
            peak_dens = std::max(peak_dens, density.terminal_density[i]);
        }
        fp.bbox = {x1, y1, x2, y2};
        fp.centroid = {(x1 + x2) / 2, (y1 + y2) / 2};
        Coord dx = x2 - x1, dy = y2 - y1;
        fp.radius_nm = std::max(dx, dy) / 2;
        fp.pad_w_nm = pw;
        fp.pad_h_nm = ph;

        // Nearest-neighbour pitch (min over members).
        double min_pitch = std::numeric_limits<double>::max();
        for (std::size_t a = 0; a < members.size(); ++a) {
            for (std::size_t b = a + 1; b < members.size(); ++b) {
                double d = euclid_nm(board.terminals[members[a]].pos,
                                     board.terminals[members[b]].pos);
                if (d > 0) min_pitch = std::min(min_pitch, d);
            }
        }
        if (min_pitch == std::numeric_limits<double>::max()) min_pitch = 0;
        fp.pitch_nm = static_cast<Coord>(std::llround(min_pitch));

        // Electrical burden: max width / clearance over member nets.
        Coord wmax = 0, cmax = 0;
        for (TermId tid : fp.members) {
            const Terminal* t = board.find_terminal(tid);
            if (!t) continue;
            std::string ws;
            wmax = std::max(wmax, resolver.requiredTraceWidth(t->net, t->layer, ctx, &ws));
        }
        for (std::size_t a = 0; a < fp.members.size(); ++a) {
            const Terminal* ta = board.find_terminal(fp.members[a]);
            if (!ta) continue;
            for (std::size_t b = a + 1; b < fp.members.size(); ++b) {
                const Terminal* tb = board.find_terminal(fp.members[b]);
                if (!tb) continue;
                std::string cs;
                cmax = std::max(cmax, resolver.requiredClearance(ta->net, tb->net, ta->layer,
                                                                ctx, &cs));
            }
        }
        if (cmax == 0) cmax = board.defaults.clearance_nm;
        fp.trace_width_nm = wmax;
        fp.clearance_nm = cmax;

        double w_mm = nm_to_mm(x2 - x1), h_mm = nm_to_mm(y2 - y1);
        double area = std::max(w_mm * h_mm, 0.25);
        fp.pins_per_mm2 = fp.members.size() / area;
        fp.local_density = peak_dens;

        Coord pad_ext = std::max(pw, ph);
        Coord denom = wmax + cmax;
        if (denom > 0 && min_pitch > 0) {
            double avail = min_pitch - pad_ext - 2.0 * static_cast<double>(cmax);
            fp.channel_count =
                avail <= 0 ? 0 : static_cast<int>(std::floor(avail / static_cast<double>(denom)));
        } else {
            fp.channel_count = 0;
        }

        // Flag decision (deterministic, documented in reason).
        std::string why;
        bool flag = false;
        if (fp.pad_count >= options_.min_pins) {
            if (fp.pitch_nm > 0 && fp.pitch_nm <= options_.pitch_threshold_nm) {
                flag = true;
                why = "pitch_below_threshold";
            } else if (fp.channel_count <= 1) {
                flag = true;
                why = "no_routing_channel";
            } else if (fp.pins_per_mm2 >= 4.0) {
                flag = true;
                why = "high_pin_density";
            } else {
                why = "not_fine_pitch";
            }
        } else {
            why = "too_few_pins";
        }
        fp.is_fine_pitch = flag;
        fp.reason = why;
        if (flag) out.push_back(fp);
    }
    std::sort(out.begin(), out.end(), [](const FinePitchFootprint& a, const FinePitchFootprint& b) {
        return a.component < b.component;
    });
    return out;
}

std::map<TermId, int> CentreDepthAnalyzer::analyze(
    const Board& board, const FinePitchFootprint& footprint) const {
    std::map<TermId, int> depth;
    if (footprint.members.empty()) return depth;

    // Cluster x/y with tolerance derived from pitch.
    Coord tol = footprint.pitch_nm > 0 ? footprint.pitch_nm * 2 / 5 : mm_to_nm(0.2);
    if (tol <= 0) tol = mm_to_nm(0.2);
    std::vector<Coord> xs, ys;
    for (TermId tid : footprint.members) {
        const Terminal* t = board.find_terminal(tid);
        if (!t) continue;
        xs.push_back(t->pos.x);
        ys.push_back(t->pos.y);
    }
    std::sort(xs.begin(), xs.end());
    std::sort(ys.begin(), ys.end());
    std::vector<Coord> xclusters, yclusters;
    for (Coord x : xs) {
        if (xclusters.empty() || x - xclusters.back() > tol) xclusters.push_back(x);
    }
    for (Coord y : ys) {
        if (yclusters.empty() || y - yclusters.back() > tol) yclusters.push_back(y);
    }
    auto nearest_cluster = [](Coord v, const std::vector<Coord>& clusters) {
        int best = 0;
        Coord bd = std::numeric_limits<Coord>::max();
        for (std::size_t i = 0; i < clusters.size(); ++i) {
            Coord d = v >= clusters[i] ? v - clusters[i] : clusters[i] - v;
            if (d < bd) {
                bd = d;
                best = static_cast<int>(i);
            }
        }
        return best;
    };
    int ncols = static_cast<int>(xclusters.size());
    int nrows = static_cast<int>(yclusters.size());
    bool grid_like =
        (ncols >= 2 && nrows >= 2 &&
         static_cast<int>(footprint.members.size()) >= (ncols * nrows * 7 / 10));

    Coord pitch = footprint.pitch_nm > 0 ? footprint.pitch_nm : mm_to_nm(0.5);
    for (TermId tid : footprint.members) {
        const Terminal* t = board.find_terminal(tid);
        if (!t) {
            depth[tid] = 0;
            continue;
        }
        if (grid_like) {
            int c = nearest_cluster(t->pos.x, xclusters);
            int r = nearest_cluster(t->pos.y, yclusters);
            int d = std::min(std::min(c, r), std::min(ncols - 1 - c, nrows - 1 - r));
            depth[tid] = std::max(0, d);
        } else {
            Coord edge = std::min(std::min(t->pos.x - footprint.bbox.x1, footprint.bbox.x2 - t->pos.x),
                                  std::min(t->pos.y - footprint.bbox.y1, footprint.bbox.y2 - t->pos.y));
            if (edge < 0) edge = 0;
            depth[tid] = static_cast<int>(edge / pitch);
        }
    }
    return depth;
}

EscapeBoundary build_escape_boundary(const Board& board, const FinePitchFootprint& footprint,
                                     Coord margin_nm) {
    EscapeBoundary b;
    Coord margin = margin_nm;
    if (margin <= 0) {
        Coord pitch = footprint.pitch_nm > 0 ? footprint.pitch_nm : mm_to_nm(0.8);
        margin = std::max(pitch * 2, mm_to_nm(1.0));
        margin = std::max(margin, footprint.clearance_nm + footprint.trace_width_nm + mm_to_nm(0.5));
    }
    Rect r = footprint.bbox.expanded(margin);
    // Clamp inside the board so portals are always routable targets.
    Rect bounds = board.bounds();
    r.x1 = std::max(r.x1, bounds.x1);
    r.y1 = std::max(r.y1, bounds.y1);
    r.x2 = std::min(r.x2, bounds.x2);
    r.y2 = std::min(r.y2, bounds.y2);
    b.rect = r;

    Coord pitch = footprint.pitch_nm > 0 ? footprint.pitch_nm : mm_to_nm(0.5);
    Coord step = std::max(pitch, mm_to_nm(0.4));
    if (step <= 0) step = mm_to_nm(0.5);
    int id = 0;
    // Side 0: E (x=x2), Side 1: N (y=y2), Side 2: W (x=x1), Side 3: S (y=y1).
    for (Coord y = r.y1; y <= r.y2; y += step) {
        b.portals.push_back({id++, {r.x2, y}, 0});
    }
    for (Coord x = r.x1; x <= r.x2; x += step) {
        b.portals.push_back({id++, {x, r.y2}, 1});
    }
    for (Coord y = r.y2; y >= r.y1; y -= step) {
        b.portals.push_back({id++, {r.x1, y}, 2});
    }
    for (Coord x = r.x2; x >= r.x1; x -= step) {
        b.portals.push_back({id++, {x, r.y1}, 3});
    }
    // Ensure corners exist exactly (loop steps may skip x2/y2).
    return b;
}

std::vector<int> legal_exit_sectors(const Board& board, const RuleResolver& resolver,
                                    const ElectricalContext& ctx, const FinePitchFootprint& fp,
                                    TermId terminal, Coord route_width_nm,
                                    const SpatialIndex* foreign,
                                    const std::map<NetId, Coord>* net_max_clear) {
    std::vector<int> out;
    const Terminal* t = board.find_terminal(terminal);
    if (!t) return out;
    Coord half_w = route_width_nm / 2;
    Coord pitch = fp.pitch_nm > 0 ? fp.pitch_nm : mm_to_nm(0.8);
    // Exit-ray length: the shortest ray that actually LEAVES the pad's own
    // copper plus one clearance gap. Measured on the dev board (400 pads,
    // 8 directions, real per-pair clearance) this formula gives 61% of pads at
    // least one legal exit sector, where the previous `max(3 * pitch, ...)`
    // gave 14%. The 3*pitch term was the problem: on a 0.5mm-pitch BGA it makes
    // a 1.5mm ray, and a 1.5mm ray launched in any direction has to thread a
    // 0.5mm grid needing (c + w/2) = 0.134mm perpendicular clearance -- so the
    // LENGTH itself rejected every sector, producing 217 no_exit_sectors
    // records on that board and driving escape to 302s of a 600s budget.
    //
    // Length sweep (same probe, pads with >=1 exit):
    //   0.25*pitch 247   0.50*pitch 246   0.75*pitch 237
    //   1.00*pitch 158   1.50*pitch 127   2.00*pitch  84   3.00*pitch 57
    // Formula comparison (same sample):
    //   max(3*pitch, hw+clr+maxpad)      56 (14%)   <- previous
    //   hw+clr+maxpad/2                 245 (61%)   <- shipped
    //   hw+clr+minpad                   244 (61%)
    //   max(hw+clr+maxpad/2, 0.75*pitch) 237 (59%)
    // The shipped form is the physically motivated one: from the pad CENTRE a
    // ray must clear half the pad's own extent, one clearance gap, and the
    // trace half-width. It is not a fitted threshold.
    // The pad's own extent depends on the direction (Issue #56), so the ray
    // length is computed per sector below from `pad_extent_along` rather than
    // from max(w,h)/2. A 0.200 x 0.800 mm pad is 0.100 mm thick across its
    // narrow axis and 0.400 mm along its long axis; using the maximum in every
    // direction claimed 0.400 mm of copper across the narrow axis, which walls
    // off the pad's own escape and reports "no escape" where 0.8 mm of runway
    // exists.
    const Coord base_len = half_w + fp.clearance_nm;
    const bool indexed = foreign != nullptr && net_max_clear != nullptr;
    Coord net_clear = 0;
    if (indexed) {
        auto it = net_max_clear->find(t->net);
        if (it != net_max_clear->end()) net_clear = it->second;
    }

    for (int s = 0; s < 8; ++s) {
        double dx = kExitDx[s], dy = kExitDy[s];
        double norm = std::sqrt(dx * dx + dy * dy);
        dx /= norm;
        dy /= norm;
        // Direction-dependent pad extent (Issue #56): the ray must clear THIS
        // direction's copper plus one clearance gap plus the trace half-width.
        Coord len = base_len + static_cast<Coord>(
            std::llround(pad_extent_along(*t, dx, dy)));
        // Never so long that it reaches beyond the local pitch: a ray spanning
        // more than one pad gap invites a foreign pad between the start and the
        // end, and the exact predicates below would then reject the sector for
        // a pad the trace never actually had to pass.
        if (pitch > 0) {
            const Coord cap =
                static_cast<Coord>(std::llround(static_cast<double>(pitch) * 1.25));
            if (len > cap) len = cap;
        }
        if (len < half_w + mm_to_nm(0.01)) len = half_w + mm_to_nm(0.01);
        Point dst{static_cast<Coord>(std::llround(t->pos.x + dx * static_cast<double>(len))),
                  static_cast<Coord>(std::llround(t->pos.y + dy * static_cast<double>(len)))};
        Segment seg{t->pos, dst};
        // Must stay on the board (centreline + half width).
        if (!board.bounds().contains(seg.bounds().expanded(half_w))) continue;
        if (!edge_trace_legal(board.edge_polylines(), seg, route_width_nm,
                              board.defaults.min_copper_edge_clearance_nm))
            continue;
        bool ok = true;
        if (indexed) {
            // Query box covers any pad within net_clear and any keepout within
            // fp.clearance; the exact predicates below are unchanged.
            Coord expand = std::max(net_clear + half_w, fp.clearance_nm + half_w);
            std::vector<int> near = foreign->query(seg.bounds().expanded(expand));
            for (int id : near) {
                const IndexedRect& ir = foreign->item(id);
                if (ir.kind == CopperKind::kPad) {
                    if (ir.index < 0 ||
                        ir.index >= static_cast<int>(board.terminals.size()))
                        continue;
                    const Terminal& o = board.terminals[static_cast<std::size_t>(ir.index)];
                    if (o.id == terminal) continue;
                    std::string cs;
                    Coord c = resolver.requiredClearance(t->net, o.net, t->layer, ctx, &cs);
                    Coord need = c + half_w;
                    if (seg_rect_dist2(seg, o.pad_rect()) < (__int128)need * need &&
                        !pad_seg_clear(o, seg, need)) {
                        ok = false;
                        break;
                    }
                } else if (ir.kind == CopperKind::kMechanicalPad) {
                    // Issue #67: a netless pad is foreign to every net and has
                    // no class of its own, so the applicable clearance is the
                    // board default (RuleResolver returns exactly that for a
                    // missing net). Shape-aware, like the netted branch above.
                    if (ir.index < 0 ||
                        ir.index >= static_cast<int>(board.mechanical_pads.size()))
                        continue;
                    const Terminal& o =
                        board.mechanical_pads[static_cast<std::size_t>(ir.index)];
                    std::string cs;
                    Coord c = resolver.requiredClearance(t->net, -1, t->layer, ctx, &cs);
                    Coord need = c + half_w;
                    if (seg_rect_dist2(seg, o.pad_rect()) < (__int128)need * need &&
                        !pad_seg_clear(o, seg, need)) {
                        ok = false;
                        break;
                    }
                } else if (ir.kind == CopperKind::kKeepout) {
                    if (ir.index < 0 ||
                        ir.index >= static_cast<int>(board.keepouts.size()))
                        continue;
                    const Keepout& ko = board.keepouts[static_cast<std::size_t>(ir.index)];
                    if (!ko.keepout_blocks_trace()) continue;  // via/place-only keepout is not a wire wall
                    if (ko.layer != kAllLayers && ko.layer != t->layer) continue;
                    Coord need = fp.clearance_nm + half_w;
                    if (seg_rect_dist2(seg, ko.rect) < (__int128)need * need) {
                        ok = false;
                        break;
                    }
                }
            }
        } else {
            for (const auto& o : board.terminals) {
                if (o.id == terminal) continue;
                std::string cs;
                Coord c = resolver.requiredClearance(t->net, o.net, t->layer, ctx, &cs);
                Coord need = c + half_w;
                __int128 d2 = seg_rect_dist2(seg, o.pad_rect());
                __int128 need2 = (__int128)need * need;
                if (d2 < need2 && !pad_seg_clear(o, seg, need)) {
                    ok = false;
                    break;
                }
            }
            // Issue #67: same netless-pad wall on the unindexed path, so the
            // two search modes cannot disagree about what is legal.
            if (ok)
                for (const auto& o : board.mechanical_pads) {
                    std::string cs;
                    Coord c = resolver.requiredClearance(t->net, -1, t->layer, ctx, &cs);
                    Coord need = c + half_w;
                    __int128 d2 = seg_rect_dist2(seg, o.pad_rect());
                    __int128 need2 = (__int128)need * need;
                    if (d2 < need2 && !pad_seg_clear(o, seg, need)) {
                        ok = false;
                        break;
                    }
                }
            if (!ok) continue;
            for (const auto& ko : board.keepouts) {
                if (!ko.keepout_blocks_trace()) continue;  // via/place-only keepout is not a wire wall
                if (ko.layer != kAllLayers && ko.layer != t->layer) continue;
                __int128 d2 = seg_rect_dist2(seg, ko.rect);
                Coord need = fp.clearance_nm + half_w;
                if (d2 < (__int128)need * need) {
                    ok = false;
                    break;
                }
            }
        }
        if (ok) out.push_back(s);
    }
    return out;
}

int via_site_count(const Board& board, const RuleResolver& resolver, const FinePitchFootprint& fp,
                   TermId terminal, const SpatialIndex* foreign) {
    const Terminal* t = board.find_terminal(terminal);
    if (!t) return 0;
    // Issue #67: netless pads need the resolver for their clearance, which is
    // the board default; this path has no per-plan context to inherit.
    ElectricalContext ctx;
    ViaStyle style;
    LayerSpan full{board.layers.front().id, board.layers.back().id};
    if (!resolver.select_via(t->net, full, style)) return 0;
    Coord dist = std::max(t->pad_w_nm, t->pad_h_nm) / 2 + style.outer_nm / 2 + fp.clearance_nm;
    if (dist <= 0) dist = mm_to_nm(0.4);
    const bool indexed = foreign != nullptr;
    int count = 0;
    for (int s = 0; s < 8; ++s) {
        double dx = kExitDx[s], dy = kExitDy[s];
        double norm = std::sqrt(dx * dx + dy * dy);
        dx /= norm;
        dy /= norm;
        Point site{static_cast<Coord>(std::llround(t->pos.x + dx * static_cast<double>(dist))),
                   static_cast<Coord>(std::llround(t->pos.y + dy * static_cast<double>(dist)))};
        Rect via_rect = Rect::from_center_size(site, style.outer_nm, style.outer_nm);
        if (!board.bounds().contains(via_rect)) continue;
        if (!edge_disc_legal(board.edge_polylines(), site, style.outer_nm,
                             board.defaults.min_copper_edge_clearance_nm))
            continue;
        bool ok = true;
        if (indexed) {
            std::vector<int> near = foreign->query(via_rect.expanded(fp.clearance_nm));
            for (int id : near) {
                const IndexedRect& ir = foreign->item(id);
                if (ir.kind == CopperKind::kPad) {
                    if (ir.index < 0 ||
                        ir.index >= static_cast<int>(board.terminals.size()))
                        continue;
                    const Terminal& o = board.terminals[static_cast<std::size_t>(ir.index)];
                    if (o.id == terminal) continue;
                    if (rect_gap(via_rect, o.pad_rect()) < fp.clearance_nm) {
                        ok = false;
                        break;
                    }
                } else if (ir.kind == CopperKind::kMechanicalPad) {
                    // Issue #67: a netless pad is a via wall at the board
                    // default clearance, exactly like a netted one is at its
                    // pair clearance.
                    if (ir.index < 0 ||
                        ir.index >= static_cast<int>(board.mechanical_pads.size()))
                        continue;
                    const Terminal& o =
                        board.mechanical_pads[static_cast<std::size_t>(ir.index)];
                    std::string cs;
                    Coord c = resolver.requiredClearance(t->net, -1, t->layer, ctx, &cs);
                    if (!pad_via_clear(o, site, style.outer_nm, c)) {
                        ok = false;
                        break;
                    }
                } else if (ir.kind == CopperKind::kKeepout) {
                    if (ir.index < 0 ||
                        ir.index >= static_cast<int>(board.keepouts.size()))
                        continue;
                    const Keepout& ko = board.keepouts[static_cast<std::size_t>(ir.index)];
                    if (!ko.keepout_blocks_via()) continue;  // wire/place-only keepout is not a via wall
                    if (rect_gap(via_rect, ko.rect) < fp.clearance_nm) {
                        ok = false;
                        break;
                    }
                }
            }
        } else {
            for (const auto& o : board.terminals) {
                if (o.id == terminal) continue;
                if (rect_gap(via_rect, o.pad_rect()) < fp.clearance_nm) {
                    ok = false;
                    break;
                }
            }
            // Issue #67: netless pads wall off a via site too.
            if (ok)
                for (const auto& o : board.mechanical_pads) {
                    std::string cs;
                    Coord c = resolver.requiredClearance(t->net, -1, t->layer, ctx, &cs);
                    if (!pad_via_clear(o, site, style.outer_nm, c)) {
                        ok = false;
                        break;
                    }
                }
            if (!ok) continue;
            for (const auto& ko : board.keepouts) {
                if (!ko.keepout_blocks_via()) continue;  // wire/place-only keepout is not a via wall
                if (rect_gap(via_rect, ko.rect) < fp.clearance_nm) {
                    ok = false;
                    break;
                }
            }
        }
        if (ok) ++count;
    }
    return count;
}

EscapeDensityMap build_escape_density_map(const Board& board, const FinePitchFootprint& fp) {
    EscapeDensityMap m;
    Coord pitch = fp.pitch_nm > 0 ? fp.pitch_nm : mm_to_nm(0.5);
    m.cell_nm = std::max(pitch / 2, mm_to_nm(0.2));
    Coord w = fp.bbox.x2 - fp.bbox.x1, h = fp.bbox.y2 - fp.bbox.y1;
    m.nx = static_cast<int>(std::max<Coord>(1, (w + m.cell_nm - 1) / m.cell_nm));
    m.ny = static_cast<int>(std::max<Coord>(1, (h + m.cell_nm - 1) / m.cell_nm));
    m.cells.assign(m.nx * m.ny, 0.0);
    double cell_area = nm_to_mm(m.cell_nm) * nm_to_mm(m.cell_nm);
    if (cell_area <= 0) cell_area = 1.0;
    for (TermId tid : fp.members) {
        const Terminal* t = board.find_terminal(tid);
        if (!t) continue;
        int ix = static_cast<int>((t->pos.x - fp.bbox.x1) / m.cell_nm);
        int iy = static_cast<int>((t->pos.y - fp.bbox.y1) / m.cell_nm);
        ix = std::clamp(ix, 0, m.nx - 1);
        iy = std::clamp(iy, 0, m.ny - 1);
        m.cells[iy * m.nx + ix] += 1.0 / cell_area;
    }
    for (double v : m.cells) m.peak = std::max(m.peak, v);
    return m;
}

int principal_direction(Point from, Point to) {
    Coord dx = to.x - from.x, dy = to.y - from.y;
    if (dx == 0 && dy == 0) return 0;
    double adx = std::fabs(static_cast<double>(dx));
    double ady = std::fabs(static_cast<double>(dy));
    bool ex = dx > 0, wx = dx < 0, ny = dy > 0, sy = dy < 0;
    if (adx > 2 * ady) return ex ? 0 : 4;
    if (ady > 2 * adx) return ny ? 2 : 6;
    if (ex && ny) return 1;
    if (wx && ny) return 3;
    if (wx && sy) return 5;
    return 7;
}

std::string classify_fanout(const EscapeCandidate& c, Point pad_pos) {
    if (c.vias.empty()) return "none";
    static const Coord kDx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    static const Coord kDy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    const int dir = ((c.principal_dir % 8) + 8) % 8;
    const Point v = c.vias.front().pos;
    const Coord vx = v.x - pad_pos.x;
    const Coord vy = v.y - pad_pos.y;
    // Offset along the principal ray vs perpendicular to it (exact integer).
    const __int128 along =
        static_cast<__int128>(vx) * kDx[dir] + static_cast<__int128>(vy) * kDy[dir];
    const __int128 cross =
        static_cast<__int128>(vx) * kDy[dir] - static_cast<__int128>(vy) * kDx[dir];
    const __int128 abs_cross = cross < 0 ? -cross : cross;
    const __int128 abs_along = along < 0 ? -along : along;
    if (abs_along == 0 && abs_cross == 0) return "inline";  // via at the pad
    // Inline when the via lies on the principal ray (a quarter-ray tolerance).
    return abs_cross * 4 <= abs_along ? "inline" : "staggered";
}

std::string candidate_signature(int portal_id, int principal_dir,
                                const std::string& layer_strategy,
                                const std::string& via_class, int channel_count) {
    std::ostringstream ss;
    ss << "p" << portal_id << "|d" << principal_dir << "|" << layer_strategy << "|" << via_class
       << "|ch" << channel_count;
    return ss.str();
}

// Exact direct-escape legality for one segment (arbitrary angle), mirroring the
// escape_candidate_legal gate (keepouts with worst-case clearance, foreign
// pads/traces/vias with pair clearance, on-board copper). Integer-exact.
bool direct_seg_legal(const Board& work, const RuleResolver& resolver,
                      const ElectricalContext& ctx, NetId net, const Segment& s, Coord half_w,
                      LayerId layer, Coord max_clear) {
    if (!work.bounds().contains(s.bounds().expanded(half_w))) return false;
    if (!edge_trace_legal(work.edge_polylines(), s, 2 * half_w,
                          work.defaults.min_copper_edge_clearance_nm))
        return false;
    for (const auto& ko : work.keepouts) {
        if (!ko.keepout_blocks_trace()) continue;  // via/place-only keepout is not a wire wall
        if (ko.layer != kAllLayers && ko.layer != layer) continue;
        __int128 d2 = seg_rect_dist2(s, ko.rect);
        Coord need = max_clear + half_w;
        if (d2 < (__int128)need * need) return false;
    }
    for (const auto& o : work.terminals) {
        if (o.net == net || o.layer != layer) continue;
        std::string cs;
        Coord need = resolver.requiredClearance(net, o.net, layer, ctx, &cs) + half_w;
        if (seg_rect_dist2(s, o.pad_rect()) < (__int128)need * need &&
            !pad_seg_clear(o, s, need))
            return false;
    }
    // Issue #67: netless copper is foreign to every net at the board default
    // clearance; without this the direct-escape fast path could propose a leg
    // straight through a mounting land.
    for (const auto& o : work.mechanical_pads) {
        if (o.layer != layer) continue;
        std::string cs;
        Coord need = resolver.requiredClearance(net, -1, layer, ctx, &cs) + half_w;
        if (seg_rect_dist2(s, o.pad_rect()) < (__int128)need * need &&
            !pad_seg_clear(o, s, need))
            return false;
    }
    for (const auto& o : work.traces) {
        if (o.net == net || o.layer != layer) continue;
        std::string cs;
        Coord need = resolver.requiredClearance(net, o.net, layer, ctx, &cs);
        __int128 rhs = (__int128)2 * need + 2 * half_w + o.width_nm;
        if ((__int128)4 * seg_seg_dist2(s, o.segment()) < rhs * rhs) return false;
    }
    for (const auto& v : work.vias) {
        if (v.net == net) continue;
        LayerId lo = std::min(v.top_layer, v.bottom_layer);
        LayerId hi = std::max(v.top_layer, v.bottom_layer);
        if (layer < lo || layer > hi) continue;
        std::string cs;
        Coord need = resolver.requiredClearance(net, v.net, layer, ctx, &cs);
        Rect via_rect = Rect::from_center_size(v.pos, v.outer_d_nm, v.outer_d_nm);
        __int128 rhs = (__int128)2 * need + 2 * half_w;
        if ((__int128)4 * seg_rect_dist2(s, via_rect) < rhs * rhs) return false;
    }
    for (const auto& z : work.planes) {
        if (z.net == net || z.layer != layer) continue;
        if (z.refill) continue;  // derived copper: re-poured around new copper
        std::string cs;
        Coord need = resolver.requiredClearance(net, z.net, layer, ctx, &cs);
        if (!plane_seg_provably_far(s, z.poly, need + half_w, z.bbox_ptr(), z.index_ptr()))
            return false;
    }
    return true;
}

// Direct Manhattan escape attempt: straight when aligned, else the first
// legal elbow order. No graph, no A* (microseconds). False when the pad
// cannot reach this portal without crossing foreign copper.
// max_clear_nm is the worst-case pair clearance for the pad's net, hoisted
// by the caller: it is identical for every portal/phase of the pad.
bool try_direct_candidate(const Board& work, const RuleResolver& resolver,
                          const ElectricalContext& ctx, const FinePitchFootprint& fp,
                          const Terminal& t, const EscapePortal& portal, Coord width,
                          bool is_neck, Coord max_clear_nm, bool octilinear_only,
                          EscapeCandidate& out) {
    Coord half_w = width / 2;
    const Coord max_clear = std::max(fp.clearance_nm, max_clear_nm);
    const Point a = t.pos, b = portal.pos;
    Point elbow{};
    bool has_elbow = false;
    // Issue #17: prefer the direct arbitrary-angle segment when exactly
    // legal (a clear diagonal is one natural segment, never 45-straight-45
    // or an elbow). Manhattan elbows are the fallback only.
    // Octilinear mode: the direct leg is acceptable only when it already lies
    // on the 0/45/90 grid. An axis-aligned leg is handled further down; a
    // perfect 45 is one natural segment and stays. Anything else is refused so
    // the elbow fallback (or A* in the caller) emits grid-aligned copper
    // instead of an arbitrary chord.
    const bool direct_on_grid =
        a.x == b.x || a.y == b.y ||
        (a.x > b.x ? a.x - b.x : b.x - a.x) == (a.y > b.y ? a.y - b.y : b.y - a.y);
    if (a == b) {
        // Degenerate: pad already at the portal; no copper needed.
    } else if (direct_seg_legal(work, resolver, ctx, t.net, {a, b}, half_w, t.layer,
                                max_clear) &&
               (!octilinear_only || direct_on_grid)) {
        // Single natural-angle segment; handled by the shared epilogue.
    } else if (a.x == b.x || a.y == b.y) {
        return false;
    } else {
        Point e1{b.x, a.y}, e2{a.x, b.y};
        if (direct_seg_legal(work, resolver, ctx, t.net, {a, e1}, half_w, t.layer, max_clear) &&
            direct_seg_legal(work, resolver, ctx, t.net, {e1, b}, half_w, t.layer, max_clear)) {
            elbow = e1;
            has_elbow = true;
        } else if (direct_seg_legal(work, resolver, ctx, t.net, {a, e2}, half_w, t.layer,
                                    max_clear) &&
                   direct_seg_legal(work, resolver, ctx, t.net, {e2, b}, half_w, t.layer,
                                    max_clear)) {
            elbow = e2;
            has_elbow = true;
        } else {
            return false;
        }
    }
    out.terminal = t.id;
    out.portal_id = portal.id;
    out.portal_pos = portal.pos;
    out.principal_dir = principal_direction(a, b);
    out.layer_strategy = "same-layer";
    out.traces.clear();
    out.vias.clear();
    if (!has_elbow) {
        if (!(a == b)) out.traces.push_back({t.net, t.layer, a, b, width});
    } else {
        out.traces.push_back({t.net, t.layer, a, elbow, width});
        if (!(elbow == b)) out.traces.push_back({t.net, t.layer, elbow, b, width});
    }
    out.length_nm = euclid_len_nm(a, has_elbow ? elbow : b) +
                    (has_elbow ? euclid_len_nm(elbow, b) : 0);
    out.via_count = 0;
    out.width_nm = width;
    out.use_neckdown = is_neck;
    out.via_class = "";
    out.cost = static_cast<double>(out.length_nm + (has_elbow ? 500000 : 0));
    out.signature = candidate_signature(portal.id, out.principal_dir, out.layer_strategy,
                                        "none", fp.channel_count);
    return true;
}

std::vector<TermId> EscapePlanner::eligibility_order(
    const Board& board, const RuleResolver& resolver, const ElectricalContext& ctx,
    const FinePitchFootprint& fp, const std::map<TermId, int>& depth,
    const std::map<TermId, std::vector<int>>& exit_sectors,
    const std::map<TermId, int>& via_sites, const std::map<TermId, double>& density,
    const std::map<TermId, double>& downstream) {
    (void)board;
    (void)resolver;
    (void)ctx;
    std::vector<TermId> order = fp.members;
    std::sort(order.begin(), order.end(), [&](TermId a, TermId b) {
        int da = depth.count(a) ? depth.at(a) : 0;
        int db = depth.count(b) ? depth.at(b) : 0;
        if (da != db) return da > db;  // centre depth ALWAYS outranks
        std::size_t ea = exit_sectors.count(a) ? exit_sectors.at(a).size() : 8;
        std::size_t eb = exit_sectors.count(b) ? exit_sectors.at(b).size() : 8;
        if (ea != eb) return ea < eb;  // fewest legal exits
        int va = via_sites.count(a) ? via_sites.at(a) : 8;
        int vb = via_sites.count(b) ? via_sites.at(b) : 8;
        if (va != vb) return va < vb;  // fewest via opportunities
        double na = density.count(a) ? density.at(a) : 0;
        double nb = density.count(b) ? density.at(b) : 0;
        if (na != nb) return na > nb;  // highest escape density
        double ca = downstream.count(a) ? downstream.at(a) : 0;
        double cb = downstream.count(b) ? downstream.at(b) : 0;
        if (ca != cb) return ca > cb;  // highest contention/difficulty
        return a < b;                  // stable terminal id
    });
    return order;
}

namespace {

// Full-board legality re-check for a candidate produced on a corridor-filtered
// graph. Corridor filtering makes search cheap; this gate keeps it honest: a
// candidate is committable only when its copper keeps required clearance to
// ALL committed copper (not just the corridor subset), stays on-board, and
// respects keepouts. Same integer-exact semantics as the verifier.
bool escape_candidate_legal(const Board& work, const RuleResolver& resolver,
                            const ElectricalContext& ctx, NetId net,
                            const EscapeCandidate& c) {
    Coord max_clear = 0;
    for (const auto& other : work.nets) {
        if (other.id == net) continue;
        std::string cs;
        max_clear = std::max(max_clear, resolver.requiredClearance(net, other.id, 0, ctx, &cs));
    }
    auto seg_ok = [&](const Segment& s, Coord half_w, LayerId layer) -> bool {
        if (!work.bounds().contains(s.bounds().expanded(half_w))) return false;
        if (!edge_trace_legal(work.edge_polylines(), s, 2 * half_w,
                              work.defaults.min_copper_edge_clearance_nm))
            return false;
        for (const auto& ko : work.keepouts) {
            if (!ko.keepout_blocks_trace()) continue;  // via/place-only keepout is not a wire wall
            if (ko.layer != kAllLayers && ko.layer != layer) continue;
            __int128 d2 = seg_rect_dist2(s, ko.rect);
            Coord need = max_clear + half_w;
            if (d2 < (__int128)need * need) return false;
        }
        for (const auto& o : work.terminals) {
            if (o.net == net || o.layer != layer) continue;
            std::string cs;
            Coord need = resolver.requiredClearance(net, o.net, layer, ctx, &cs) + half_w;
            if (seg_rect_dist2(s, o.pad_rect()) < (__int128)need * need &&
                !pad_seg_clear(o, s, need))
                return false;
        }
        // Issue #67: netless copper walls the escape candidate at the board
        // default clearance.
        for (const auto& o : work.mechanical_pads) {
            if (o.layer != layer) continue;
            std::string cs;
            Coord need = resolver.requiredClearance(net, -1, layer, ctx, &cs) + half_w;
            if (seg_rect_dist2(s, o.pad_rect()) < (__int128)need * need &&
                !pad_seg_clear(o, s, need))
                return false;
        }
        for (const auto& o : work.traces) {
            if (o.net == net || o.layer != layer) continue;
            std::string cs;
            Coord need = resolver.requiredClearance(net, o.net, layer, ctx, &cs);
            __int128 rhs = (__int128)2 * need + 2 * half_w + o.width_nm;
            if ((__int128)4 * seg_seg_dist2(s, o.segment()) < rhs * rhs) return false;
        }
        for (const auto& v : work.vias) {
            if (v.net == net) continue;
            LayerId lo = std::min(v.top_layer, v.bottom_layer);
            LayerId hi = std::max(v.top_layer, v.bottom_layer);
            if (layer < lo || layer > hi) continue;
            std::string cs;
            Coord need = resolver.requiredClearance(net, v.net, layer, ctx, &cs);
            Rect via_rect = Rect::from_center_size(v.pos, v.outer_d_nm, v.outer_d_nm);
            __int128 rhs = (__int128)2 * need + 2 * half_w;
            if ((__int128)4 * seg_rect_dist2(s, via_rect) < rhs * rhs) return false;
        }
        // Foreign pours are copper too. Without this the escape gate accepts a
        // stub that runs straight through a GND/VCC plane: the full-board
        // verifier then rejects the commit, or worse, the same net stitches.
        for (const auto& z : work.planes) {
            if (z.net == net || z.layer != layer) continue;
            if (z.refill) continue;  // derived copper: re-poured around new copper
            std::string cs;
            Coord need = resolver.requiredClearance(net, z.net, layer, ctx, &cs);
            if (!plane_seg_provably_far(s, z.poly, need + half_w, z.bbox_ptr(), z.index_ptr()))
                return false;
        }
        return true;
    };
    for (const auto& t : c.traces) {
        if (!seg_ok(t.segment(), t.width_nm / 2, t.layer)) return false;
    }
    for (const auto& v : c.vias) {
        Rect via_rect = Rect::from_center_size(v.pos, v.outer_d_nm, v.outer_d_nm);
        if (!work.bounds().contains(via_rect)) return false;
        if (!edge_disc_legal(work.edge_polylines(), v.pos, v.outer_d_nm,
                             work.defaults.min_copper_edge_clearance_nm))
            return false;
        LayerId lo = std::min(v.top_layer, v.bottom_layer);
        LayerId hi = std::max(v.top_layer, v.bottom_layer);
        for (const auto& ko : work.keepouts) {
            if (!ko.keepout_blocks_via()) continue;  // wire/place-only keepout is not a via wall
            if (ko.layer != kAllLayers && (ko.layer < lo || ko.layer > hi)) continue;
            if (rect_gap(via_rect, ko.rect) < max_clear) return false;
        }
        for (const auto& o : work.terminals) {
            if (o.net == net || o.layer < lo || o.layer > hi) continue;
            std::string cs;
            if (rect_gap(via_rect, o.pad_rect()) <
                resolver.requiredClearance(net, o.net, o.layer, ctx, &cs))
                return false;
        }
        // Issue #67: netless pads are via walls too. Shape-aware, because the
        // via barrel is a disc and the land is often round.
        for (const auto& o : work.mechanical_pads) {
            if (o.layer < lo || o.layer > hi) continue;
            std::string cs;
            if (!pad_via_clear(o, v.pos, v.outer_d_nm,
                               resolver.requiredClearance(net, -1, o.layer, ctx, &cs)))
                return false;
        }
        for (const auto& o : work.traces) {
            if (o.net == net || o.layer < lo || o.layer > hi) continue;
            std::string cs;
            Coord need = resolver.requiredClearance(net, o.net, o.layer, ctx, &cs);
            __int128 rhs = (__int128)2 * need + o.width_nm;
            if ((__int128)4 * seg_rect_dist2(o.segment(), via_rect) < rhs * rhs) return false;
        }
        for (const auto& z : work.planes) {
            if (z.net == net || z.layer < lo || z.layer > hi) continue;
            if (z.refill) continue;  // derived copper: re-poured around new vias
            std::string cs;
            Coord need = resolver.requiredClearance(net, z.net, z.layer, ctx, &cs);
            // A via barrel is a disc, not its bounding square: use the disc form
            // so a legal barrel is not rejected by its own bbox corner.
            if (!plane_via_provably_far(v.pos, v.outer_d_nm, z.poly, need, z.bbox_ptr(), z.index_ptr()))
                return false;
        }
    }
    return true;
}

// Convert an A* path over a sparse graph into committable escape geometry.
bool path_to_candidate(const SparseRoutingGraph& graph, const AStarResult& res, NetId net,
                       LayerId layer, Coord width, const ViaStyle& style, bool have_via,
                       const std::string& via_class, TermId terminal, const EscapePortal& portal,
                       int channel_count, EscapeCandidate& out) {
    if (!res.found) return false;
    out.terminal = terminal;
    out.portal_id = portal.id;
    out.portal_pos = portal.pos;
    out.width_nm = width;
    out.via_class = have_via ? style.name : "";
    (void)via_class;
    bool saw_via = false;
    Point first_via_pt{};
    bool have_first_via = false;
    Coord total = 0;
    for (std::size_t i = 0; i < res.edge_path.size(); ++i) {
        int u = res.node_path[i];
        const SparseEdge& e = graph.edges(u)[res.edge_path[i]];
        const SparseNode& nu = graph.nodes()[u];
        const SparseNode& nv = graph.nodes()[e.to];
        if (e.is_via) {
            saw_via = true;
            if (!have_first_via) {
                first_via_pt = nu.p;
                have_first_via = true;
            }
            Via v;
            v.net = net;
            v.pos = nu.p;
            v.top_layer = std::min(nu.layer, nv.layer);
            v.bottom_layer = std::max(nu.layer, nv.layer);
            v.outer_d_nm = style.outer_nm;
            v.hole_d_nm = style.hole_nm;
            v.via_class = style.name;
            out.vias.push_back(v);
        } else if (e.dir2 >= 0) {
            out.traces.push_back({net, nu.layer, nu.p, e.elbow, width});
            total += euclid_len_nm(nu.p, e.elbow);
            if (!(e.elbow == nv.p)) {
                out.traces.push_back({net, nu.layer, e.elbow, nv.p, width});
                total += euclid_len_nm(e.elbow, nv.p);
            }
        } else {
            if (!(nu.p == nv.p)) {
                out.traces.push_back({net, nu.layer, nu.p, nv.p, width});
                total += euclid_len_nm(nu.p, nv.p);
            }
        }
    }
    out.length_nm = total;
    out.via_count = static_cast<int>(out.vias.size());
    out.cost = static_cast<double>(res.cost_nm);
    (void)layer;
    // Layer strategy from actual geometry.
    const Terminal* t = nullptr;
    (void)t;
    if (!saw_via) {
        out.layer_strategy = "same-layer";
    } else {
        // Dogbone: first via very close to the pad (short stub).
        // Via-first: via at/near the pad. Multilayer: via deeper in the route.
        // We distinguish dogbone vs via-first by stub length.
        Coord stub = have_first_via ? manhattan(graph.nodes()[res.node_path.front()].p, first_via_pt)
                                    : 0;
        // Pitch-scale threshold is applied by the caller via channel context;
        // here use 1mm as the dogbone stub boundary (documented).
        if (stub <= 1000000LL) {
            // Both via-first and dogbone start at the pad; dogbone implies a
            // short surface stub before the via, via-first implies the via is
            // effectively at the pad. Sparse-graph paths start exactly at the
            // pad centre, so stub==0 reads as via-first.
            out.layer_strategy = stub == 0 ? "via-first" : "dogbone";
        } else {
            out.layer_strategy = "multilayer";
        }
        // Refine: single-via short escapes are dogbone by construction.
        if (out.via_count == 1 && total <= 2000000LL && out.layer_strategy == "via-first")
            out.layer_strategy = "dogbone";
    }
    // Principal direction from pad to portal.
    if (!res.node_path.empty()) {
        Point src = graph.nodes()[res.node_path.front()].p;
        out.principal_dir = principal_direction(src, portal.pos);
    }
    out.signature = candidate_signature(portal.id, out.principal_dir, out.layer_strategy,
                                        have_via ? style.name : "none", channel_count);
    return true;
}

}  // namespace

namespace {

// ---- S1 escape parallelism: deterministic fan-out ----
//
// Same std::thread stride idiom as the parallel global epochs (engine.cpp
// worker_fn): indexed slots, join, then a serial deterministic merge, so
// worker completion order never affects the result. Two levels:
//
//   L1: footprints plan on independent scratch boards, merged in component
//       order (the detector sorts by component; slots preserve it).
//   L2: one pad's fallback portal attempts (same-layer / multilayer A* per
//       portal, per pass) run concurrently; a serial selection pass replays
//       the legacy early-exit logic over the precomputed results.
//
// L2 exactness: the legacy loop accumulates candidates with note() (a map
// merge keeping the cheaper cost per signature), which is commutative, so
// the map after portals 0..i is independent of computation order. Attempted
// sets are deterministic prefixes of the portal order (first index reaching
// k_best, first non-empty, tried caps), all computable from the attempt
// results. Selection therefore yields the identical by_sig map. Only the
// deadline path is timing-dependent (wall clock, as in serial), keeping the
// same coarse semantics (timed_out flag, partial results, in-flight pad
// discarded).

// One A* attempt (portal x layer strategy) of a pad's fallback phase.
// Mirrors one half of the legacy collect_on lambda (same-layer OR
// multilayer), including the corridor/wide window selection, graph build,
// A* run, candidate conversion and full-board simplify. Deterministic given
// its inputs; reads work/resolver/ctx only.
struct FallbackAttempt {
    EscapePortal portal;
    bool wide_window = false;  // true: safety-net window; false: pad->portal corridor
    Rect wide_rect{};          // valid when wide_window
    Coord corridor_width_nm = 0;  // corridor expansion width (route width of the pass)
    Coord route_width_nm = 0;
    bool is_neck = false;
    bool to_alt_layer = false;  // false: same-layer; true: terminal -> alt layer
    // Output (written by exactly one worker; read after join).
    bool found = false;
    EscapeCandidate candidate;
};

void run_fallback_attempt(const Board& work, const RuleResolver& resolver,
                          const ElectricalContext& ctx, const FinePitchFootprint& fp,
                          const Terminal& t, const ViaStyle& style, bool have_via,
                          const std::vector<double>& pad_layer_mult, const AStarConfig& cfg,
                          LayerId alt_layer, Coord pitch_nm, const FallbackAttempt& spec,
                          const std::chrono::steady_clock::time_point& deadline,
                          std::atomic<bool>& aborted, bool octilinear, FallbackAttempt& out) {
    out = spec;
    out.found = false;
    // Shared route-command deadline (7bd2191), observed at the same logical
    // points the serial collect_on used (entry + after the bounded search).
    auto expired_here = [&]() {
        if (aborted.load()) return true;
        if (std::chrono::steady_clock::now() >= deadline) {
            aborted.store(true);
            return true;
        }
        return false;
    };
    if (expired_here()) return;
    Board local;
    if (spec.wide_window) {
        local = local_escape_board(work, spec.wide_rect);
    } else {
        Rect corridor = Rect::from_points(t.pos, spec.portal.pos)
                            .expanded(2 * pitch_nm + spec.corridor_width_nm + fp.clearance_nm);
        local = local_escape_board(work, corridor);
    }
    LayerId target = spec.to_alt_layer ? alt_layer : t.layer;
    // Octilinear: this escape graph must obey the same "no direct
    // arbitrary-angle chord" rule as the main router, or a pad exit could
    // still reintroduce one after the guard passed elsewhere.
    SparseGraphBudget escape_budget;
    escape_budget.octilinear = octilinear;
    SparseRoutingGraph g = SparseRoutingGraph::build(local, resolver, t.net, t.pos,
                                                     spec.portal.pos, t.layer, target,
                                                     spec.route_width_nm, ctx, escape_budget);
    AStarResult res = astar_route(g, pad_layer_mult, cfg);
    if (expired_here()) return;
    if (!res.found) return;
    EscapeCandidate c;
    if (!path_to_candidate(g, res, t.net, t.layer, spec.route_width_nm, style, have_via, "",
                           t.id, spec.portal, fp.channel_count, c))
        return;
    c.use_neckdown = spec.is_neck;
    // Octilinear: the escape simplifier short-cuts waypoints the same way the
    // main one does, so it gets the same grid restriction.
    SimplifyOptions sopts;
    sopts.octilinear = octilinear;
    if (simplify_escape_traces(work, resolver, ctx, t.net, c.traces, sopts)) {
        c.length_nm = 0;
        for (const auto& s : c.traces) c.length_nm += euclid_len_nm(s.a, s.b);
    }
    out.found = true;
    out.candidate = c;
}

// Stride fan-out over indexed tasks (parallel-epoch idiom): workers==1 runs
// inline; otherwise a short-lived std::thread pool with join. fn(k) must
// touch only slot k (plus shared read-only state).
template <typename Fn>
void fan_out_tasks(std::size_t n, int workers, Fn&& fn) {
    if (n == 0) return;
    int w = std::max(1, std::min<int>(workers, static_cast<int>(n)));
    if (w == 1) {
        for (std::size_t k = 0; k < n; ++k) fn(k);
        return;
    }
    std::vector<std::thread> pool;
    pool.reserve(static_cast<std::size_t>(w));
    for (int t = 0; t < w; ++t) {
        pool.emplace_back([&, t] {
            for (std::size_t k = static_cast<std::size_t>(t); k < n;
                 k += static_cast<std::size_t>(w))
                fn(k);
        });
    }
    for (auto& th : pool) th.join();
}

}  // namespace

namespace {

// Pad census for an EscapeResult. Kept in one place so the parallel and serial
// paths cannot drift, and so "already poured" pads are counted as their own
// category instead of being silently reported as failures.
void tally_pads(EscapeResult& result) {
    for (const auto& fp : result.footprints) {
        // Pads on single-terminal nets are booked in their own bucket below;
        // counting them here too would double-count them and report them as
        // infeasible when nothing was ever asked of them.
        const std::set<TermId> no_route(fp.no_route_terminals.begin(),
                                       fp.no_route_terminals.end());
        for (const auto& p : fp.pads) {
            if (no_route.count(p.terminal) != 0) continue;
            ++result.pads_total;
            if (p.has_viable)
                ++result.pads_with_candidates;
            else
                ++result.pads_infeasible;
        }
        for (TermId tid : fp.poured_terminals) {
            ++result.pads_total;
            ++result.pads_already_poured;
            result.poured_terminals.push_back(tid);
        }
        for (TermId tid : fp.no_route_terminals) {
            ++result.pads_total;
            ++result.pads_no_route;
            result.no_route_terminals.push_back(tid);
        }
    }
}

}  // namespace

EscapeResult EscapePlanner::plan(const Board& board, const RuleResolver& resolver,
                                 const ElectricalContext& ctx) const {
    EscapeResult result;
    const auto expired = [&]() {
        return std::chrono::steady_clock::now() >= options_.deadline;
    };
    FinePitchDetector detector;
    std::vector<FinePitchFootprint> fps = detector.detect(board, resolver, ctx);
    // Worker count via the existing pool infrastructure (explicit --threads
    // wins, 0 = auto). Footprint results merge in component order, so the
    // worker count never changes the committed geometry.
    const int workers = resolve_worker_threads(options_.threads);
    // Shared per-plan spatial index of foreign pads + keepouts, plus the
    // per-net max foreign clearance that sizes the query box. The per-pad
    // exit-sector / via-site scans touch only nearby geometry instead of
    // walking every terminal and keepout for every pad. Built once on the
    // immutable base board (footprint planning never mutates `board`) and
    // read-only across the footprint fan-out; exact predicates are unchanged.
    SpatialIndex pad_index(mm_to_nm(1.0));
    for (std::size_t i = 0; i < board.terminals.size(); ++i) {
        const Terminal& t = board.terminals[i];
        pad_index.insert(
            {t.pad_rect(), t.net, t.layer, CopperKind::kPad, static_cast<int>(i)});
    }
    // Issue #67: netless pads belong in the foreign-copper index or the
    // windowed escape search cannot see them at all.
    for (std::size_t i = 0; i < board.mechanical_pads.size(); ++i) {
        const Terminal& t = board.mechanical_pads[i];
        pad_index.insert({t.pad_rect(), -1, t.layer, CopperKind::kMechanicalPad,
                          static_cast<int>(i)});
    }
    for (std::size_t i = 0; i < board.keepouts.size(); ++i) {
        const Keepout& k = board.keepouts[i];
        pad_index.insert({k.rect, -1, k.layer, CopperKind::kKeepout, static_cast<int>(i)});
    }
    std::map<NetId, Coord> net_max_clear;
    for (const auto& net : board.nets) {
        Coord mc = 0;
        for (const auto& other : board.nets) {
            if (other.id == net.id) continue;
            std::string cs;
            mc = std::max(mc, resolver.requiredClearance(net.id, other.id, 0, ctx, &cs));
        }
        net_max_clear[net.id] = mc;
    }
    // S1 escape parallelism, level 1: several footprints plan on independent
    // scratch boards and merge deterministically (detector sorts by
    // component; slots preserve it). Single-footprint boards keep the legacy
    // shared scratch below (bit-identical accumulation).
    if (fps.size() > 1 && workers > 1) {
        if (expired()) {
            result.timed_out = true;
            return result;
        }
        // Bound footprint slots by the router memory budget (same
        // memory_bounded_batch_width infrastructure as the global epochs):
        // one scratch board plus fallback search state per slot.
        const int slots = std::max(
            1, std::min({workers, static_cast<int>(fps.size()),
                         memory_bounded_batch_width(static_cast<int>(fps.size()),
                                                    kRouterMemoryBudgetBytes,
                                                    kPerCandidateBytes)}));
        // Split the remaining worker budget across intra-pad fallback
        // fan-out so total concurrency stays bounded by workers.
        const int pad_threads = std::max(1, workers / slots);
        std::vector<FootprintEscapeResult> out(fps.size());
        std::atomic<bool> aborted{false};
        fan_out_tasks(fps.size(), slots, [&](std::size_t i) {
            Board work = board;  // per-footprint scratch (own commits only)
            out[i] = plan_one_footprint(board, resolver, ctx, fps[i], work, aborted,
                                        pad_threads, &pad_index, &net_max_clear);
        });
        for (auto& fr : out) result.footprints.push_back(std::move(fr));
        result.timed_out = aborted.load();
        tally_pads(result);
        return result;
    }
    std::atomic<bool> aborted{false};
    // Single footprint: the scratch board accumulates committed escape stubs
    // so later (shallower) pads route around earlier (deeper) copper: the
    // centre-out mechanism. Multi-footprint serial runs keep per-footprint
    // scratches so the 1-worker result matches the parallel merge exactly.
    const bool share_work = (fps.size() <= 1);
    Board shared_work = board;
    const int pad_threads = workers;
    for (std::size_t fi = 0; fi < fps.size(); ++fi) {
        if (expired()) {
            aborted.store(true);
            break;
        }
        FootprintEscapeResult fr;
        if (share_work) {
            fr = plan_one_footprint(board, resolver, ctx, fps[fi], shared_work, aborted,
                                    pad_threads, &pad_index, &net_max_clear);
        } else {
            Board work = board;
            fr = plan_one_footprint(board, resolver, ctx, fps[fi], work, aborted,
                                    /*pad_threads=*/1, &pad_index, &net_max_clear);
        }
        result.footprints.push_back(std::move(fr));
        if (aborted.load()) break;
    }

    result.timed_out = aborted.load();
    result.fanout_pattern = options_.fanout_pattern;
    result.fanout_dir = options_.fanout_dir;
    for (const auto& fp : result.footprints) result.fanout_filtered += fp.fanout_filtered;
    tally_pads(result);
    return result;
}

FootprintEscapeResult EscapePlanner::plan_one_footprint(
    const Board& board, const RuleResolver& resolver, const ElectricalContext& ctx,
    const FinePitchFootprint& fp, Board& work, std::atomic<bool>& aborted,
    int pad_threads, const SpatialIndex* foreign,
    const std::map<NetId, Coord>* net_max_clear) const {
    const auto expired = [&]() {
        if (aborted.load()) return true;
        if (std::chrono::steady_clock::now() >= options_.deadline) {
            aborted.store(true);
            return true;
        }
        return false;
    };
    CentreDepthAnalyzer depth_analyzer;
    DensityEstimator density_est;
    FootprintEscapeResult fr;
        fr.footprint = fp;
        fr.boundary = build_escape_boundary(board, fp, 0);
        fr.density_map = build_escape_density_map(board, fp);

        std::map<TermId, int> depth = depth_analyzer.analyze(board, fp);
        // Per-pad analysis is read-only w.r.t. the base board (exit
        // sectors, via sites, density, downstream difficulty), so it fans
        // out over pads into indexed slots; maps are filled serially below
        // in member order (std::map order is key-sorted anyway), keeping
        // eligibility input bit-identical.
        struct PadAnalysis {
            TermId tid = -1;
            bool has_terminal = false;
            bool no_route = false;
            std::vector<int> exits;
            int vias = 0;
            double dens = 0.0;
            double downstream = 0.0;
        };
        std::vector<PadAnalysis> analysis(fp.members.size());
        for (std::size_t i = 0; i < fp.members.size(); ++i) analysis[i].tid = fp.members[i];
        // Already-connected pads need no escape.
        //
        // A pad sitting inside its OWN net's pour is electrically connected
        // copper already: there is nothing to exit to. Before pours were
        // imported (279 islands on drone-arm main) every pad genuinely needed a
        // stub, so this was invisible. With them imported, planning an exit for
        // a pad that is already poured means building windowed sparse graphs and
        // running A* waves per portal for a connection that already exists:
        // measured 203 pads -> 1502 graph builds -> 277s of a 420s budget, with
        // 90 pads then reported infeasible anyway.
        //
        // The test is exact and cheap: the pad centre or any pad corner inside a
        // same-net, same-layer island. Containment uses the polygon itself, so a
        // pad merely NEAR a pour still escapes normally.
        std::vector<std::uint8_t> already_poured(fp.members.size(), 0);
        for (std::size_t i = 0; i < fp.members.size(); ++i) {
            const Terminal* t = board.find_terminal(fp.members[i]);
            if (!t) continue;
            const Rect pr = t->pad_rect();
            const Point probes[5] = {pr.center(), {pr.x1, pr.y1}, {pr.x2, pr.y1},
                                     {pr.x1, pr.y2}, {pr.x2, pr.y2}};
            for (const auto& z : board.planes) {
                if (z.net != t->net || z.layer != t->layer) continue;
                for (const Point& p : probes) {
                    if (plane_poly_contains(z.poly, p)) {
                        already_poured[i] = 1;
                        break;
                    }
                }
                if (already_poured[i]) break;
            }
        }
        // Pads on single-terminal nets cannot be escaped to anything, and no
        // consumer will ever ask for them: taskgen skips nets with fewer than
        // two terminals (engine.cpp: `if (net.terminals.size() < 2) continue;`)
        // and the verifier's connectivity test skips them identically. Planning
        // an exit for them used to burn real budget and then land in the
        // failure census as "infeasible", which misreported the escape health:
        // measured on drone-arm main, 56 of 190 "infeasible" pads were
        // single-terminal pads (mostly KiCad `unconnected-(U30-RESERVED-Pad12)`
        // style no-connects) that never needed copper at all.
        // Count DISTINCT PADS, not terminal records. A pad present on several
        // copper layers is imported as one Terminal per layer, so counting
        // records makes a single-pad net look multi-terminal. Measured on
        // drone-v2: 46 nets are one pad duplicated across 4 layers, and
        // planning an exit for them produced 198 `track_dangling` rows -- a
        // ~10 mm stub from the pad that dead-ends and connects nothing.
        std::map<NetId, std::set<std::tuple<Coord, Coord, std::string, std::string>>>
            net_pads;
        for (const auto& t : board.terminals)
            net_pads[t.net].emplace(t.pos.x, t.pos.y, t.component, t.pin);
        std::vector<std::uint8_t> no_route(fp.members.size(), 0);
        for (std::size_t i = 0; i < fp.members.size(); ++i) {
            const Terminal* t = board.find_terminal(fp.members[i]);
            if (!t) continue;
            auto it = net_pads.find(t->net);
            if (it != net_pads.end() && it->second.size() < 2) no_route[i] = 1;
        }
        for (std::size_t i = 0; i < fp.members.size(); ++i)
            analysis[i].no_route = no_route[i] != 0;
        // An already-expired deadline skips the work entirely (legacy
        // loop-top break semantics: partial footprint, no pads).
        if (!expired()) {
            fan_out_tasks(analysis.size(), pad_threads, [&](std::size_t k) {
                if (aborted.load()) return;
                PadAnalysis& s = analysis[k];
                if (already_poured[k]) return;  // connected by its own pour
                if (no_route[k]) return;        // single-terminal net: nothing to route to
                const Terminal* t = board.find_terminal(s.tid);
                if (!t) return;
                s.has_terminal = true;
                std::string ws;
                Coord w = resolver.requiredTraceWidth(t->net, t->layer, ctx, &ws);
                s.exits =
                    legal_exit_sectors(board, resolver, ctx, fp, s.tid, w, foreign,
                                       net_max_clear);
                s.vias = via_site_count(board, resolver, fp, s.tid, foreign);
                // Terminal-order density index lookup.
                s.dens = density_est.local_density(board, t->pos);
                // Downstream difficulty proxy: escape span + electrical burden.
                // The per-net max foreign clearance is precomputed once per
                // plan (shared, read-only); fall back to the local scan only
                // when the cache is absent.
                Coord max_clear = 0;
                if (net_max_clear != nullptr) {
                    auto it = net_max_clear->find(t->net);
                    if (it != net_max_clear->end()) max_clear = it->second;
                } else {
                    for (const auto& other : board.nets) {
                        if (other.id == t->net) continue;
                        std::string cs;
                        max_clear = std::max(
                            max_clear,
                            resolver.requiredClearance(t->net, other.id, t->layer, ctx, &cs));
                    }
                }
                double span_mm = nm_to_mm(manhattan(t->pos, fp.centroid) +
                                           manhattan(fp.centroid, fr.boundary.rect.center()));
                s.downstream = span_mm + 40.0 * nm_to_mm(w) + 30.0 * nm_to_mm(max_clear) +
                               0.5 * s.dens;
            });
        }
        std::map<TermId, std::vector<int>> exits;
        std::map<TermId, int> vias;
        std::map<TermId, double> dens, downstream;
        std::set<TermId> poured;
        std::set<TermId> no_route_pads;
        for (std::size_t i = 0; i < analysis.size(); ++i) {
            const auto& s = analysis[i];
            if (s.no_route) {
                // Single-terminal net: nothing to connect, so this pad is not
                // part of any escape wave and is not a failure either. Booked
                // in its own counter so pads_total still adds up.
                no_route_pads.insert(s.tid);
                continue;
            }
            if (!s.has_terminal) continue;
            if (already_poured[i]) {
                // Connected by its own pour: not part of any escape wave, and
                // not a failure either. Reported separately so the pad census
                // still adds up (pads_total = escaped + poured + infeasible).
                poured.insert(s.tid);
                continue;
            }
            exits[s.tid] = s.exits;
            vias[s.tid] = s.vias;
            dens[s.tid] = s.dens;
            downstream[s.tid] = s.downstream;
        }
        fr.poured_terminals.assign(poured.begin(), poured.end());
        fr.no_route_terminals.assign(no_route_pads.begin(), no_route_pads.end());
        // Timeout during analysis: the caller merges the partial footprint
        // and stops (legacy push-then-break semantics).
        if (aborted.load()) return fr;

        std::vector<TermId> order =
            eligibility_order(board, resolver, ctx, fp, depth, exits, vias, dens, downstream);
        fr.eligibility_order = order;

        // Layer cost multipliers for A*.
        std::vector<double> layer_mult;
        {
            int max_id = 0;
            for (const auto& l : board.layers) max_id = std::max(max_id, l.id);
            layer_mult.assign(max_id + 1, 1.0);
            for (const auto& l : board.layers)
                if (l.id >= 0 && l.id < static_cast<int>(layer_mult.size()))
                    layer_mult[l.id] = l.cost_multiplier > 0 ? l.cost_multiplier : 1.0;
        }

        // Portals nearest-first per pad are tried; deterministic.
        int elig_idx = 0;
        for (TermId tid : order) {
            if (expired()) break;
            PadEscapeResult pr;
            pr.terminal = tid;
            pr.centre_depth = depth.count(tid) ? depth.at(tid) : 0;
            pr.density = dens.count(tid) ? dens.at(tid) : 0;
            pr.eligibility_index = elig_idx++;
            pr.exit_sectors = exits.count(tid) ? exits.at(tid) : std::vector<int>{};
            pr.via_sites = vias.count(tid) ? vias.at(tid) : 0;
            pr.downstream_difficulty = downstream.count(tid) ? downstream.at(tid) : 0;

            const Terminal* t = board.find_terminal(tid);
            if (!t) {
                pr.has_viable = false;
                pr.infeasibility = {tid, "unknown_terminal", {"terminal id not on board"}, true};
                fr.pads.push_back(pr);
                continue;
            }
            std::string wsource;
            Coord full_w = resolver.requiredTraceWidth(t->net, t->layer, ctx, &wsource);
            // Issue #11: per-pad A* layer bias toward the impedance solution.
            std::vector<double> pad_layer_mult = layer_mult;
            if (const NetInfo* eni = board.find_net(t->net);
                eni && resolver.impedance().has_target(*eni)) {
                full_w = resolver.maxRequiredWidth(t->net, ctx);
                for (const auto& l : board.layers) {
                    double b = resolver.impedanceLayerMultiplier(t->net, l.id);
                    if (l.id >= 0 && l.id < static_cast<int>(pad_layer_mult.size()))
                        pad_layer_mult[l.id] *= b;
                }
            }
            const NetInfo* net_info = board.find_net(t->net);
            // Neckdown option: legal explicit neck only.
            Coord neck_w = 0;
            bool have_neck = false;
            if (net_info && net_info->allow_neckdown && net_info->neck_width_nm > 0 &&
                net_info->neck_width_nm < full_w) {
                have_neck = true;
                neck_w = net_info->neck_width_nm;
            }
            ViaStyle style;
            LayerSpan full{board.layers.front().id, board.layers.back().id};
            bool have_via = resolver.select_via(t->net, full, style);

            // Candidate portals: nearest K-window, deterministic.
            std::vector<EscapePortal> portals = fr.boundary.portals;
            std::sort(portals.begin(), portals.end(), [&](const EscapePortal& a, const EscapePortal& b) {
                Coord da = manhattan(t->pos, a.pos), db = manhattan(t->pos, b.pos);
                if (da != db) return da < db;
                return a.id < b.id;
            });
            if (static_cast<int>(portals.size()) > options_.max_portals_per_pad)
                portals.resize(options_.max_portals_per_pad);

            // Alternate target layer for multilayer diversity.
            LayerId alt_layer = t->layer;
            for (const auto& l : board.layers) {
                if (l.id != t->layer) {
                    alt_layer = l.id;
                    break;
                }
            }
            bool multilayer_possible = (alt_layer != t->layer);

            std::map<std::string, EscapeCandidate> by_sig;
            AStarConfig cfg;
            cfg.max_expansions = options_.max_expansions;
            const Coord pitch2 = pitch_fallback(fp);
            const int kNeed = options_.k_best;
            auto note = [&](EscapeCandidate c) {
                auto it = by_sig.find(c.signature);
                if (it == by_sig.end() || c.cost < it->second.cost) by_sig[c.signature] = c;
            };
            // Issue #24: layer-aware neckdown legality. The neck stub lives on
            // the terminal layer for direct/same-layer escapes and may span
            // the alternate layer for multilayer escapes, so the gate uses
            // the per-layer copper/internal width on every layer the neck
            // could occupy (never the external/default width alone).
            auto neck_ok_on = [&](LayerId layer) -> bool {
                return have_neck && net_info &&
                       resolver.current().neckdown_legal(*net_info, neck_w, pitch2,
                                                         board, layer, ctx);
            };
            auto neck_ok = [&]() -> bool {
                if (!neck_ok_on(t->layer)) return false;
                if (multilayer_possible && !neck_ok_on(alt_layer)) return false;
                return true;
            };

            // Worst-case pair clearance for the direct-legality checks,
            // hoisted out of the per-portal attempts (portal/phase
            // independent, hence bit-identical).
            Coord direct_max_clear = 0;
            for (const auto& other : work.nets) {
                if (other.id == t->net) continue;
                std::string cs;
                direct_max_clear = std::max(
                    direct_max_clear,
                    resolver.requiredClearance(t->net, other.id, t->layer, ctx, &cs));
            }
            // Phase 1: direct escapes (microseconds each, no graph
            // search). Perimeter pads resolve here. Full width is preferred:
            // note() keeps the cheaper candidate on signature ties and the
            // full-width pass runs first.
            for (int phase = 0; phase < 2; ++phase) {
                if (phase == 1 && !neck_ok()) break;
                Coord w = (phase == 0) ? full_w : neck_w;
                bool is_neck = (w != full_w);
                for (const auto& portal : portals) {
                    if (static_cast<int>(by_sig.size()) >= kNeed) break;
                    EscapeCandidate c;
                    if (try_direct_candidate(work, resolver, ctx, fp, *t, portal, w, is_neck,
                                             direct_max_clear, options_.octilinear, c))
                        note(c);
                }
                if (static_cast<int>(by_sig.size()) >= kNeed) break;
            }

            // Phase 2: A* fallback for pads direct cannot escape (deep
            // interior, blocked channels). Corridor-filtered sparse graphs:
            // per (pad, portal) only copper near the pad->portal corridor
            // enters the graph (probe-verified identical outcomes at a
            // fraction of the nodes). Finalists are re-checked against the
            // FULL board below; a full-window pass runs only when the
            // corridor pass finds nothing (recall safety net).
            //
            // Fully surrounded pads (zero legal exit sectors) escape through
            // vias when the stackup allows it: that is the intended
            // multilayer escape for interior rings, and it also bounds the
            // search (no doomed same-layer attempts). Single-layer boards
            // still try same-layer A* as the only option.
            bool interior = pr.exit_sectors.empty();

            // S1 escape parallelism, level 2: fallback portal attempts run
            // concurrently and a serial selection replays the legacy loop
            // exactly (same portals, same order, same early exits over the
            // precomputed results), so the candidate set is bit-identical.
            // One slot per portal; each slot holds the same-layer and/or
            // multilayer attempt plus its output.
            struct PortalSlot {
                FallbackAttempt same;
                bool do_same = false;
                FallbackAttempt multi;
                bool do_multi = false;
            };
            const auto make_spec = [&](const EscapePortal& portal, Coord width, bool is_neck,
                                       bool to_alt, bool wide, const Rect& wide_rect) {
                FallbackAttempt a;
                a.portal = portal;
                a.wide_window = wide;
                a.wide_rect = wide_rect;
                a.corridor_width_nm = width;
                a.route_width_nm = width;
                a.is_neck = is_neck;
                a.to_alt_layer = to_alt;
                return a;
            };
            // Chunked pass: precompute a wave of portal attempts, select in
            // legacy order, and stop early once the pass's stop condition
            // holds (serial would never attempt later portals). One chunk is
            // ~pad_threads attempts (~one wave); a single worker degrades to
            // portal-by-portal, i.e. the legacy work profile.
            const std::size_t pass_chunk =
                static_cast<std::size_t>(std::max(1, pad_threads / 2));
            const auto run_job_range = [&](std::vector<PortalSlot>& slots,
                                           std::size_t base, std::size_t end) {
                std::vector<FallbackAttempt*> jobs;
                for (std::size_t i = base; i < end; ++i) {
                    if (slots[i].do_same) jobs.push_back(&slots[i].same);
                    if (slots[i].do_multi) jobs.push_back(&slots[i].multi);
                }
                fan_out_tasks(jobs.size(), pad_threads, [&](std::size_t k) {
                    run_fallback_attempt(work, resolver, ctx, fp, *t, style, have_via,
                                         pad_layer_mult, cfg, alt_layer, pitch2, *jobs[k],
                                         options_.deadline, aborted, options_.octilinear,
                                         *jobs[k]);
                });
            };
            const auto select_range = [&](std::vector<PortalSlot>& slots, std::size_t base,
                                          std::size_t end, int& tried, int tried_cap,
                                          bool break_on_any, bool via_only) {
                for (std::size_t i = base; i < end; ++i) {
                    if (expired()) break;
                    if (tried >= tried_cap) break;
                    if (break_on_any ? !by_sig.empty()
                                     : static_cast<int>(by_sig.size()) >= kNeed)
                        break;
                    ++tried;
                    auto& s = slots[i];
                    if (!via_only && s.do_same && s.same.found) note(s.same.candidate);
                    if (multilayer_possible && static_cast<int>(by_sig.size()) < kNeed &&
                        s.do_multi && s.multi.found)
                        note(s.multi.candidate);
                    if (aborted.load()) break;
                }
            };
            const auto run_pass = [&](std::vector<PortalSlot>& slots, int tried_cap,
                                      bool break_on_any, bool via_only) {
                int tried = 0;
                for (std::size_t base = 0; base < slots.size();) {
                    if (tried >= tried_cap) break;
                    if (break_on_any ? !by_sig.empty()
                                     : static_cast<int>(by_sig.size()) >= kNeed)
                        break;
                    const std::size_t end = std::min(slots.size(), base + pass_chunk);
                    run_job_range(slots, base, end);
                    select_range(slots, base, end, tried, tried_cap, break_on_any,
                                 via_only);
                    if (aborted.load()) break;
                    base = end;
                }
            };

            if (static_cast<int>(by_sig.size()) < kNeed) {
                bool via_first = interior && multilayer_possible;
                // Wave 1: full-width attempts over the first
                // max_fallback_portals portals.
                std::vector<PortalSlot> wave1;
                for (std::size_t pi = 0;
                     pi < portals.size() &&
                     static_cast<int>(pi) < options_.max_fallback_portals;
                     ++pi) {
                    PortalSlot s;
                    if (!via_first) {
                        s.do_same = true;
                        s.same = make_spec(portals[pi], full_w, false, false, false, Rect{});
                    }
                    if (multilayer_possible) {
                        s.do_multi = true;
                        s.multi = make_spec(portals[pi], full_w, false, true, false, Rect{});
                    }
                    wave1.push_back(s);
                }
                run_pass(wave1, options_.max_fallback_portals, false, via_first);
                if (by_sig.empty()) {
                    const bool want_neck = neck_ok();
                    // Recall safety net window (shared by all safety attempts).
                    Rect wide_rect = fr.boundary.rect.expanded(2 * pitch2 + full_w);
                    std::vector<PortalSlot> wave_neck;
                    if (want_neck) {
                        for (const auto& portal : portals) {
                            PortalSlot s;
                            if (!via_first) {
                                s.do_same = true;
                                s.same = make_spec(portal, neck_w, true, false, false,
                                                   Rect{});
                            }
                            if (multilayer_possible) {
                                s.do_multi = true;
                                s.multi = make_spec(portal, neck_w, true, true, false,
                                                    Rect{});
                            }
                            wave_neck.push_back(s);
                        }
                    }
                    std::vector<PortalSlot> wave_safe;
                    for (std::size_t pi = 0;
                         pi < portals.size() && pi < static_cast<std::size_t>(3); ++pi) {
                        PortalSlot s;
                        s.do_same = true;
                        s.same =
                            make_spec(portals[pi], full_w, false, false, true, wide_rect);
                        if (multilayer_possible) {
                            s.do_multi = true;
                            s.multi = make_spec(portals[pi], full_w, false, true, true,
                                                wide_rect);
                        }
                        wave_safe.push_back(s);
                    }
                    // Neck chunks; the safety jobs ride along in the LAST
                    // neck fan-out (or run alone when neck is skipped) and
                    // are selected only when the legacy gate still holds, so
                    // fully-blocked pads skip a whole wave.
                    if (want_neck) {
                        int tried_neck = 0;
                        for (std::size_t nbase = 0; nbase < wave_neck.size();) {
                            if (!by_sig.empty()) break;
                            const std::size_t nend =
                                std::min(wave_neck.size(), nbase + pass_chunk);
                            if (nend == wave_neck.size()) {
                                // Last neck chunk: piggyback the safety jobs
                                // in the same fan-out (selected below only
                                // when still empty).
                                std::vector<FallbackAttempt*> jobs;
                                for (std::size_t i = nbase; i < nend; ++i) {
                                    if (wave_neck[i].do_same)
                                        jobs.push_back(&wave_neck[i].same);
                                    if (wave_neck[i].do_multi)
                                        jobs.push_back(&wave_neck[i].multi);
                                }
                                for (auto& s : wave_safe) {
                                    if (s.do_same) jobs.push_back(&s.same);
                                    if (s.do_multi) jobs.push_back(&s.multi);
                                }
                                fan_out_tasks(
                                    jobs.size(), pad_threads, [&](std::size_t k) {
                                        run_fallback_attempt(
                                            work, resolver, ctx, fp, *t, style, have_via,
                                            pad_layer_mult, cfg, alt_layer, pitch2,
                                            *jobs[k], options_.deadline, aborted,
                                            options_.octilinear, *jobs[k]);
                                    });
                            } else {
                                run_job_range(wave_neck, nbase, nend);
                            }
                            select_range(wave_neck, nbase, nend, tried_neck,
                                         std::numeric_limits<int>::max(), true, via_first);
                            if (aborted.load()) break;
                            nbase = nend;
                        }
                        if (aborted.load()) break;
                    } else if (!wave_safe.empty()) {
                        run_job_range(wave_safe, 0, wave_safe.size());
                    }
                    if (by_sig.empty()) {
                        int tried_safe = 0;
                        select_range(wave_safe, 0, wave_safe.size(), tried_safe, 3,
                                     true, false);
                    }
                }
            }
            if (aborted.load()) break;

            std::vector<EscapeCandidate> cands;
            for (auto& [sig, c] : by_sig) {
                // Corridor search is optimistic: keep only candidates that are
                // legal against the full committed board.
                if (escape_candidate_legal(work, resolver, ctx, t->net, c)) cands.push_back(c);
            }
            std::sort(cands.begin(), cands.end(), [](const EscapeCandidate& a, const EscapeCandidate& b) {
                if (a.cost != b.cost) return a.cost < b.cost;
                return a.signature < b.signature;
            });
            // Phase 3 item 21: fanout arrangement preference. Prefer the
            // requested pattern (and direction) but never strand a pad: when
            // the preference matches nothing, keep the unfiltered set.
            if (options_.fanout_pattern != "auto" || options_.fanout_dir >= 0) {
                const bool dir_pref = options_.fanout_dir >= 0;
                auto dir_ok = [&](const EscapeCandidate& c) {
                    return !dir_pref || ((c.principal_dir % 8) + 8) % 8 ==
                                            ((options_.fanout_dir % 8) + 8) % 8;
                };
                if (options_.fanout_pattern != "auto") {
                    std::vector<EscapeCandidate> wanted;
                    for (const auto& c : cands)
                        if (dir_ok(c) &&
                            classify_fanout(c, t->pos) == options_.fanout_pattern)
                            wanted.push_back(c);
                    if (!wanted.empty()) {
                        fr.fanout_filtered +=
                            static_cast<int>(cands.size() - wanted.size());
                        cands = std::move(wanted);
                    }
                } else {
                    std::stable_sort(cands.begin(), cands.end(),
                                     [&](const EscapeCandidate& a, const EscapeCandidate& b) {
                                         return dir_ok(a) && !dir_ok(b);
                                     });
                }
            }
            if (static_cast<int>(cands.size()) > options_.k_best)
                cands.resize(options_.k_best);
            pr.candidates = cands;
            pr.has_viable = !cands.empty();
            if (!pr.has_viable) {
                InfeasibilityRecord rec;
                rec.terminal = tid;
                rec.recorded = true;
                if (pr.exit_sectors.empty()) {
                    rec.reason = "no_exit_sectors";
                    rec.blockers.push_back("all 8 exit sectors blocked by neighboring pads");
                } else if (!have_via && multilayer_possible && full_w > fp.pitch_nm && fp.pitch_nm > 0) {
                    rec.reason = "via_current";
                    rec.blockers.push_back("no via class meets net current requirement");
                } else if (have_neck == false && full_w > 0 && fp.pitch_nm > 0 &&
                           full_w > fp.pitch_nm) {
                    rec.reason = "width_conflict";
                    rec.blockers.push_back("required width exceeds pad pitch channel");
                    rec.blockers.push_back("neckdown not permitted (allow_neckdown=false)");
                } else {
                    rec.reason = "blocked_channel";
                    // Corridor attribution: keepouts/pads overlapping the
                    // pad-to-boundary corridor.
                    Rect corridor = Rect::from_points(t->pos, fr.boundary.rect.center())
                                        .expanded(full_w);
                    int added = 0;
                    for (const auto& ko : board.keepouts) {
                        if (!ko.keepout_blocks_trace()) continue;  // only wire blockers explain a trace corridor failure
                        if (!ko.rect.intersects(corridor)) continue;
                        rec.blockers.push_back("keepout:" +
                                               (ko.reason.empty() ? "unnamed" : ko.reason));
                        if (++added >= 4) break;
                    }
                    for (const auto& o : board.terminals) {
                        if (added >= 5) break;
                        if (o.id == tid || o.net == t->net) continue;
                        if (!o.pad_rect().intersects(corridor)) continue;
                        rec.blockers.push_back("pad:net=" + std::to_string(o.net));
                        ++added;
                    }
                    if (rec.blockers.empty())
                        rec.blockers.push_back("no A* path to any portal within budget");
                }
                pr.infeasibility = rec;
            }
            // Centre-out commit: deeper pads' copper is visible to shallower
            // pads. A shallower pad is therefore never committed while a
            // deeper pad lacks both a candidate and a record: deeper pads are
            // always processed first and always leave one or the other.
            if (pr.has_viable) {
                const EscapeCandidate& best = pr.candidates.front();
                for (const auto& s : best.traces) work.traces.push_back(s);
                for (const auto& v : best.vias) work.vias.push_back(v);
                fr.commit_order.push_back(tid);
            }
            fr.pads.push_back(pr);
        }
        return fr;
    }

JsonValue EscapeResult::to_json() const {
    JsonValue r = JsonValue::object();
    r["schema"] = "copperline/escape-report/1";
    r["pads_total"] = static_cast<double>(pads_total);
    r["pads_with_candidates"] = static_cast<double>(pads_with_candidates);
    r["pads_infeasible"] = static_cast<double>(pads_infeasible);
    r["pads_already_poured"] = static_cast<double>(pads_already_poured);
    r["pads_no_route"] = static_cast<double>(pads_no_route);
    r["fanout_filtered"] = static_cast<double>(fanout_filtered);
    r["fanout_pattern"] = fanout_pattern;
    r["fanout_dir"] = static_cast<double>(fanout_dir);
    r["timed_out"] = timed_out;
    r["status"] = timed_out ? JsonValue("TIMEOUT")
                             : (pads_infeasible == 0 ? JsonValue("COMPLETE")
                                                     : JsonValue("INCOMPLETE"));
    JsonValue fps = JsonValue::array();
    for (const auto& fp : footprints) {
        JsonValue o = JsonValue::object();
        o["component"] = fp.footprint.component;
        o["reason"] = fp.footprint.reason;
        o["pitch_mm"] = nm_to_mm(fp.footprint.pitch_nm);
        o["pad_count"] = static_cast<double>(fp.footprint.pad_count);
        o["pins_per_mm2"] = fp.footprint.pins_per_mm2;
        o["channel_count"] = static_cast<double>(fp.footprint.channel_count);
        o["required_width_mm"] = nm_to_mm(fp.footprint.trace_width_nm);
        o["required_clearance_mm"] = nm_to_mm(fp.footprint.clearance_nm);
        JsonValue b = JsonValue::object();
        b["x1_mm"] = nm_to_mm(fp.boundary.rect.x1);
        b["y1_mm"] = nm_to_mm(fp.boundary.rect.y1);
        b["x2_mm"] = nm_to_mm(fp.boundary.rect.x2);
        b["y2_mm"] = nm_to_mm(fp.boundary.rect.y2);
        b["portals"] = static_cast<double>(fp.boundary.portals.size());
        o["boundary"] = b;
        o["escape_density_peak_per_mm2"] = fp.density_map.peak;
        JsonValue eo = JsonValue::array();
        for (TermId tid : fp.eligibility_order) eo.as_array().push_back(JsonValue(static_cast<double>(tid)));
        o["eligibility_order"] = eo;
        JsonValue co = JsonValue::array();
        for (TermId tid : fp.commit_order) co.as_array().push_back(JsonValue(static_cast<double>(tid)));
        o["commit_order"] = co;
        JsonValue pads = JsonValue::array();
        for (const auto& p : fp.pads) {
            JsonValue q = JsonValue::object();
            q["terminal"] = static_cast<double>(p.terminal);
            q["centre_depth"] = static_cast<double>(p.centre_depth);
            q["density_per_mm2"] = p.density;
            q["eligibility_index"] = static_cast<double>(p.eligibility_index);
            q["candidate_count"] = static_cast<double>(p.candidates.size());
            JsonValue portals = JsonValue::array();
            JsonValue vias = JsonValue::array();
            for (const auto& c : p.candidates) {
                portals.as_array().push_back(JsonValue(static_cast<double>(c.portal_id)));
                JsonValue vo = JsonValue::object();
                vo["portal"] = static_cast<double>(c.portal_id);
                vo["strategy"] = c.layer_strategy;
                vo["vias"] = static_cast<double>(c.via_count);
                vo["via_class"] = c.via_class;
                vo["width_mm"] = nm_to_mm(c.width_nm);
                vo["neckdown"] = c.use_neckdown;
                vo["signature"] = c.signature;
                vias.as_array().push_back(vo);
            }
            q["candidate_portals"] = portals;
            q["via_decisions"] = vias;
            q["exit_sectors"] = static_cast<double>(p.exit_sectors.size());
            q["via_sites"] = static_cast<double>(p.via_sites);
            if (p.has_viable) {
                q["status"] = JsonValue("ok");
            } else {
                q["status"] = JsonValue("infeasible");
                q["infeasibility_reason"] = p.infeasibility.reason;
                JsonValue bl = JsonValue::array();
                for (const auto& s : p.infeasibility.blockers) bl.as_array().push_back(JsonValue(s));
                q["infeasibility_blockers"] = bl;
            }
            pads.as_array().push_back(q);
        }
        o["pads"] = pads;
        fps.as_array().push_back(o);
    }
    r["footprints"] = fps;
    return r;
}

}  // namespace copperline
