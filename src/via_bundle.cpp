#include "router/via_bundle.h"
#include "router/edge_clearance.h"

#include <algorithm>
#include <cmath>

#include "router/simplify.h"

namespace copperline {

Coord via_bundle_pitch(const ViaStyle& style) {
    // Barrel plus one default-clearance manufacturing step (0.15 mm). Keeps
    // same-net barrels disjoint with a reproducible gap while staying compact
    // enough to fit beside the transition point.
    return style.outer_nm + mm_to_nm(0.15);
}

Coord via_bundle_radius(const ViaStyle& style, int count) {
    if (count <= 1) return style.outer_nm;
    Coord pitch = via_bundle_pitch(style);
    // Longest layout is the row: half length plus one barrel for the rect.
    return ((static_cast<Coord>(count) - 1) * pitch) / 2 + style.outer_nm;
}

namespace {

bool span_hits(LayerId layer, LayerSpan span) {
    return layer >= std::min(span.top, span.bottom) && layer <= std::max(span.top, span.bottom);
}

// D2: rect_gap2/gap_ok_rect/seg_ok_rect live in geometry.h (single definition).
// D4/S4: worst-case clearance comes from the shared ClearanceCache memo.

// One directed legality probe for a via barrel at pos.
// S4: clearances come from the plan-level memo, not per-probe resolver scans.
bool via_pos_legal(const Board& board, NetId net, Point pos, LayerSpan span,
                   const ViaStyle& style, const ClearanceCache& cc,
                   const std::vector<Rect>& sibling_rects, NetId exempt_net = -1) {
    Rect vr = Rect::from_center_size(pos, style.outer_nm, style.outer_nm);
    if (!board.bounds().contains(vr)) return false;
    // Issue #67 follow-up: `bounds()` is the bounding BOX, so a barrel could be
    // committed inside the declared Edge.Cuts floor and only the final verifier
    // noticed. Measured against kicad-cli 10.0.8, the reference surface is the
    // edge CENTRELINE and the gap is measured from COPPER.
    if (!edge_disc_legal(board.edge_polylines(), pos, style.outer_nm,
                         board.defaults.min_copper_edge_clearance_nm))
        return false;
    for (const auto& s : sibling_rects) {
        if (rect_gap(vr, s) <= 0) return false;  // same-net barrels stay disjoint
    }
    Coord max_clear = cc.max_clear();
    for (const auto& ko : board.keepouts) {
        if (!ko.keepout_blocks_via()) continue;  // wire/place-only keepout is not a via wall
        bool hit = ko.layer == kAllLayers || span_hits(ko.layer, span);
        if (!hit) continue;
        // Issue #14: candidate barrel is a disc, not a square: square
        // broadphase first, circle-exact second.
        if (!gap_ok_rect(vr, ko.rect, max_clear) &&
            !via_disc_ok_rect(pos, style.outer_nm, ko.rect, max_clear))
            return false;
    }
    for (const auto& t : board.terminals) {
        if (t.net == net || t.net == exempt_net) continue;
        if (!span_hits(t.layer, span)) continue;
        Coord c = cc.get(t.net, t.layer);
        if (!gap_ok_rect(vr, t.pad_rect(), c) &&
            !via_disc_ok_rect(pos, style.outer_nm, t.pad_rect(), c))
            return false;
    }
    for (const auto& t : board.traces) {
        if (t.net == net || t.net == exempt_net) continue;
        if (!span_hits(t.layer, span)) continue;
        Coord c = cc.get(t.net, t.layer);
        Coord need = c + t.width_nm / 2;
        if (!seg_ok_rect(t.segment(), vr, need) &&
            !via_disc_ok_seg(pos, style.outer_nm, t.segment(), t.width_nm, c))
            return false;
    }
    for (const auto& v : board.vias) {
        if (v.net == net || v.net == exempt_net) continue;
        bool overlap = !(v.bottom_layer < std::min(span.top, span.bottom) ||
                         v.top_layer > std::max(span.top, span.bottom));
        if (!overlap) continue;
        Coord c = cc.get(v.net, v.top_layer);
        Rect orr = Rect::from_center_size(v.pos, v.outer_d_nm, v.outer_d_nm);
        if (!gap_ok_rect(vr, orr, c) &&
            !via_disc_ok_disc(pos, style.outer_nm, v.pos, v.outer_d_nm, c))
            return false;
    }
    // Issue #16: bundle barrels keep clearance from foreign pours on spanned
    // layers; own-net pours are connectable and never block.
    for (const auto& z : board.planes) {
        if (z.net == net || z.net == exempt_net) continue;
        if (z.refill) continue;  // derived copper: re-poured around new vias
        if (z.layer < std::min(span.top, span.bottom) ||
            z.layer > std::max(span.top, span.bottom))
            continue;
        Coord c = cc.get(z.net, z.layer);
        if (vr.expanded(c).intersects(z.bounds())) {
            // Issue #14: square bbox broadphase, disc-vs-polygon exact.
            // Perf: this runs once per barrel per style per legal-layout probe,
            // and the largest pour here has ~17k vertices, so the unindexed
            // polygon scans made via legality the top cost (measured
            // gb_via_ms = 443s for only 211k via edges, vs ~20us per knn edge).
            // The indexed forms visit only the edges near the query and stay
            // exact: plane_index_rect_dist2 delegates to the same linear
            // distance when no index is present.
            const PlaneIndex* pidx = z.index_ptr();
            __int128 rhs = (__int128)style.outer_nm + (__int128)2 * c;
            const __int128 rect_d2 = pidx ? plane_index_rect_dist2(*pidx, z.poly, vr)
                                          : plane_rect_poly_dist2(vr, z.poly, z.bbox_ptr());
            if (rect_d2 < (__int128)c * c &&
                (__int128)4 *
                        (pidx ? plane_index_point_dist2(*pidx, z.poly, pos)
                              : plane_seg_poly_dist2(Segment{pos, pos}, z.poly,
                                                     z.bbox_ptr())) <
                    rhs * rhs)
                return false;
        }
    }
    // ---- min_hole_to_hole: drill spacing is NOT copper spacing ----
    // `via_pos_legal` tested clearance to foreign copper but never the gap
    // between DRILLED HOLES, while `router verify` charges it. The importer has
    // carried `min_hole_to_hole_nm` all along and warned in as many words that
    // it "is checked by `router verify` but is not consulted while routing" --
    // so the router was free to drop a via on top of a pad's hole and only the
    // final verify objected. Measured on devboard: 3 `min_hole_to_hole` rows
    // ("pad J16.4 and via holes -0.3885mm apart, below board floor 0.1500mm"),
    // identical before and after an unrelated connectivity fix -- i.e. a router
    // placement defect, not inherited geometry.
    //
    // Mirrors the verifier's arithmetic exactly (verifier.cpp): the gap is
    // `centre - (a.d + b.d) / 2` between hole EDGES, compared against the floor
    // reduced by max_error, because KiCad reports "min 0.2495" for a 0.25 floor
    // and charging the raw floor would invent violations from nm rounding.
    // Microvia-to-microvia is exempt at any distance; a microvia against a
    // through-hole is NOT (both sides must be micro).
    if (board.defaults.min_hole_to_hole_nm > 0 && style.hole_nm > 0) {
        const Coord floor_nm =
            board.defaults.min_hole_to_hole_nm - board.defaults.max_error_nm;
        if (floor_nm > 0) {
            for (const auto& v : board.vias) {
                if (v.hole_d_nm <= 0) continue;
                // `ViaStyle` describes a through-via style, so the barrel being
                // placed here is never a microvia; the verifier's micro/micro
                // exemption therefore cannot apply, and an INHERITED microvia
                // still has a real hole this barrel must keep clear of.
                const Coord dx = v.pos.x - pos.x;
                const Coord dy = v.pos.y - pos.y;
                const Coord centre2 = dx * dx + dy * dy;
                const Coord reach = floor_nm + (v.hole_d_nm + style.hole_nm) / 2;
                if (centre2 > reach * reach) continue;
                const Coord centre = static_cast<Coord>(
                    std::sqrt(static_cast<long double>(centre2)));
                const Coord gap = centre - (v.hole_d_nm + style.hole_nm) / 2;
                if (gap < floor_nm) return false;
            }
            for (const auto& t : board.terminals) {
                if (t.hole_d_nm <= 0) continue;
                const Coord dx = t.pos.x - pos.x;
                const Coord dy = t.pos.y - pos.y;
                const Coord centre2 = dx * dx + dy * dy;
                const Coord reach = floor_nm + (t.hole_d_nm + style.hole_nm) / 2;
                if (centre2 > reach * reach) continue;
                const Coord centre = static_cast<Coord>(
                    std::sqrt(static_cast<long double>(centre2)));
                const Coord gap = centre - (t.hole_d_nm + style.hole_nm) / 2;
                if (gap < floor_nm) return false;
            }
        }
    }
    return true;
}

// One directed legality probe for a star stub centerline on one layer.
// D3: the shared verifier-exact predicate (exact 4*d2 >= rhs^2, bbox
// prechecks, keepout/plane/pad/trace/via loops). width_nm = 2 * half_w, so
// the folded rhs matches the old need-based predicate exactly for even-nm
// widths; odd-nm razor cases follow the verifier exactly.
bool stub_seg_legal(const Board& board, NetId net, const Segment& s, LayerId layer,
                    Coord half_w, const ClearanceCache& cc, NetId exempt_net = -1) {
    SegLegalityCtx leg;
    leg.cc = cc;  // shares the plan-level memo table
    leg.exempt_net = exempt_net;
    leg.layer = layer;
    leg.width_nm = 2 * half_w;
    return leg.segment_legal(s);
}

// Deterministic offset sets, fixed try order: row, column, compact grid.
std::vector<std::vector<Point>> layout_candidates(Point center, Coord pitch, int count) {
    std::vector<std::vector<Point>> out;
    if (count <= 0) return out;
    // Row (x-major line through center).
    {
        std::vector<Point> row;
        Coord span = (static_cast<Coord>(count) - 1) * pitch;
        for (int i = 0; i < count; ++i)
            row.push_back({center.x + i * pitch - span / 2, center.y});
        out.push_back(row);
    }
    if (count > 1) {
        // Column (y-major line through center).
        std::vector<Point> col;
        Coord span = (static_cast<Coord>(count) - 1) * pitch;
        for (int i = 0; i < count; ++i)
            col.push_back({center.x, center.y + i * pitch - span / 2});
        out.push_back(col);
    }
    if (count > 2) {
        // Compact grid: cols = ceil(sqrt(n)), centered.
        int cols = static_cast<int>(std::ceil(std::sqrt(static_cast<double>(count))));
        int rows = (count + cols - 1) / cols;
        std::vector<Point> grid;
        for (int k = 0; k < count; ++k) {
            int ix = k % cols, iy = k / cols;
            Coord x = center.x + static_cast<Coord>(ix) * pitch -
                      (static_cast<Coord>(cols) - 1) * pitch / 2;
            Coord y = center.y + static_cast<Coord>(iy) * pitch -
                      (static_cast<Coord>(rows) - 1) * pitch / 2;
            grid.push_back({x, y});
        }
        out.push_back(grid);
    }
    return out;
}

}  // namespace

std::vector<ViaStyle> ViaBundlePlanner::ordered_styles(const RuleResolver& resolver, NetId net,
                                                       LayerSpan span) {
    (void)span;
    const Board* board = resolver.board();
    const NetInfo* n = board ? board->find_net(net) : nullptr;
    std::vector<ViaStyle> preferred, rest;
    for (const auto& s : resolver.via_styles()) {
        if (n && !n->via_class.empty() && s.name == n->via_class)
            preferred.push_back(s);
        else
            rest.push_back(s);
    }
    auto rank = [&](const ViaStyle& s) {
        ElectricalContext ctx;
        int need = 1;
        if (board && n) need = resolver.current().vias_required(s, *n, board->defaults, ctx);
        return need;
    };
    std::sort(rest.begin(), rest.end(), [&](const ViaStyle& a, const ViaStyle& b) {
        int na = rank(a), nb = rank(b);
        if (na != nb) return na < nb;
        if (a.outer_nm != b.outer_nm) return a.outer_nm < b.outer_nm;
        return a.name < b.name;
    });
    preferred.insert(preferred.end(), rest.begin(), rest.end());
    return preferred;
}

int ViaBundlePlanner::required_count(const RuleResolver& resolver, const ViaStyle& style,
                                     NetId net) {
    const Board* board = resolver.board();
    if (!board) return 1;
    const NetInfo* n = board->find_net(net);
    if (!n) return 1;
    ElectricalContext ctx;
    return resolver.current().vias_required(style, *n, board->defaults, ctx);
}

ViaBundle ViaBundlePlanner::plan_with_style(const Board& board, const RuleResolver& resolver,
                                             NetId net, Point center, LayerSpan span,
                                             const ViaStyle& style, int count,
                                             Coord route_width_nm,
                                             const ElectricalContext& ctx,
                                             NetId exempt_net) {
    // D4/S4: one plan-level clearance memo for every barrel + stub probe.
    ClearanceCache cc(board, resolver, ctx, net);
    return plan_with_style(board, resolver, net, center, span, style, count, route_width_nm,
                           ctx, cc, exempt_net);
}

ViaBundle ViaBundlePlanner::plan_with_style(const Board& board, const RuleResolver& resolver,
                                             NetId net, Point center, LayerSpan span,
                                             const ViaStyle& style, int count,
                                             Coord route_width_nm,
                                             const ElectricalContext& ctx,
                                             const ClearanceCache& cc, NetId exempt_net) {
    ViaBundle out;
    out.style = style;
    out.count = std::max(1, count);
    out.via_class = style.name;
    const NetInfo* n = board.find_net(net);
    if (!n) {
        out.reason = "no_via_class";
        return out;
    }
    bool dummy = false;
    out.required_current_a = resolver.current().effective_current(*n, board.defaults, dummy);
    if (style.max_current_a <= 0 || style.outer_nm <= 0) {
        out.reason = "no_via_class";
        return out;
    }
    // cc is the caller's shared per-net clearance memo (pure in (board, net
    // pair)); barrel + stub probes below hit it instead of refilling per call.
    Coord pitch = via_bundle_pitch(style);
    Coord half_w = route_width_nm / 2;
    LayerId top = std::min(span.top, span.bottom);
    LayerId bottom = std::max(span.top, span.bottom);
    // Span endpoints for the star stubs: the transition's own layers.
    for (const auto& positions : layout_candidates(center, pitch, out.count)) {
        bool ok = true;
        std::vector<Rect> placed;
        placed.reserve(positions.size());
        for (auto p : positions) {
            if (!via_pos_legal(board, net, p, span, style, cc, placed, exempt_net)) {
                ok = false;
                break;
            }
            placed.push_back(Rect::from_center_size(p, style.outer_nm, style.outer_nm));
        }
        if (!ok) continue;
        // Star stubs: center -> each satellite on both transition layers.
        // The center barrel itself needs no stub.
        std::vector<TraceSeg> stubs;
        for (auto p : positions) {
            if (p == center) continue;
            for (LayerId layer : {top, bottom}) {
                if (top == bottom && layer != top) continue;
                Segment s{center, p};
                if (!stub_seg_legal(board, net, s, layer, half_w, cc, exempt_net)) {
                    ok = false;
                    break;
                }
                stubs.push_back({net, layer, center, p, route_width_nm});
            }
            if (!ok) break;
            if (top == bottom) continue;
        }
        if (!ok) continue;
        // Same-layer single-span transitions only need one stub layer.
        out.feasible = true;
        out.reason = "ok";
        out.positions = positions;
        out.stubs = stubs;
        return out;
    }
    out.reason = "bundle_blocked";
    return out;
}

ViaBundle ViaBundlePlanner::plan(const Board& board, const RuleResolver& resolver, NetId net,
                                 Point center, LayerSpan span, Coord route_width_nm,
                                 const ElectricalContext& ctx, NetId exempt_net) {
    ViaBundle fail;
    fail.reason = "no_via_class";
    const NetInfo* n = board.find_net(net);
    if (!n) return fail;
    bool tried = false;
    for (const auto& style : ordered_styles(resolver, net, span)) {
        tried = true;
        ElectricalContext c2 = ctx;
        int need = resolver.current().vias_required(style, *n, board.defaults, c2);
        ViaBundle b =
            plan_with_style(board, resolver, net, center, span, style, need,
                            route_width_nm, ctx, exempt_net);
        if (b.feasible) return b;
        fail = b;  // keep the last deterministic reason (bundle_blocked)
    }
    if (!tried) {
        fail.reason = "no_via_class";
        fail.count = 0;
    }
    return fail;
}

}  // namespace copperline
