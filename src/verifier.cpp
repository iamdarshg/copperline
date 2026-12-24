#include "router/verifier.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <numeric>
#include <set>
#include <tuple>

#include "router/diffpair.h"
#include "router/pad_geometry.h"
#include "router/simplify.h"
#include "router/spatial_index.h"
#include "router/via_bundle.h"
#include "router/connectivity.h"

namespace copperline {

JsonValue PairVerifyDetail::to_json() const {
    JsonValue o = JsonValue::object();
    o["pair_id"] = static_cast<double>(pair_id);
    o["name"] = name;
    o["net_p"] = static_cast<double>(net_p);
    o["net_n"] = static_cast<double>(net_n);
    o["net_p_name"] = net_p_name;
    o["net_n_name"] = net_n_name;
    o["length_p_mm"] = length_p_mm;
    o["length_n_mm"] = length_n_mm;
    o["skew_mm"] = skew_mm;
    o["worst_gap_err_mm"] = worst_gap_err_mm;
    o["has_gap_location"] = has_gap_location;
    o["gap_x_mm"] = gap_x_mm;
    o["gap_y_mm"] = gap_y_mm;
    o["gap_layer"] = static_cast<double>(gap_layer);
    o["vias_p"] = static_cast<double>(vias_p);
    o["vias_n"] = static_cast<double>(vias_n);
    o["via_pairs"] = static_cast<double>(via_pairs);
    o["via_mismatch"] = via_mismatch;
    o["status"] = status;
    o["ok"] = ok;
    return o;
}

JsonValue VerifyResult::to_json() const {
    JsonValue r = JsonValue::object();
    r["schema"] = "copperline/verify-report/1";
    r["ok"] = ok;
    r["connected"] = connected;
    r["legal"] = legal;
    JsonValue u = JsonValue::array();
    for (const auto& e : unconnected) {
        JsonValue o = JsonValue::object();
        o["net"] = static_cast<double>(e.net);
        o["net_name"] = e.net_name;
        o["terminal"] = static_cast<double>(e.terminal);
        o["component"] = e.component;
        o["pin"] = e.pin;
        u.as_array().push_back(o);
    }
    r["unconnected"] = u;
    JsonValue v = JsonValue::array();
    for (const auto& x : violations) {
        JsonValue o = JsonValue::object();
        o["type"] = x.type;
        o["net_a"] = static_cast<double>(x.net_a);
        o["net_b"] = static_cast<double>(x.net_b);
        o["rule"] = x.rule;
        o["detail"] = x.detail;
        o["x_mm"] = x.x_mm;
        o["y_mm"] = x.y_mm;
        o["layer"] = static_cast<double>(x.layer);
        v.as_array().push_back(o);
    }
    r["violations"] = v;
    JsonValue dp = JsonValue::array();
    for (const auto& p : pairs) dp.as_array().push_back(p.to_json());
    r["diffpairs"] = dp;
    // Alias kept for agent convenience (issue #13 route/verify JSON).
    r["pairs"] = dp;
    // Issue #54: island decomposition for nets that split. `unconnected`
    // above names arbitrary representatives; this block says where the break
    // actually is, and which foreign object sits in the way.
    JsonValue ni = JsonValue::array();
    for (const auto& n : island_nets) {
        JsonValue o = JsonValue::object();
        o["net"] = static_cast<double>(n.net);
        o["net_name"] = n.net_name;
        o["island_count"] = static_cast<double>(n.island_count);
        o["pairs_truncated"] = n.pairs_truncated;
        JsonValue isl = JsonValue::array();
        for (const auto& i : n.islands) {
            JsonValue io = JsonValue::object();
            io["index"] = static_cast<double>(i.index);
            io["item_count"] = static_cast<double>(i.item_count);
            io["pad_count"] = static_cast<double>(i.pad_count);
            JsonValue pads = JsonValue::array();
            for (const auto& pn : i.pads) pads.as_array().push_back(JsonValue(pn));
            io["pads"] = pads;
            isl.as_array().push_back(io);
        }
        o["islands"] = isl;
        auto gap_json = [](const CrossIslandGap& g) {
            JsonValue go = JsonValue::object();
            go["valid"] = g.valid;
            if (!g.valid) return go;
            go["island_a"] = static_cast<double>(g.island_a);
            go["island_b"] = static_cast<double>(g.island_b);
            auto item_json = [](const IslandItem& it) {
                JsonValue o2 = JsonValue::object();
                o2["kind"] = it.kind;
                o2["desc"] = it.desc;
                o2["x_mm"] = it.x_mm;
                o2["y_mm"] = it.y_mm;
                return o2;
            };
            go["item_a"] = item_json(g.item_a);
            go["item_b"] = item_json(g.item_b);
            go["gap_mm"] = g.gap_mm;
            go["x_mm"] = g.x_mm;
            go["y_mm"] = g.y_mm;
            go["has_blocker"] = g.has_blocker;
            if (g.has_blocker) {
                go["blocker"] = g.blocker;
                go["blocker_net"] = static_cast<double>(g.blocker_net);
                go["blocker_net_name"] = g.blocker_net_name;
                go["blocker_gap_mm"] = g.blocker_gap_mm;
                go["blocker_shortfall_mm"] = g.blocker_shortfall_mm;
            }
            return go;
        };
        o["closest"] = gap_json(n.closest);
        o["closest_with_pads"] = gap_json(n.closest_with_pads);
        ni.as_array().push_back(o);
    }
    r["island_nets"] = ni;
    return r;
}

namespace {

// Shared connectivity (D1): single DSU + touch implementation.
using DSU = conn::DSU;

// Copper element for connectivity (per net) and clearance (global).
struct Element {
    enum class Kind { kPad, kTrace, kVia, kPlane } kind;
    NetId net = -1;
    LayerId layer = 0;  // pads/traces/planes; vias use lo/hi
    LayerId lo = 0, hi = 0;
    Rect rect{};        // pads + via discs (square approx) + plane bboxes
    Segment seg{};      // traces
    Coord width = 0;    // traces
    Point via_pos{};    // vias: disc center (circle-exact narrow phase)
    Coord via_d = 0;    // vias: full barrel diameter
    int term_id = -1;   // pads
    // Issue #31: the pad's true shape. `rect` is only the axis-aligned
    // bounding box, which is a strict superset of the copper for circles,
    // ovals, rounded rectangles and rotated rectangles, so a box-based
    // clearance test can only UNDER-estimate the gap. Points into the
    // board-owned terminal, so it is stable for the verifier's lifetime.
    const Terminal* term = nullptr;
    int plane_id = -1;  // planes
    int plane_island = 0;
    const std::vector<Point>* poly = nullptr;  // planes (board-owned)
    // Cached bounds of `poly` when the source knows it (PlaneZone::cached_bounds).
    // Used for exact box-gap short-circuits in the plane predicates.
    Rect box{};
    bool has_box = false;
    // Edge-grid accelerator for `poly` (PlaneZone::index_ptr()). The pour's
    // bounding box covers most of the board on real designs, so the box test
    // alone never fires for it; the grid is what keeps the clearance query
    // proportional to local geometry instead of all ~17k pour edges.
    const PlaneIndex* idx = nullptr;
    // kPlane only: derived copper (a KiCad fill snapshot). Still counts for
    // connectivity, never sources a clearance violation -- the re-pour removes
    // it around whatever we commit. See PlaneZone::refill.
    bool refill = false;
};

Rect elem_bounds(const Element& e) {
    if (e.kind == Element::Kind::kTrace) return e.seg.bounds().expanded(e.width / 2 + 1);
    return e.rect.expanded(1);
}

bool elem_layer_overlap(const Element& a, const Element& b) {
    LayerId a_lo = a.kind == Element::Kind::kVia ? a.lo : a.layer;
    LayerId a_hi = a.kind == Element::Kind::kVia ? a.hi : a.layer;
    LayerId b_lo = b.kind == Element::Kind::kVia ? b.lo : b.layer;
    LayerId b_hi = b.kind == Element::Kind::kVia ? b.hi : b.layer;
    return conn::span_overlap(a_lo, a_hi, b_lo, b_hi);
}

namespace conn_detail {
inline bool verifier_touch_impl(const Element& a, const Element& b,
                                bool same_island_unites) {
    auto is_plane = [](const Element& e) { return e.kind == Element::Kind::kPlane; };
    auto is_trace = [](const Element& e) { return e.kind == Element::Kind::kTrace; };
    auto lo_of = [](const Element& e) -> LayerId {
        return e.kind == Element::Kind::kVia ? e.lo : e.layer;
    };
    auto hi_of = [](const Element& e) -> LayerId {
        return e.kind == Element::Kind::kVia ? e.hi : e.layer;
    };
    auto layer_of = [](const Element& e) { return e.layer; };
    auto rect_of = [](const Element& e) -> const Rect& { return e.rect; };
    auto seg_of = [](const Element& e) -> const Segment& { return e.seg; };
    auto island_of = [](const Element& e) { return e.plane_island; };
    auto poly_of = [](const Element& e) { return e.poly; };
    auto idx_of = [](const Element& e) -> const PlaneIndex* { return e.idx; };
    auto width_of = [](const Element& e) -> Coord { return e.width; };
    return conn::copper_touch_generic(a, b, is_plane, is_trace, lo_of, hi_of,
                                      layer_of, rect_of, seg_of, island_of,
                                      poly_of, idx_of, width_of,
                                      same_island_unites);
}
}  // namespace conn_detail

// Issue #16: planes join connectivity by declared island (same island id =
// stitched) or by visible geometric bridging; copper touches a plane
// polygon on an overlapping layer. Cross-net overlap never unites because
// the DSU loop only pairs same-net elements.
bool elem_touch(const Element& a, const Element& b) {
    return conn_detail::verifier_touch_impl(a, b, /*same_island_unites=*/true);
}

// Exact squared edge-to-edge distance between two polygons (0 on hit).
// S5: early exit on touch (0 is the minimum; further pairs cannot improve).
//
// `boxes_disjoint` is a caller-computed fact (the polygons' cached bounding
// rects do not intersect). It is used ONLY to skip the two point-in-polygon
// passes, which provably cannot hit in that case. The O(n*m) edge loop still
// runs, because the box gap is a lower bound on the polygon distance -- not the
// distance itself -- and callers need the true value.
//
// Why this matters: the router now keeps every pour island, and a real board
// has hundreds (drone-arm main imports 279, of which 271 are In1.Cu /GND).
// Without any gating, the island x island loop is ~1e10 operations and a single
// epoch took 466 s to perform 17 expansions.
static __int128 plane_poly_dist2(const std::vector<Point>& a,
                                 const std::vector<Point>& b,
                                 bool boxes_disjoint = false) {
    if (!boxes_disjoint) {
        for (const auto& p : a) {
            if (plane_poly_contains(b, p)) return 0;
        }
        for (const auto& p : b) {
            if (plane_poly_contains(a, p)) return 0;
        }
    }
    __int128 best = -1;
    const std::size_t n = a.size(), m = b.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Segment sa{a[i], a[(i + 1) % n]};
        for (std::size_t j = 0; j < m; ++j) {
            __int128 d = seg_seg_dist2(sa, {b[j], b[(j + 1) % m]});
            if (d == 0) return 0;
            if (best < 0 || d < best) best = d;
        }
    }
    return best < 0 ? 0 : best;
}

// Squared gap between two disjoint axis-aligned boxes (0 when they overlap).
// (geometry.h already provides rect_gap2; this is the same thing under a local
// name so the box-gap argument below reads clearly.)  -- not used, see below.

// Exact copper-edge to copper-edge check: gap >= need, all in integers.
// For centerline-based primitives the half widths are folded into the
// comparison (4*d2 >= (2*need + w)^2) instead of the geometry, so odd-nm
// widths stay exact.
bool elem_gap_ok(const Element& a, const Element& b, Coord need) {
    const bool a_plane = a.kind == Element::Kind::kPlane;
    const bool b_plane = b.kind == Element::Kind::kPlane;
    // Issue #31: pads are circles/capsules/roundrects, not their bounding
    // boxes. Every box-based branch below reads `rect`, which is a strict
    // superset of the copper for every non-rect pad shape, so it can only
    // UNDER-estimate the gap and report a violation where real copper has
    // clearance. On drone-arm main that produced 15 false positives on the
    // untouched source board (KiCad's own DRC: 0 clearance violations), which
    // made verifier_ok false for every routed output. Shape-aware branches run
    // first and are exact; the box paths stay for vias/planes/traces.
    // Shape predicates work in double nm, so the comparison carries a 0.5 nm
    // tolerance: anything within half a nanometre of the rule passes. That is
    // far below any manufacturing grid and keeps the branch deterministic.
    const double need_d = static_cast<double>(need);
    if (a.term != nullptr && b.kind == Element::Kind::kTrace) {
        const double gap_nm = pad_seg_dist(
            *a.term, static_cast<double>(b.seg.a.x), static_cast<double>(b.seg.a.y),
            static_cast<double>(b.seg.b.x), static_cast<double>(b.seg.b.y));
        return gap_nm - static_cast<double>(b.width) / 2.0 + 0.5 >= need_d;
    }
    if (b.term != nullptr && a.kind == Element::Kind::kTrace) {
        const double gap_nm = pad_seg_dist(
            *b.term, static_cast<double>(a.seg.a.x), static_cast<double>(a.seg.a.y),
            static_cast<double>(a.seg.b.x), static_cast<double>(a.seg.b.y));
        return gap_nm - static_cast<double>(a.width) / 2.0 + 0.5 >= need_d;
    }
    if (a.term != nullptr && b_plane && b.poly != nullptr) {
        // Exact pad copper vs pour. Indexed when the pour carries an edge grid
        // (every real pour does), else a straight scan. Never the AABB: that is
        // the false-positive source this branch exists to remove.
        if (b.idx != nullptr)
            return pad_plane_far_indexed(*a.term, *b.poly, *b.idx, b.box, need);
        return pad_poly_dist(*a.term, *b.poly) + 0.5 >= need_d;
    }
    if (b.term != nullptr && a_plane && a.poly != nullptr) {
        if (a.idx != nullptr)
            return pad_plane_far_indexed(*b.term, *a.poly, *a.idx, a.box, need);
        return pad_poly_dist(*b.term, *a.poly) + 0.5 >= need_d;
    }
    if (a.term != nullptr && b.term != nullptr) {
        const Coord g = pad_gap_nm(*a.term, *b.term);
        return g >= need;
    }
    // Issue #31 follow-up: pad vs via. Without this branch the pair fell
    // through to the AABB paths and reported phantom violations wherever a
    // pad's bounding box reached a via's bounding box. Measured on the SDR
    // (KiCad DRC: 0 clearance violations) at 37 hits, all of the form
    // "GND (pad, L0) and FPGA_VCCIO0_3V3 (via, L0) 0.005mm below 0.100mm".
    // A pad is a convex core plus a disc and a via is a disc, so the exact
    // separation is core-to-centre minus both radii.
    if (a.term != nullptr && b.kind == Element::Kind::kVia) {
        const double gap_nm = pad_disc_dist(
            *a.term, static_cast<double>(b.via_pos.x),
            static_cast<double>(b.via_pos.y), static_cast<double>(b.via_d));
        return gap_nm + 0.5 >= need_d;
    }
    if (b.term != nullptr && a.kind == Element::Kind::kVia) {
        const double gap_nm = pad_disc_dist(
            *b.term, static_cast<double>(a.via_pos.x),
            static_cast<double>(a.via_pos.y), static_cast<double>(a.via_d));
        return gap_nm + 0.5 >= need_d;
    }
    if (a_plane && b_plane) {
        if (!a.poly || !b.poly) return true;
        // Exact box gap first: when the cached bounding rects already prove the
        // pours are far enough apart, skip the O(n*m) vertex loop entirely.
        // The box gap is a lower bound on the polygon gap, so ">=" here is a
        // proof, not an approximation.
        const __int128 need2 = (__int128)need * need;
        if (a.has_box && b.has_box) {
            if (rect_gap2(a.box, b.box) >= need2) return true;
        }
        const bool disjoint = (a.has_box && b.has_box) && !a.box.intersects(b.box);
        // Indexed form. The box gate above never fires on a real poured board:
        // the board-covering pour's box intersects every other island's box, so
        // every cross-net island pair fell through to the O(n*m) vertex loop.
        // Measured on drone-arm main: plane x plane was 271 pairs and 40.9 s of
        // the verifier's 41.8 s clearance stage (all other kind pairs together:
        // 0.6 s), i.e. 151 ms per pair against 17,355- and ~20-vertex islands.
        //
        // Exact reformulation: the boundary distance between two polygons is
        // the minimum over ONE polygon's edges of that edge's distance to the
        // other polygon, because a closest pair of points always lies on both
        // boundaries. Probing with the FEWER-vertex polygon makes that O(m) edge
        // queries instead of O(n*m) segment pairs, and each query is served by
        // the target pour's edge grid. Containment (distance 0) is settled first
        // in both directions, itself via the grid, so a small island sitting
        // inside a large pour is still an exact hit.
        const Element* probe = &a;
        const Element* target = &b;
        if (b.poly->size() < a.poly->size()) std::swap(probe, target);
        if (probe->idx != nullptr && target->idx != nullptr) {
            // Containment has two directions. "probe inside target" is already
            // covered exactly by the edge loop below (plane_index_seg_dist2
            // returns 0 when an endpoint is contained). "target inside probe"
            // needs a scan of the TARGET's vertices, but target is the larger
            // polygon, so that scan is 16,801 grid lookups per pair -- measured
            // at 9.5 s of the remaining clearance stage. It is only reachable
            // when target's box lies within probe's box, which is an exact
            // necessary condition (target subset of probe implies box subset),
            // so gate on it.
            const bool target_may_nest =
                probe->has_box && target->has_box && probe->box.contains(target->box);
            if (target_may_nest) {
                for (const auto& p : *target->poly) {
                    if (plane_index_contains(*probe->idx, *probe->poly, p)) return false;
                }
            }
            const std::size_t n = probe->poly->size();
            for (std::size_t i = 0; i < n; ++i) {
                const Segment e{(*probe->poly)[i], (*probe->poly)[(i + 1) % n]};
                if (plane_index_seg_dist2(*target->idx, *target->poly, e) < need2)
                    return false;
            }
            return true;
        }
        __int128 d2 = plane_poly_dist2(*a.poly, *b.poly, disjoint);
        return d2 >= need2;
    }
    if (a_plane || b_plane) {
        const Element& pl = a_plane ? a : b;
        const Element& other = a_plane ? b : a;
        if (!pl.poly) return true;
        const Rect* pb = pl.has_box ? &pl.box : nullptr;
        if (other.kind == Element::Kind::kTrace) {
            return plane_seg_provably_far(other.seg, *pl.poly,
                                          need + other.width / 2, pb, pl.idx);
        }
        if (other.kind == Element::Kind::kVia) {
            // Issue #14: via barrel is a disc, not its bounding square.
            return plane_via_provably_far(other.via_pos, other.via_d, *pl.poly,
                                          need, pb, pl.idx);
        }
        // Remaining cases are pad/via rects: compare the rect edge to the pour.
        // Grid-served when the pour carries an index (board-covering pours never
        // prune on their bbox, so the linear form was the dominant verify cost).
        __int128 d2 = pl.idx ? plane_index_rect_dist2(*pl.idx, *pl.poly, other.rect)
                             : plane_rect_poly_dist2(other.rect, *pl.poly, pb);
        return d2 >= (__int128)need * need;
    }
    if (a.kind == Element::Kind::kTrace && b.kind == Element::Kind::kTrace) {
        __int128 d2 = seg_seg_dist2(a.seg, b.seg);
        __int128 rhs = (__int128)2 * need + a.width + b.width;
        return (__int128)4 * d2 >= rhs * rhs;
    }
    if (a.kind == Element::Kind::kTrace && b.kind == Element::Kind::kVia) {
        // Issue #14: square broadphase, disc-vs-capsule exact.
        __int128 d2 = seg_rect_dist2(a.seg, b.rect);
        __int128 rhs = (__int128)2 * need + a.width;
        if ((__int128)4 * d2 >= rhs * rhs) return true;
        return via_disc_ok_seg(b.via_pos, b.via_d, a.seg, a.width, need);
    }
    if (a.kind == Element::Kind::kVia && b.kind == Element::Kind::kTrace) {
        __int128 d2 = seg_rect_dist2(b.seg, a.rect);
        __int128 rhs = (__int128)2 * need + b.width;
        if ((__int128)4 * d2 >= rhs * rhs) return true;
        return via_disc_ok_seg(a.via_pos, a.via_d, b.seg, b.width, need);
    }
    if (a.kind == Element::Kind::kTrace) {
        __int128 d2 = seg_rect_dist2(a.seg, b.rect);
        __int128 rhs = (__int128)2 * need + a.width;
        return (__int128)4 * d2 >= rhs * rhs;
    }
    if (b.kind == Element::Kind::kTrace) {
        __int128 d2 = seg_rect_dist2(b.seg, a.rect);
        __int128 rhs = (__int128)2 * need + b.width;
        return (__int128)4 * d2 >= rhs * rhs;
    }
    if (a.kind == Element::Kind::kVia && b.kind == Element::Kind::kVia) {
        // Issue #14: square broadphase, disc-vs-disc exact.
        if (rect_gap(a.rect, b.rect) >= need) return true;
        return via_disc_ok_disc(a.via_pos, a.via_d, b.via_pos, b.via_d, need);
    }
    if (a.kind == Element::Kind::kVia) {
        if (rect_gap(a.rect, b.rect) >= need) return true;
        return via_disc_ok_rect(a.via_pos, a.via_d, b.rect, need);
    }
    if (b.kind == Element::Kind::kVia) {
        if (rect_gap(a.rect, b.rect) >= need) return true;
        return via_disc_ok_rect(b.via_pos, b.via_d, a.rect, need);
    }
    return rect_gap(a.rect, b.rect) >= need;
}

// Approximate gap in mm for human detail strings (reporting only).
double elem_gap_mm(const Element& a, const Element& b) {
    // Issue #16: polygon-aware approximations for pour pairs (reporting only;
    // legality stays in exact integer predicates above).
    auto poly_gap_mm = [](const std::vector<Point>* pa, const std::vector<Point>* pb,
                          const Element& oa, const Element& ob) -> double {
        if (!pa || !pb) return 0.0;
        // Issue #69: `plane_poly_dist2` is O(n*m) -- it tests every vertex of one
        // polygon against every edge of the other -- and the board-covering pours
        // here have ~17k vertices, so 17 island pairs cost 21.7 s of a 22 s
        // verify. Walking the FEWER-vertex polygon's edges against the other's
        // PlaneIndex is the same exact quantity (0 on touch or containment,
        // otherwise the minimum edge-to-edge distance) computed against the
        // nearby edges only.
        const Element& probe = pa->size() <= pb->size() ? oa : ob;
        const std::vector<Point>& target_poly = pa->size() <= pb->size() ? *pb : *pa;
        const Element& target = pa->size() <= pb->size() ? ob : oa;
        const std::vector<Point>& probe_poly = pa->size() <= pb->size() ? *pa : *pb;
        if (probe_poly.size() < 2 || target_poly.size() < 3) return 0.0;
        // Containment in the direction the edge walk cannot see: when the
        // TARGET polygon sits wholly inside the probe, no probe edge comes near
        // an edge of the target, yet the copper distance is 0. The original
        // O(n*m) form caught this by testing target vertices against the probe
        // polygon; keep exactly that test (one vertex suffices -- if the target
        // is inside, all of its vertices are, and any partial overlap puts an
        // edge crossing in the walk below).
        if (plane_poly_contains(probe_poly, target_poly[0])) return 0.0;
        __int128 best2 = -1;
        const std::size_t n = probe_poly.size();
        for (std::size_t i = 0; i < n; ++i) {
            const Segment e{probe_poly[i], probe_poly[(i + 1) % n]};
            const __int128 d2 =
                target.idx ? plane_index_seg_dist2(*target.idx, target_poly, e)
                           : plane_seg_poly_dist2(e, target_poly);
            if (best2 < 0 || d2 < best2) best2 = d2;
            if (best2 == 0) break;
        }
        if (best2 < 0) return 0.0;
        (void)probe;
        return std::sqrt(static_cast<double>(best2)) / 1e6;
    };
    const bool a_plane = a.kind == Element::Kind::kPlane;
    const bool b_plane = b.kind == Element::Kind::kPlane;
    if (a_plane && b_plane) return poly_gap_mm(a.poly, b.poly, a, b);
    if (a_plane || b_plane) {
        const Element& pl = a_plane ? a : b;
        const Element& other = a_plane ? b : a;
        if (!pl.poly) return 0.0;
        if (other.kind == Element::Kind::kTrace) {
            double d = std::sqrt(static_cast<double>(
                pl.idx ? plane_index_seg_dist2(*pl.idx, *pl.poly, other.seg)
                       : plane_seg_poly_dist2(other.seg, *pl.poly)));
            return (d - other.width / 2.0) / 1e6;
        }
        double d = std::sqrt(static_cast<double>(
            pl.idx ? plane_index_rect_dist2(*pl.idx, *pl.poly, other.rect)
                   : plane_rect_poly_dist2(other.rect, *pl.poly)));
        return d / 1e6;
    }
    if (a.kind == Element::Kind::kTrace && b.kind == Element::Kind::kTrace) {
        double d = std::sqrt(static_cast<double>(seg_seg_dist2(a.seg, b.seg)));
        return (d - (a.width + b.width) / 2.0) / 1e6;
    }
    // Issue #54: pad pairs must use the EXACT pad shape, not the AABB. Two
    // pads whose boxes overlap can still be a real distance apart (rotated
    // ovals, rounded rectangles), and a box gap understates the copper gap.
    if (a.term != nullptr && b.term != nullptr)
        return pad_gap_nm(*a.term, *b.term) / 1e6;
    if (a.term != nullptr && b.kind == Element::Kind::kTrace)
        return pad_seg_dist(*a.term, b.seg.a.x, b.seg.a.y, b.seg.b.x, b.seg.b.y) /
               1e6 - b.width / 2.0 / 1e6;
    if (b.term != nullptr && a.kind == Element::Kind::kTrace)
        return pad_seg_dist(*b.term, a.seg.a.x, a.seg.a.y, a.seg.b.x, a.seg.b.y) /
               1e6 - a.width / 2.0 / 1e6;
    if (a.kind == Element::Kind::kTrace) {
        double d = std::sqrt(static_cast<double>(seg_rect_dist2(a.seg, b.rect)));
        return (d - a.width / 2.0) / 1e6;
    }
    if (b.kind == Element::Kind::kTrace) {
        double d = std::sqrt(static_cast<double>(seg_rect_dist2(b.seg, a.rect)));
        return (d - b.width / 2.0) / 1e6;
    }
    return nm_to_mm(rect_gap(a.rect, b.rect));
}

Point elem_rep(const Element& a, const Element& b) {
    Point pa = a.kind == Element::Kind::kTrace ? a.seg.a : a.rect.center();
    Point pb = b.kind == Element::Kind::kTrace ? b.seg.a : b.rect.center();
    return {(pa.x + pb.x) / 2, (pa.y + pb.y) / 2};
}

// ---- Issue #13: pair-aware verification from committed copper ----

// True when the board declares (p, n) as a differential pair (either order).
bool pair_declared(const Board& board, NetId a, NetId b) {
    if (a == b) return false;
    for (const auto& pr : board.diffpairs) {
        if ((pr.net_p == a && pr.net_n == b) || (pr.net_p == b && pr.net_n == a))
            return true;
    }
    return false;
}

Point seg_mid(const Segment& s) {
    return {(s.a.x + s.b.x) / 2, (s.a.y + s.b.y) / 2};
}

// ---- Issue #25: parallel-bundle connectivity proof ----
// Proximity alone never proves current sharing. An over-current via passes
// only when >= need same-net/same-class vias (itself included) are tied
// together on EVERY transition layer (lo and hi) through same-net
// trace/via/pad copper on that layer. The planner's star stubs
// (center -> satellite on both transition layers) satisfy this; a merely
// nearby but unstitched via does not. Deterministic (elem-order DSU,
// sorted pool) and bounded (per over-current via, per layer O(M^2) over
// the same-net layer subset).
bool elem_present_on(const Element& e, LayerId layer) {
    if (e.kind == Element::Kind::kVia) return layer >= e.lo && layer <= e.hi;
    return e.layer == layer;
}

// Geometric touch on one layer: like elem_touch but plane-plane pairs with
// the same island id do NOT auto-unite (that stitch runs off-layer and
// proves nothing about this layer's star). Callers ensure both elements
// are present on the same layer.
bool elem_layer_touch(const Element& a, const Element& b) {
    return conn_detail::verifier_touch_impl(a, b, /*same_island_unites=*/false);
}

// Verify one pair from committed copper only. Appends hard violations to
// `violations` and returns the per-pair measurement for VerifyResult::pairs
// and the route JSON. Deterministic: board order iteration, sorted vias.
// S5: member copper comes from per-net index lists built once per verify()
// (not a full board rescan per pair); board-order is preserved via ascending
// indices so measurements are identical.
using NetMembers = std::map<NetId, std::vector<std::size_t>>;
PairVerifyDetail verify_one_pair(const Board& board, const DiffPair& pr,
                                 std::vector<Violation>& violations,
                                 const NetMembers& traces_of,
                                 const NetMembers& vias_of,
                                 const NetMembers& terms_of) {
    PairVerifyDetail d;
    d.pair_id = pr.id;
    d.name = pr.name;
    d.net_p = pr.net_p;
    d.net_n = pr.net_n;
    const NetInfo* np = board.find_net(pr.net_p);
    const NetInfo* nn = board.find_net(pr.net_n);
    d.net_p_name = np ? np->name : "?";
    d.net_n_name = nn ? nn->name : "?";

    std::string why;
    if (!diffpair_valid(board, pr, why)) {
        d.status = "INVALID:" + why;
        d.ok = false;
        Violation v;
        v.type = "diffpair_invalid";
        v.net_a = pr.net_p;
        v.net_b = pr.net_n;
        v.rule = "diffpair:" + pr.name;
        v.detail = "diffpair " + pr.name + " invalid: " + why;
        v.layer = 0;
        violations.push_back(v);
        return d;
    }

    std::vector<TraceSeg> tp, tn;
    std::vector<Via> vp, vn;
    std::vector<Terminal> pads_p, pads_n;
    auto gather_traces = [&](NetId net, std::vector<TraceSeg>& dst) {
        auto it = traces_of.find(net);
        if (it == traces_of.end()) return;
        for (std::size_t idx : it->second) dst.push_back(board.traces[idx]);
    };
    auto gather_vias = [&](NetId net, std::vector<Via>& dst) {
        auto it = vias_of.find(net);
        if (it == vias_of.end()) return;
        for (std::size_t idx : it->second) dst.push_back(board.vias[idx]);
    };
    auto gather_terms = [&](NetId net, std::vector<Terminal>& dst) {
        auto it = terms_of.find(net);
        if (it == terms_of.end()) return;
        for (std::size_t idx : it->second) dst.push_back(board.terminals[idx]);
    };
    gather_traces(pr.net_p, tp);
    gather_traces(pr.net_n, tn);
    gather_vias(pr.net_p, vp);
    gather_vias(pr.net_n, vn);
    gather_terms(pr.net_p, pads_p);
    gather_terms(pr.net_n, pads_n);
    d.vias_p = static_cast<int>(vp.size());
    d.vias_n = static_cast<int>(vn.size());
    d.via_pairs = std::min(d.vias_p, d.vias_n);

    Coord lp = pair_total_length(tp), ln = pair_total_length(tn);
    Coord skew = lp >= ln ? lp - ln : ln - lp;
    d.length_p_mm = nm_to_mm(lp);
    d.length_n_mm = nm_to_mm(ln);
    d.skew_mm = nm_to_mm(skew);

    const bool has_p = !tp.empty() || !vp.empty();
    const bool has_n = !tn.empty() || !vn.empty();
    std::vector<std::string> parts;

    auto first_copper_rep = [&]() -> std::pair<Point, LayerId> {
        if (!tp.empty()) return {seg_mid(tp.front().segment()), tp.front().layer};
        if (!tn.empty()) return {seg_mid(tn.front().segment()), tn.front().layer};
        if (!vp.empty()) return {vp.front().pos, vp.front().top_layer};
        if (!vn.empty()) return {vn.front().pos, vn.front().top_layer};
        if (!pads_p.empty()) return {pads_p.front().pos, pads_p.front().layer};
        if (!pads_n.empty()) return {pads_n.front().pos, pads_n.front().layer};
        return {{board.width_nm / 2, board.height_nm / 2}, 0};
    };

    if (has_p != has_n) {
        parts.push_back("ONE_SIDED");
        auto [rep, layer] = first_copper_rep();
        Violation v;
        v.type = "diffpair_one_sided";
        v.net_a = pr.net_p;
        v.net_b = pr.net_n;
        v.rule = "diffpair:" + pr.name;
        v.detail = "diffpair " + pr.name + " has copper on only one member (P traces=" +
                   std::to_string(tp.size()) + " vias=" + std::to_string(vp.size()) +
                   ", N traces=" + std::to_string(tn.size()) + " vias=" +
                   std::to_string(vn.size()) + ")";
        v.x_mm = nm_to_mm(rep.x);
        v.y_mm = nm_to_mm(rep.y);
        v.layer = layer;
        violations.push_back(v);
    }

    // Compatible layers where coupling is required.
    {
        std::string layer_detail;
        Point layer_at{0, 0};
        LayerId layer_id = 0;
        bool bad = false;
        if (!pr.preferred_layers.empty()) {
            std::set<LayerId> pref(pr.preferred_layers.begin(), pr.preferred_layers.end());
            for (const auto& t : tp) {
                if (!pref.count(t.layer)) {
                    bad = true;
                    layer_detail = "P trace on layer " + std::to_string(t.layer) +
                                   " outside preferred layers";
                    layer_at = seg_mid(t.segment());
                    layer_id = t.layer;
                    break;
                }
            }
            if (!bad) {
                for (const auto& t : tn) {
                    if (!pref.count(t.layer)) {
                        bad = true;
                        layer_detail = "N trace on layer " + std::to_string(t.layer) +
                                       " outside preferred layers";
                        layer_at = seg_mid(t.segment());
                        layer_id = t.layer;
                        break;
                    }
                }
            }
        } else if (!tp.empty() && !tn.empty()) {
            std::set<LayerId> set_p, set_n;
            for (const auto& t : tp) set_p.insert(t.layer);
            for (const auto& t : tn) set_n.insert(t.layer);
            bool shared = false;
            for (LayerId l : set_p) {
                if (set_n.count(l)) {
                    shared = true;
                    break;
                }
            }
            if (!shared) {
                bad = true;
                layer_detail = "P/N share no coupled layer";
                layer_at = seg_mid(tp.front().segment());
                layer_id = tp.front().layer;
            }
        }
        if (bad) {
            parts.push_back("LAYER_MISMATCH");
            Violation v;
            v.type = "diffpair_layer";
            v.net_a = pr.net_p;
            v.net_b = pr.net_n;
            v.rule = "diffpair:" + pr.name;
            v.detail = "diffpair " + pr.name + " layer mismatch: " + layer_detail;
            v.x_mm = nm_to_mm(layer_at.x);
            v.y_mm = nm_to_mm(layer_at.y);
            v.layer = layer_id;
            violations.push_back(v);
        }
    }

    // Coupled-section gap: exact integer math, arbitrary-angle aware.
    // min_tt = closest trace-trace edge on a shared layer (coupling trunk).
    // min_all = closest edge over every same-span P/N copper pair
    // (trace-trace, trace-pad, trace-via, via-via, pad-pad).
    // Issue #26: the trunk is strictly banded [gap-tol, gap+tol]. Too close
    // (any same-span edge < gap-tol, exact) and trunk drift (a non-fanout
    // trace-trace section whose NEAREST opposite already exceeds gap+tol,
    // exact) fail independently with their own locations. Endpoint fanout --
    // trace segments incident to a member pad (#12 pad-end stitching at the
    // pad columns + fanout-jog geometry, which legitimately span pad pitch
    // rather than nominal) -- is floor-checked only, never ceiling-checked.
    // Length-tuning teeth (TraceSeg::tuning_tooth, #15 trombones) are the
    // same class: specified skew-compensation jogs, floor-checked only.
    // Trace-pad, trace-via, via-via and pad-pad are terminations, not
    // coupled sections, so they stay floor-only too. Never-coupled (both
    // members own trace copper but share no layer) keeps the existing
    // "uncoupled" too_far path; it never fires alongside drift (drift needs
    // shared-layer sections), so the two excessive-gap readings cannot
    // double-penalise or contradict: coupled-but-drifting = gap violation,
    // never-coupled = uncoupled. Fanout divergence never masks the trunk
    // minimum (measurement below stays over all trace-trace sections).
    if (has_p && has_n) {
        const Coord lo = pr.gap_nm - pr.gap_tol_nm;
        const Coord hi = pr.gap_nm + pr.gap_tol_nm;
        bool have_tt = false, have_all = false;
        long double best_tt = 0, best_all = 0;  // edge approx, nm
        Point at_tt{0, 0}, at_all{0, 0};
        LayerId layer_tt = 0, layer_all = 0;
        bool exact_too_close = false;
        Point close_at{0, 0};
        LayerId close_layer = 0;

        auto note_all = [&](long double edge, Point at, LayerId layer) {
            if (!have_all || edge < best_all) {
                have_all = true;
                best_all = edge;
                at_all = at;
                layer_all = layer;
            }
        };
        auto note_tt = [&](long double edge, Point at, LayerId layer) {
            if (!have_tt || edge < best_tt) {
                have_tt = true;
                best_tt = edge;
                at_tt = at;
                layer_tt = layer;
            }
            note_all(edge, at, layer);
        };

        for (const auto& a : tp) {
            for (const auto& b : tn) {
                if (a.layer != b.layer) continue;
                __int128 d2 = seg_seg_dist2(a.segment(), b.segment());
                __int128 rhs_lo =
                    (__int128)2 * lo + a.width_nm + b.width_nm;
                if (rhs_lo >= 0 && (__int128)4 * d2 < rhs_lo * rhs_lo) {
                    exact_too_close = true;
                    Point m1 = seg_mid(a.segment()), m2 = seg_mid(b.segment());
                    close_at = {(m1.x + m2.x) / 2, (m1.y + m2.y) / 2};
                    close_layer = a.layer;
                }
                long double dc = std::sqrt((long double)d2);
                long double edge = dc - (a.width_nm + b.width_nm) / 2.0L;
                Point m1 = seg_mid(a.segment()), m2 = seg_mid(b.segment());
                note_tt((double)edge, {(m1.x + m2.x) / 2, (m1.y + m2.y) / 2},
                        a.layer);
            }
        }
        for (const auto& s : tp) {
            for (const auto& p : pads_n) {
                if (p.layer != s.layer) continue;
                __int128 d2 = seg_rect_dist2(s.segment(), p.pad_rect());
                __int128 rhs_lo = (__int128)2 * lo + s.width_nm;
                if (rhs_lo >= 0 && (__int128)4 * d2 < rhs_lo * rhs_lo) {
                    exact_too_close = true;
                    Point m = seg_mid(s.segment());
                    close_at = {(m.x + p.pos.x) / 2, (m.y + p.pos.y) / 2};
                    close_layer = s.layer;
                }
                long double edge =
                    std::sqrt((long double)d2) - s.width_nm / 2.0L;
                Point m = seg_mid(s.segment());
                note_all((double)edge, {(m.x + p.pos.x) / 2, (m.y + p.pos.y) / 2},
                         s.layer);
            }
        }
        for (const auto& s : tn) {
            for (const auto& p : pads_p) {
                if (p.layer != s.layer) continue;
                __int128 d2 = seg_rect_dist2(s.segment(), p.pad_rect());
                __int128 rhs_lo = (__int128)2 * lo + s.width_nm;
                if (rhs_lo >= 0 && (__int128)4 * d2 < rhs_lo * rhs_lo) {
                    exact_too_close = true;
                    Point m = seg_mid(s.segment());
                    close_at = {(m.x + p.pos.x) / 2, (m.y + p.pos.y) / 2};
                    close_layer = s.layer;
                }
                long double edge =
                    std::sqrt((long double)d2) - s.width_nm / 2.0L;
                Point m = seg_mid(s.segment());
                note_all((double)edge, {(m.x + p.pos.x) / 2, (m.y + p.pos.y) / 2},
                         s.layer);
            }
        }
        auto trace_via_gap = [&](const TraceSeg& s, const Via& v) {
            LayerId v_lo = std::min(v.top_layer, v.bottom_layer);
            LayerId v_hi = std::max(v.top_layer, v.bottom_layer);
            if (s.layer < v_lo || s.layer > v_hi) return false;
            Rect vr = Rect::from_center_size(v.pos, v.outer_d_nm, v.outer_d_nm);
            __int128 d2 = seg_rect_dist2(s.segment(), vr);
            __int128 rhs_lo = (__int128)2 * lo + s.width_nm;
            // Issue #14: via barrel is a disc: a square-bbox violation
            // stands only when the disc-vs-capsule check fails too.
            if (rhs_lo >= 0 && (__int128)4 * d2 < rhs_lo * rhs_lo &&
                !via_disc_ok_seg(v.pos, v.outer_d_nm, s.segment(), s.width_nm,
                                 lo)) {
                exact_too_close = true;
                Point m = seg_mid(s.segment());
                close_at = {(m.x + v.pos.x) / 2, (m.y + v.pos.y) / 2};
                close_layer = s.layer;
            }
            long double edge = std::sqrt((long double)d2) - s.width_nm / 2.0L;
            Point m = seg_mid(s.segment());
            note_all((double)edge, {(m.x + v.pos.x) / 2, (m.y + v.pos.y) / 2},
                     s.layer);
            return true;
        };
        for (const auto& s : tp) {
            for (const auto& v : vn) trace_via_gap(s, v);
        }
        for (const auto& s : tn) {
            for (const auto& v : vp) trace_via_gap(s, v);
        }
        for (const auto& a : vp) {
            for (const auto& b : vn) {
                bool overlap =
                    !(b.bottom_layer < std::min(a.top_layer, a.bottom_layer) ||
                      b.top_layer > std::max(a.top_layer, a.bottom_layer));
                if (!overlap) continue;
                Rect ra = Rect::from_center_size(a.pos, a.outer_d_nm, a.outer_d_nm);
                Rect rb = Rect::from_center_size(b.pos, b.outer_d_nm, b.outer_d_nm);
                Coord g = rect_gap(ra, rb);
                // Issue #14: square broadphase, disc-vs-disc exact.
                if (g < lo &&
                    !via_disc_ok_disc(a.pos, a.outer_d_nm, b.pos, b.outer_d_nm,
                                      lo)) {
                    exact_too_close = true;
                    close_at = {(a.pos.x + b.pos.x) / 2, (a.pos.y + b.pos.y) / 2};
                    close_layer = a.top_layer;
                }
                Point at{(a.pos.x + b.pos.x) / 2, (a.pos.y + b.pos.y) / 2};
                note_all((double)g, at, a.top_layer);
            }
        }
        for (const auto& a : pads_p) {
            for (const auto& b : pads_n) {
                if (a.layer != b.layer) continue;
                Coord g = pad_gap_nm(a, b);
                if (g < lo) {
                    exact_too_close = true;
                    close_at = {(a.pos.x + b.pos.x) / 2, (a.pos.y + b.pos.y) / 2};
                    close_layer = a.layer;
                }
                Point at{(a.pos.x + b.pos.x) / 2, (a.pos.y + b.pos.y) / 2};
                note_all((double)g, at, a.layer);
            }
        }

        // Issue #26 ceiling: every trunk (non-fanout) same-layer trace keeps
        // a coupled neighbor within gap + tol. Nearest-neighbor rule, exact
        // integer predicate (4*d2 <= (2*hi + wa + wb)^2); float ranking for
        // the report only. A trunk segment with no same-layer opposite
        // copper at all is not a coupled section (uncoupled path owns it).
        bool drift = false;
        long double drift_dev = 0;  // (nearest edge - gap); strictly-greater wins
        Point drift_at{0, 0};
        LayerId drift_layer = 0;
        {
            std::vector<Point> fanout_pts;
            fanout_pts.reserve(pads_p.size() + pads_n.size());
            for (const auto& p : pads_p) fanout_pts.push_back(p.pos);
            for (const auto& p : pads_n) fanout_pts.push_back(p.pos);
            auto is_fanout = [&](const TraceSeg& s) {
                for (const auto& q : fanout_pts) {
                    if (s.a == q || s.b == q) return true;
                }
                return false;
            };
            auto scan_side = [&](const std::vector<TraceSeg>& self,
                                 const std::vector<TraceSeg>& opp) {
                for (const auto& a : self) {
                    // Fanout (#12 pad columns/jogs) and tuning teeth (#15
                    // trombones) are intentional, codebase-specified
                    // geometry: floor-checked, never ceiling-checked here.
                    if (is_fanout(a) || a.tuning_tooth) continue;
                    bool have_opp = false;
                    bool coupled = false;
                    long double best = 0;
                    Point best_at{0, 0};
                    for (const auto& b : opp) {
                        if (a.layer != b.layer) continue;
                        __int128 d2 = seg_seg_dist2(a.segment(), b.segment());
                        __int128 rhs =
                            (__int128)2 * hi + a.width_nm + b.width_nm;
                        if (rhs >= 0 && (__int128)4 * d2 <= rhs * rhs)
                            coupled = true;
                        long double dc = std::sqrt((long double)d2);
                        long double edge =
                            dc - (a.width_nm + b.width_nm) / 2.0L;
                        Point m1 = seg_mid(a.segment()),
                              m2 = seg_mid(b.segment());
                        Point at{(m1.x + m2.x) / 2, (m1.y + m2.y) / 2};
                        if (!have_opp || edge < best) {
                            have_opp = true;
                            best = edge;
                            best_at = at;
                        }
                    }
                    if (!have_opp) continue;
                    if (!coupled) {
                        long double dev = best - (long double)pr.gap_nm;
                        if (!drift || dev > drift_dev) {
                            drift = true;
                            drift_dev = dev;
                            drift_at = best_at;
                            drift_layer = a.layer;
                        }
                    }
                }
            };
            scan_side(tp, tn);
            scan_side(tn, tp);
        }

        // Worst error + location track the trunk minimum when measurable;
        // a larger drift deviation (issue #26 ceiling) takes precedence so
        // the report points at the worst coupled-section departure.
        long double ref_edge = have_tt ? best_tt : (have_all ? best_all : 0);
        Point ref_at = have_tt ? at_tt : at_all;
        LayerId ref_layer = have_tt ? layer_tt : layer_all;
        if (have_tt || have_all) {
            long double err = fabsl(ref_edge - (long double)pr.gap_nm);
            if (drift && drift_dev > err) {
                err = drift_dev;
                ref_at = drift_at;
                ref_layer = drift_layer;
            }
            d.worst_gap_err_mm = (double)(err / 1e6L);
            d.has_gap_location = true;
            d.gap_x_mm = nm_to_mm(ref_at.x);
            d.gap_y_mm = nm_to_mm(ref_at.y);
            d.gap_layer = ref_layer;
        }

        if (exact_too_close) {
            parts.push_back("GAP_VIOLATION:too_close");
            Violation v;
            v.type = "diffpair_gap";
            v.net_a = pr.net_p;
            v.net_b = pr.net_n;
            v.rule = "diffpair:" + pr.name;
            v.detail = "diffpair " + pr.name + " edge gap below " +
                       std::to_string(nm_to_mm(lo)) + "mm (gap " +
                       std::to_string(nm_to_mm(pr.gap_nm)) + "mm tol " +
                       std::to_string(nm_to_mm(pr.gap_tol_nm)) + "mm)";
            v.x_mm = nm_to_mm(close_at.x);
            v.y_mm = nm_to_mm(close_at.y);
            v.layer = close_layer;
            violations.push_back(v);
        }
        if (drift) {
            // Coupled-but-drifting (issue #26): shared-layer sections exist
            // yet a trunk section's nearest opposite already exceeds gap +
            // tol. Same status token as uncoupling (both are excessive gap)
            // but the detail names the bound, never "uncoupled".
            parts.push_back("GAP_VIOLATION:too_far");
            Violation v;
            v.type = "diffpair_gap";
            v.net_a = pr.net_p;
            v.net_b = pr.net_n;
            v.rule = "diffpair:" + pr.name;
            v.detail = "diffpair " + pr.name + " edge gap above " +
                       std::to_string(nm_to_mm(hi)) + "mm (gap " +
                       std::to_string(nm_to_mm(pr.gap_nm)) + "mm tol " +
                       std::to_string(nm_to_mm(pr.gap_tol_nm)) + "mm)";
            v.x_mm = nm_to_mm(drift_at.x);
            v.y_mm = nm_to_mm(drift_at.y);
            v.layer = drift_layer;
            violations.push_back(v);
        } else if (!have_tt && !tp.empty() && !tn.empty()) {
            // Excessive gap as uncoupling: both members own trace copper
            // but share no layer, so no coupled section exists at all.
            // (Pad-pitch endpoint fanout on a shared layer is NOT this path:
            // it is floor-checked only by the fanout exemption above, while
            // a finite shared-layer trunk minimum is governed by the floor
            // and ceiling branches.)
            parts.push_back("GAP_VIOLATION:too_far");
            Point rep = seg_mid(tp.front().segment());
            Violation v;
            v.type = "diffpair_gap";
            v.net_a = pr.net_p;
            v.net_b = pr.net_n;
            v.rule = "diffpair:" + pr.name;
            v.detail = "diffpair " + pr.name +
                       " members uncoupled: no shared-layer traces (gap effectively "
                       "unbounded, nominal " +
                       std::to_string(nm_to_mm(pr.gap_nm)) + "mm tol " +
                       std::to_string(nm_to_mm(pr.gap_tol_nm)) + "mm)";
            v.x_mm = nm_to_mm(rep.x);
            v.y_mm = nm_to_mm(rep.y);
            v.layer = tp.front().layer;
            violations.push_back(v);
        }
    }

    if (pr.has_max_skew && skew > pr.max_skew_nm) {
        parts.push_back("SKEW_EXCEEDED");
        auto [rep, layer] = first_copper_rep();
        Violation v;
        v.type = "diffpair_skew";
        v.net_a = pr.net_p;
        v.net_b = pr.net_n;
        v.rule = "diffpair:" + pr.name;
        v.detail = "diffpair " + pr.name + " skew " +
                   std::to_string(nm_to_mm(skew)) + "mm exceeds " +
                   std::to_string(nm_to_mm(pr.max_skew_nm)) + "mm (P " +
                   std::to_string(nm_to_mm(lp)) + "mm N " +
                   std::to_string(nm_to_mm(ln)) + "mm)";
        v.x_mm = nm_to_mm(rep.x);
        v.y_mm = nm_to_mm(rep.y);
        v.layer = layer;
        violations.push_back(v);
    }

    // Paired-via count/style/span symmetry (deterministic sorted compare).
    {
        std::string mismatch;
        Point mat{0, 0};
        LayerId mlayer = 0;
        auto by_key = [](const Via& a, const Via& b) {
            if (a.pos.x != b.pos.x) return a.pos.x < b.pos.x;
            if (a.pos.y != b.pos.y) return a.pos.y < b.pos.y;
            if (a.top_layer != b.top_layer) return a.top_layer < b.top_layer;
            if (a.bottom_layer != b.bottom_layer)
                return a.bottom_layer < b.bottom_layer;
            if (a.via_class != b.via_class) return a.via_class < b.via_class;
            if (a.outer_d_nm != b.outer_d_nm) return a.outer_d_nm < b.outer_d_nm;
            return a.hole_d_nm < b.hole_d_nm;
        };
        std::vector<Via> sp = vp, sn = vn;
        std::sort(sp.begin(), sp.end(), by_key);
        std::sort(sn.begin(), sn.end(), by_key);
        if (sp.size() != sn.size()) {
            mismatch = "count:" + std::to_string(sp.size()) + "v" +
                       std::to_string(sn.size());
            if (!sp.empty()) {
                mat = sp.front().pos;
                mlayer = sp.front().top_layer;
            } else if (!sn.empty()) {
                mat = sn.front().pos;
                mlayer = sn.front().top_layer;
            } else {
                auto [rep, layer] = first_copper_rep();
                mat = rep;
                mlayer = layer;
            }
        } else {
            for (std::size_t i = 0; i < sp.size(); ++i) {
                if (sp[i].top_layer != sn[i].top_layer ||
                    sp[i].bottom_layer != sn[i].bottom_layer) {
                    mismatch =
                        "span:P[" + std::to_string(sp[i].top_layer) + "," +
                        std::to_string(sp[i].bottom_layer) + "]vN[" +
                        std::to_string(sn[i].top_layer) + "," +
                        std::to_string(sn[i].bottom_layer) + "]";
                    mat = {(sp[i].pos.x + sn[i].pos.x) / 2,
                           (sp[i].pos.y + sn[i].pos.y) / 2};
                    mlayer = sp[i].top_layer;
                    break;
                }
                if (sp[i].via_class != sn[i].via_class ||
                    sp[i].outer_d_nm != sn[i].outer_d_nm ||
                    sp[i].hole_d_nm != sn[i].hole_d_nm) {
                    mismatch = "style:'" + sp[i].via_class + "'v'" +
                               sn[i].via_class + "'";
                    mat = {(sp[i].pos.x + sn[i].pos.x) / 2,
                           (sp[i].pos.y + sn[i].pos.y) / 2};
                    mlayer = sp[i].top_layer;
                    break;
                }
            }
        }
        d.via_mismatch = mismatch;
        if (!mismatch.empty()) {
            parts.push_back("VIA_MISMATCH:" + mismatch);
            Violation v;
            v.type = "diffpair_via";
            v.net_a = pr.net_p;
            v.net_b = pr.net_n;
            v.rule = "diffpair:" + pr.name;
            v.detail =
                "diffpair " + pr.name + " via mismatch " + mismatch;
            v.x_mm = nm_to_mm(mat.x);
            v.y_mm = nm_to_mm(mat.y);
            v.layer = mlayer;
            violations.push_back(v);
        }
    }

    if (parts.empty()) {
        d.status = "OK";
        d.ok = true;
    } else {
        d.status.clear();
        for (std::size_t i = 0; i < parts.size(); ++i) {
            if (i) d.status += "+";
            d.status += parts[i];
        }
        d.ok = false;
    }
    return d;
}

std::vector<Element> collect_elements(const Board& board) {
    std::vector<Element> elems;
    for (const auto& t : board.terminals) {
        Element e;
        e.kind = Element::Kind::kPad;
        e.net = t.net;
        e.layer = t.layer;
        e.rect = t.pad_rect();
        e.term_id = t.id;
        e.term = &t;  // Issue #31: exact pad shape, not just the AABB.
        elems.push_back(e);
    }
    // Issue #65 follow-up: netless pads are real copper. They take part in no
    // connectivity (nothing to connect to) but they are exactly what a track or
    // via can short against, and leaving them out is why DRC reported
    // `Items shorting two nets (nets <empty> and VCC3V3_PMU)` while our own
    // verifier said the board was clean. Net -1 keeps them out of every per-net
    // grouping and DSU, so this is a clearance-only addition.
    for (const auto& t : board.mechanical_pads) {
        Element e;
        e.kind = Element::Kind::kPad;
        e.net = -1;
        e.layer = t.layer;
        e.rect = t.pad_rect();
        e.term_id = t.id;
        e.term = &t;
        elems.push_back(e);
    }
    for (const auto& t : board.traces) {
        Element e;
        e.kind = Element::Kind::kTrace;
        e.net = t.net;
        e.layer = t.layer;
        e.seg = t.segment();
        e.width = t.width_nm;
        elems.push_back(e);
    }
    for (const auto& v : board.vias) {
        Element e;
        e.kind = Element::Kind::kVia;
        e.net = v.net;
        e.lo = std::min(v.top_layer, v.bottom_layer);
        e.hi = std::max(v.top_layer, v.bottom_layer);
        e.rect = Rect::from_center_size(v.pos, v.outer_d_nm, v.outer_d_nm);
        e.via_pos = v.pos;
        e.via_d = v.outer_d_nm;
        elems.push_back(e);
    }
    // Issue #16: declared pours are fixed copper. Same-net contact counts
    // toward connectivity (valid island contact satisfies the net);
    // foreign-net pours participate in clearance like any other copper.
    // Exception: a refill zone is DERIVED copper -- KiCad recomputes it from
    // the zone outline, so it is re-poured around copper we commit and can never
    // be the party that is too close to it. It still participates in
    // CONNECTIVITY (a pad joined to its own net's refill zone is connected, and
    // the island stitching below still unites its declared islands), but it is
    // skipped for clearance. See PlaneZone::refill for the measurement.
    for (const auto& z : board.planes) {
        Element e;
        e.kind = Element::Kind::kPlane;
        e.net = z.net;
        e.layer = z.layer;
        e.rect = z.bounds();
        e.plane_id = z.id;
        e.plane_island = z.island;
        e.poly = &z.poly;
        e.refill = z.refill;
        if (z.bounds_valid) {
            e.box = z.cached_bounds;
            e.has_box = true;
        } else {
            e.box = z.bounds();  // computes without caching; still usable
            e.has_box = true;
        }
        e.idx = z.index_ptr();
        elems.push_back(e);
    }
    return elems;
}

}  // namespace

// S3 scoped fast-reject (see verifier.h for the soundness contract).
bool BoardVerifier::has_local_violation(const Board& board,
                                        const RuleResolver& resolver,
                                        const ElectricalContext& ctx, NetId net,
                                        const Rect& area) const {
    // Width + off-board over the touched net's traces (exact predicates).
    const bool width_floor_absent = board.defaults.width_floor_absent;
    for (const auto& t : board.traces) {
        if (t.net != net) continue;
        std::string source;
        Coord need = resolver.requiredTraceWidth(t.net, t.layer, ctx, &source);
        if (!width_floor_absent && t.width_nm < need) return true;
        Rect r = t.segment().bounds().expanded(t.width_nm / 2);
        if (!board.bounds().contains(r)) return true;
    }
    // Keepout intrusions over the touched net's traces (exact predicate).
    // Enforced per kind: only keepouts that forbid wires block traces
    // (a via_keepout or place_keepout is not a wire wall).
    for (const auto& ko : board.keepouts) {
        if (!ko.keepout_blocks_trace()) continue;
        for (const auto& t : board.traces) {
            if (t.net != net) continue;
            if (ko.layer != kAllLayers && ko.layer != t.layer) continue;
            Rect copper = t.segment().bounds().expanded(t.width_nm / 2);
            if (copper.intersects(ko.rect)) return true;
        }
    }
    // Via barrels over the touched net: a keepout forbids a via only when
    // its kind names vias (generic keepout or via_keepout).
    for (const auto& ko : board.keepouts) {
        if (!ko.keepout_blocks_via()) continue;
        for (const auto& vv : board.vias) {
            if (vv.net != net) continue;
            if (ko.layer != kAllLayers &&
                (vv.top_layer > ko.layer || vv.bottom_layer < ko.layer))
                continue;
            Rect copper = Rect::from_center_size(vv.pos, vv.outer_d_nm, vv.outer_d_nm);
            if (copper.intersects(ko.rect)) return true;
        }
    }
    // Foreign clearance for pairs involving the touched net near the area.
    // Local need matrix (net vs every net) mirrors the full-verify cache.
    std::map<std::pair<NetId, NetId>, Coord> local_need;
    auto need_for = [&](NetId a, NetId b) {
        auto key = std::make_pair(a, b);
        auto it = local_need.find(key);
        if (it != local_need.end()) return it->second;
        std::string source;
        Coord v = resolver.requiredClearance(a, b, 0, ctx, &source);
        local_need.emplace(key, v);
        return v;
    };
    Coord max_need = 0;
    for (const auto& o : board.nets) max_need = std::max(max_need, need_for(net, o.id));
    // `area` is the caller's copper extent. Even if a caller passes only the
    // centreline box, expand by the widest half width on the board so a
    // foreign element whose copper reaches into `area` is never filtered out.
    // Without this, zero-clearance designs missed real overlaps: the filter
    // margin was 1nm while the copper extended 100um past the centreline.
    Coord hw_max = 0;
    for (const auto& t : board.traces) hw_max = std::max(hw_max, t.width_nm / 2);
    const Rect wide = area.expanded(max_need + hw_max + 1);
    std::vector<Element> elems = collect_elements(board);
    SpatialIndex index(mm_to_nm(1.0));
    for (std::size_t i = 0; i < elems.size(); ++i) {
        IndexedRect r;
        r.rect = elem_bounds(elems[i]);
        r.net = elems[i].net;
        r.layer = elems[i].layer;
        r.index = static_cast<int>(i);
        index.insert(r);
    }
    for (std::size_t i = 0; i < elems.size(); ++i) {
        if (elems[i].net != net) continue;
        Rect here = elem_bounds(elems[i]);
        if (!here.intersects(wide)) continue;
        Rect query = here.expanded(max_need + hw_max + 1);
        for (int j : index.query(query)) {
            // Check the pair from either ordering: the touched net's element
            // may carry the higher index, and skipping j <= i made this check
            // depend on element order (it silently missed real overlaps).
            if (j == static_cast<int>(i)) continue;
            const Element& a = elems[i];
            const Element& b = elems[j];
            if (a.net == b.net) continue;
            if (pair_declared(board, a.net, b.net)) continue;
            if (!elem_layer_overlap(a, b)) continue;
            if (!elem_bounds(b).intersects(wide)) continue;
            // A refill pour is re-poured around copper, so it cannot be the
            // party that is too close. Skipping here (rather than inside
            // elem_gap_ok) keeps same-net refill contacts counting for
            // connectivity, which is checked elsewhere.
            if (a.refill || b.refill) continue;
            if (!elem_gap_ok(a, b, need_for(a.net, b.net))) return true;
        }
    }
    // ---- min_hole_to_hole over the touched net ----
    //
    // This gate is what the escape stage consults before COMMITTING a planned
    // via (engine.cpp escape_gate.has_local_violation). It checked width,
    // off-board, keepouts and foreign clearance but never drill spacing, so a
    // via whose HOLE collides with another hole could be committed freely and
    // only the final full `verify` objected -- by which time the copper was on
    // the board and the whole route was reported as a hard-rule VIOLATION.
    //
    // Measured on devboard: two through-vias on the SAME net at
    // (89.977, 22.373) and (89.977, 22.517) -- 0.144 mm apart with 0.127 mm
    // drills, so the holes sit 0.0170 mm apart against a 0.1500 mm floor
    // ("via and via holes 0.0170mm apart, below board floor 0.1500mm (short
    // 0.1280mm)"). Both the verifier and kicad-cli flag it, so the copper is
    // genuinely illegal; the defect is that the committing gate was blind to
    // it. Drill spacing applies to SAME-NET holes too, which is exactly why
    // the copper loops above (all of which skip `net`) cannot cover it.
    //
    // Mirrors the full verifier's arithmetic: gap between hole EDGES, floor
    // reduced by max_error, and the microvia/microvia exemption.
    if (board.defaults.min_hole_to_hole_nm > 0) {
        const Coord floor_nm =
            board.defaults.min_hole_to_hole_nm - board.defaults.max_error_nm;
        if (floor_nm > 0) {
            for (std::size_t i = 0; i < board.vias.size(); ++i) {
                const Via& a = board.vias[i];
                if (a.net != net || a.hole_d_nm <= 0) continue;
                const bool a_micro = a.kind == ViaKind::kMicro;
                for (std::size_t j = 0; j < board.vias.size(); ++j) {
                    if (i == j) continue;
                    const Via& b = board.vias[j];
                    if (b.hole_d_nm <= 0) continue;
                    if (a_micro && b.kind == ViaKind::kMicro) continue;
                    const Coord dx = b.pos.x - a.pos.x;
                    const Coord dy = b.pos.y - a.pos.y;
                    const Coord centre2 = dx * dx + dy * dy;
                    const Coord reach = floor_nm + (a.hole_d_nm + b.hole_d_nm) / 2;
                    if (centre2 > reach * reach) continue;
                    const Coord centre = static_cast<Coord>(
                        std::sqrt(static_cast<long double>(centre2)));
                    const Coord gap = centre - (a.hole_d_nm + b.hole_d_nm) / 2;
                    if (gap < floor_nm) return true;
                }
            }
            for (const auto& a : board.vias) {
                if (a.net != net || a.hole_d_nm <= 0) continue;
                for (const auto& t : board.terminals) {
                    if (t.hole_d_nm <= 0) continue;
                    // A pad hole is never a microvia, so the exemption cannot
                    // apply when either side is a through-hole land.
                    const Coord dx = t.pos.x - a.pos.x;
                    const Coord dy = t.pos.y - a.pos.y;
                    const Coord centre2 = dx * dx + dy * dy;
                    const Coord reach = floor_nm + (t.hole_d_nm + a.hole_d_nm) / 2;
                    if (centre2 > reach * reach) continue;
                    const Coord centre = static_cast<Coord>(
                        std::sqrt(static_cast<long double>(centre2)));
                    const Coord gap = centre - (t.hole_d_nm + a.hole_d_nm) / 2;
                    if (gap < floor_nm) return true;
                }
            }
        }
    }
    return false;
}

namespace {
// Env-gated phase timing for verify(). COPPERLINE_VERIFY_TIMING=1 turns it on;
// otherwise this is one getenv at startup and nothing else. `verify` is called
// twice per route run (fresh + recheck) and on the SDR board a single call costs
// over 100 s, so knowing WHICH phase owns that time is not optional.
struct VerifyPhaseClock {
    using clk = std::chrono::steady_clock;
    static bool enabled() {
        static const bool on = std::getenv("COPPERLINE_VERIFY_TIMING") != nullptr;
        return on;
    }
    clk::time_point last = clk::now();
    void phase(const char* name) const {
        if (!enabled()) return;
        const auto now = clk::now();
        const double ms = std::chrono::duration<double, std::milli>(now - last).count();
        std::fprintf(stderr, "[verify] %-30s %9.1f ms\n", name, ms);
        const_cast<VerifyPhaseClock*>(this)->last = now;
    }
};
}  // namespace

namespace {
std::uint64_t g_island_ns = 0;
std::uint64_t g_ann_ns = 0;
std::uint64_t g_pair_ns = 0;
std::uint64_t g_pp_ns = 0;
std::uint64_t g_pair_calls = 0;
std::uint64_t g_pp_calls = 0;
}  // namespace

VerifyResult BoardVerifier::verify(const Board& board, const RuleResolver& resolver,
                                   const ElectricalContext& ctx) const {
    VerifyResult out;
    VerifyPhaseClock clock_;
    g_island_ns = 0;
    g_ann_ns = 0;
    g_pair_ns = 0;
    g_pp_ns = 0;
    g_pair_calls = 0;
    g_pp_calls = 0;

    // ---- Collect elements ----
    std::vector<Element> elems = collect_elements(board);
    clock_.phase("collect_elements");

    // ---- Connectivity per net ----
    DSU dsu(static_cast<int>(elems.size()));
    SpatialIndex index(mm_to_nm(1.0));
    for (std::size_t i = 0; i < elems.size(); ++i) {
        IndexedRect r;
        r.rect = elem_bounds(elems[i]);
        r.net = elems[i].net;
        r.layer = elems[i].layer;
        r.index = static_cast<int>(i);
        index.insert(r);
    }
    for (std::size_t i = 0; i < elems.size(); ++i) {
        for (int j : index.query(elem_bounds(elems[i]))) {
            if (j <= static_cast<int>(i)) continue;
            if (elems[i].net != elems[j].net) continue;
            if (elem_touch(elems[i], elems[j])) dsu.unite(static_cast<int>(i), j);
        }
    }
    clock_.phase("connectivity_union");
    // A plated through-hole pad is ONE conductor in KiCad: its barrel plates
    // copper on every layer, so a trace reaching any single layer reaches the
    // pin. The importer fans one physical PTH pad into one Terminal per copper
    // layer (src/kicad.cpp, `thru_hole` -> every `b.layers` id), and each copy
    // carries its own layer, so the generic touch loop above can never unite
    // them -- `elem_touch` requires layer overlap, and a pad lives on exactly
    // one layer. Left alone that makes every through-hole pin a separate
    // island per layer and inflates the open count far past anything KiCad
    // reports (measured on drone-arm main: we said 236 unconnected, kicad-cli
    // said 0; 236 rows over 98 distinct pads = 2.41 rows per pad, and J7.2
    // alone appeared 4 times, once per copper layer).
    //
    // Identity of a barrel is (net, exact position, a real drill): two drilled
    // same-net pads cannot occupy one point unless they are the same barrel.
    // Netless pads are excluded -- they are clearance-only obstacles and never
    // take part in connectivity.
    //
    // The same rule also covers a second, larger population: KiCad treats every
    // pad that carries the SAME PIN NUMBER inside one footprint as a single
    // electrical node, no copper required. Power packages do this constantly --
    // on esc-power 72 pins fan out to 504 extra pad records, and all nine pads
    // of e.g. Q5AL.9 are the one M5_PHA tab. Because those pads are SMD they
    // have no drill, so the barrel key below never fired on them and we
    // reported each tab pad as a separate open (esc-power: 427 rows where
    // kicad-cli reports 47; 335 of the rows were repeats of 58 pin keys).
    // Keying on (component, pin, net) unites both populations with the same
    // identity KiCad uses, and deliberately does NOT unite two pads that share
    // a position but belong to different pins.
    //
    // Netless pads stay out: they are clearance-only obstacles. Pads whose
    // footprint reference or pin number is unknown fall back to the positional
    // barrel key, so fanned through-holes still unite when the importer could
    // not name them.
    {
        std::map<std::tuple<std::string, std::string, NetId>, int> pin_node;
        std::map<std::tuple<NetId, Coord, Coord>, int> barrel;
        for (std::size_t i = 0; i < elems.size(); ++i) {
            const Element& e = elems[i];
            if (e.kind != Element::Kind::kPad) continue;
            if (!e.term) continue;
            if (e.net < 0) continue;
            if (!e.term->component.empty() && !e.term->pin.empty()) {
                const auto key = std::make_tuple(e.term->component, e.term->pin, e.net);
                auto it = pin_node.find(key);
                if (it == pin_node.end()) {
                    pin_node.emplace(key, static_cast<int>(i));
                } else if (it->second != static_cast<int>(i)) {
                    dsu.unite(it->second, static_cast<int>(i));
                }
                continue;
            }
            if (e.term->hole_d_nm <= 0) continue;
            const auto key = std::make_tuple(e.net, e.term->pos.x, e.term->pos.y);
            auto it = barrel.find(key);
            if (it == barrel.end()) {
                barrel.emplace(key, static_cast<int>(i));
            } else if (it->second != static_cast<int>(i)) {
                dsu.unite(it->second, static_cast<int>(i));
            }
        }
    }
    // Issue #16: declared island stitching. Same-(net, island) pours are one
    // electrical network even with no geometric proximity (stitched through
    // other layers), so they unite directly instead of via spatial overlap.
    for (std::size_t i = 0; i < elems.size(); ++i) {
        if (elems[i].kind != Element::Kind::kPlane) continue;
        for (std::size_t j = i + 1; j < elems.size(); ++j) {
            if (elems[j].kind != Element::Kind::kPlane) continue;
            if (elems[i].net != elems[j].net) continue;
            if (elems[i].plane_island == elems[j].plane_island)
                dsu.unite(static_cast<int>(i), static_cast<int>(j));
        }
    }
    out.connected = true;
    for (const auto& net : board.nets) {
        if (net.terminals.size() < 2) continue;
        // Find element indices of this net's pads.
        std::vector<int> pad_elems;
        for (std::size_t i = 0; i < elems.size(); ++i) {
            if (elems[i].kind == Element::Kind::kPad && elems[i].net == net.id)
                pad_elems.push_back(static_cast<int>(i));
        }
        if (pad_elems.empty()) continue;

        // ---- Issue #54: island decomposition ----
        const auto t_island0 = std::chrono::steady_clock::now();
        // Group every element of this net by its DSU root. The unconnected
        // attribution below names ARBITRARY representatives, which on real
        // boards can both sit in the same island; this block records the
        // actual island structure and the closest CROSS-island approach so a
        // repair pass can aim at the real break.
        {
            std::map<int, std::vector<int>> island_elems;
            for (std::size_t i = 0; i < elems.size(); ++i) {
                if (elems[i].net != net.id) continue;
                island_elems[dsu.find(static_cast<int>(i))].push_back(
                    static_cast<int>(i));
            }
            if (island_elems.size() > 1) {
                NetIslands ni;
                ni.net = net.id;
                ni.net_name = net.name;
                ni.island_count = static_cast<int>(island_elems.size());
                std::vector<std::vector<int>> groups;
                for (auto& kv : island_elems) groups.push_back(kv.second);
                // Stable, deterministic island order: largest first, then by
                // the first element index.
                std::sort(groups.begin(), groups.end(),
                          [](const std::vector<int>& a, const std::vector<int>& b) {
                              if (a.size() != b.size()) return a.size() > b.size();
                              return a.front() < b.front();
                          });
                for (std::size_t gi = 0; gi < groups.size(); ++gi) {
                    NetIsland isl;
                    isl.index = static_cast<int>(gi);
                    isl.item_count = static_cast<int>(groups[gi].size());
                    for (int ei : groups[gi]) {
                        const Element& e = elems[ei];
                        if (e.kind == Element::Kind::kPad) {
                            ++isl.pad_count;
                            const Terminal* t = e.term;
                            if (t) isl.pads.push_back(t->component + "." + t->pin);
                        }
                    }
                    std::sort(isl.pads.begin(), isl.pads.end());
                    ni.islands.push_back(std::move(isl));
                }
                // Closest cross-island EDGE gap. Bounded: on a net with many
                // islands the full pairwise sweep is O(n^2) over elements, so
                // cap the islands considered and say so in the report.
                const std::size_t kMaxIslands = 24;
                std::size_t consider = groups.size();
                if (consider > kMaxIslands) {
                    consider = kMaxIslands;
                    ni.pairs_truncated = true;
                }
                auto describe = [&](const Element& e, std::string& kind,
                                    std::string& desc, double& x, double& y) {
                    switch (e.kind) {
                        case Element::Kind::kTrace: {
                            kind = "trace";
                            const NetInfo* fn = board.find_net(e.net);
                            desc = "trace " +
                                   std::to_string(nm_to_mm(e.width)) + "mm";
                            if (fn) desc += " " + fn->name;
                            Point m = seg_mid(e.seg);
                            x = nm_to_mm(m.x);
                            y = nm_to_mm(m.y);
                            break;
                        }
                        case Element::Kind::kPad: {
                            kind = "pad";
                            const Terminal* t = e.term;
                            desc = t ? ("pad " + t->component + "." + t->pin)
                                     : std::string("pad");
                            x = nm_to_mm(e.rect.center().x);
                            y = nm_to_mm(e.rect.center().y);
                            break;
                        }
                        case Element::Kind::kVia: {
                            kind = "via";
                            desc = "via " + std::to_string(nm_to_mm(e.via_d)) + "mm";
                            x = nm_to_mm(e.via_pos.x);
                            y = nm_to_mm(e.via_pos.y);
                            break;
                        }
                        default: {
                            kind = "pour";
                            desc = "pour " + std::to_string(e.plane_id);
                            x = nm_to_mm(e.box.center().x);
                            y = nm_to_mm(e.box.center().y);
                            break;
                        }
                    }
                };
                CrossIslandGap best;
                CrossIslandGap best_pads;
                // Integer-nm incumbents for the prune: exact, no rounding.
                Coord best_nm = 0;
                Coord best_pads_nm = 0;
                // Issue #69: this loop is the entire cost of verify() on a real
                // board -- 104 s of a 105 s call on the SDR board, where every
                // net with >1 island walks its island pairs element-by-element.
                // Two facts make it cheap without changing a single answer:
                //
                //  * `a_has_pad`/`b_has_pad` are properties of the ISLANDS, not
                //    of the element pair, and were recomputed for every pair.
                //  * `rect_gap2` is a proven lower bound on the copper gap of a
                //    non-plane element, so a pair whose box gap already exceeds
                //    the best found can never improve either result. Plane
                //    elements are exempt: their copper is the polygon, which can
                //    sit much closer than the bbox suggests.
                std::vector<char> group_has_pad(consider, 0);
                for (std::size_t ga = 0; ga < consider; ++ga) {
                    for (int q : groups[ga])
                        if (elems[q].kind == Element::Kind::kPad) {
                            group_has_pad[ga] = 1;
                            break;
                        }
                }
                // elem_bounds is pure and already folds each element's copper
                // half-width in, so its gap is a LOWER bound on the copper gap:
                // expanding a box by `d` shrinks its gap by 2d, hence
                // floor(sqrt(rect_gap2)) <= true copper gap. That holds for a
                // pour too -- a polygon lies inside its bbox, so boxes that are
                // `g` apart cannot hold copper closer than `g`. (When the boxes
                // intersect the bound degrades to 0, i.e. no prune, but it is
                // never wrong.)
                std::vector<Rect> elem_box(elems.size());
                for (std::size_t i = 0; i < elems.size(); ++i)
                    elem_box[i] = elem_bounds(elems[i]);
                auto box_gap_nm = [&](int ea, int eb) -> Coord {
                    return static_cast<Coord>(std::sqrt(static_cast<long double>(
                        rect_gap2(elem_box[ea], elem_box[eb]))));
                };
                const auto t_pair0 = std::chrono::steady_clock::now();
                for (std::size_t ga = 0; ga < consider; ++ga) {
                    for (std::size_t gb = ga + 1; gb < consider; ++gb) {
                        const bool a_has_pad = group_has_pad[ga] != 0;
                        const bool b_has_pad = group_has_pad[gb] != 0;
                        const bool want_pads = a_has_pad && b_has_pad;
                        for (int ea : groups[ga]) {
                            for (int eb : groups[gb]) {
                                // Prune on the proven lower bound before paying
                                // for exact geometry. The incumbent is the
                                // running minimum over every island pair already
                                // considered, so a pair that cannot beat either
                                // incumbent cannot change the answer. Both
                                // incumbents are carried as integer nm so the
                                // comparison never rounds.
                                const Coord lb = box_gap_nm(ea, eb);
                                if (lb >= 0) {
                                    const bool beats_best =
                                        !best.valid || lb < best_nm;
                                    const bool beats_pads =
                                        !want_pads || !best_pads.valid ||
                                        lb < best_pads_nm;
                                    if (!beats_best && !beats_pads) continue;
                                }
                                const Element& A = elems[ea];
                                const Element& B = elems[eb];
                                if (!elem_layer_overlap(A, B)) continue;
                                if (VerifyPhaseClock::enabled()) {
                                    ++g_pair_calls;
                                    if (A.kind == Element::Kind::kPlane &&
                                        B.kind == Element::Kind::kPlane) ++g_pp_calls;
                                }
                                // Edge distance: subtract half-widths, then
                                // clamp so overlapping copper reads 0.
                                const auto t_gap0 = std::chrono::steady_clock::now();
                                double gap = elem_gap_mm(A, B);
                                if (VerifyPhaseClock::enabled() &&
                                    A.kind == Element::Kind::kPlane &&
                                    B.kind == Element::Kind::kPlane)
                                    g_pp_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(
                                        std::chrono::steady_clock::now() - t_gap0).count();
                                if (gap < 0.0) gap = 0.0;
                                auto fill = [&](CrossIslandGap& g) {
                                    g.valid = true;
                                    g.island_a = static_cast<int>(ga);
                                    g.island_b = static_cast<int>(gb);
                                    std::string ka, da, kb, db;
                                    double ax = 0, ay = 0, bx = 0, by = 0;
                                    describe(A, ka, da, ax, ay);
                                    describe(B, kb, db, bx, by);
                                    g.item_a = IslandItem{ka, da, ax, ay};
                                    g.item_b = IslandItem{kb, db, bx, by};
                                    g.gap_mm = gap;
                                    g.x_mm = (ax + bx) / 2.0;
                                    g.y_mm = (ay + by) / 2.0;
                                };
                                if (!best.valid || gap < best.gap_mm) {
                                    fill(best);
                                    best_nm = static_cast<Coord>(gap * 1e6);
                                }
                                if (want_pads &&
                                    (!best_pads.valid || gap < best_pads.gap_mm)) {
                                    fill(best_pads);
                                    best_pads_nm = static_cast<Coord>(gap * 1e6);
                                }
                            }
                        }
                    }
                }
                g_pair_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now() - t_pair0).count();
                // Issue #54: name the foreign object sitting in the straight
                // line between the two islands. Without it a rejected repair
                // and a mis-modelled repair look identical, which is exactly
                // how fifteen dead algorithms got blamed on one wrong target.
                // Edge distance from a foreign element to the straight line
                // that would join the two islands. This -- not the distance to
                // an endpoint -- is what decides whether the object is actually
                // IN THE WAY.
                auto gap_to_join = [&](const Element& e, Segment join) -> double {
                    if (e.kind == Element::Kind::kTrace) {
                        double d = std::sqrt(static_cast<double>(
                            seg_seg_dist2(join, e.seg)));
                        return (d - e.width / 2.0) / 1e6;
                    }
                    if (e.term != nullptr) {
                        return pad_seg_dist(*e.term, join.a.x, join.a.y, join.b.x,
                                            join.b.y) / 1e6;
                    }
                    if (e.kind == Element::Kind::kVia) {
                        // Disc barrel: centre distance minus the radius.
                        double d = std::sqrt(static_cast<double>(
                            point_seg_dist2(e.via_pos, join)));
                        return (d - e.via_d / 2.0) / 1e6;
                    }
                    double d = std::sqrt(static_cast<double>(
                        seg_rect_dist2(join, e.rect)));
                    return d / 1e6;
                };
                auto annotate_blocker = [&](CrossIslandGap& g) {
                    if (!g.valid || g.island_a < 0) return;
                    // The conservative standoff a bridging trace owes: the
                    // widest required clearance this net sees against any other
                    // net on the board.
                    double need_mm = 0.0;
                    for (const auto& o : board.nets) {
                        if (o.id == net.id) continue;
                        std::string src;
                        const double vm = nm_to_mm(
                            resolver.requiredClearance(net.id, o.id, 0, ctx, &src));
                        if (vm > need_mm) need_mm = vm;
                    }
                    const Segment join{{mm_to_nm(g.item_a.x_mm), mm_to_nm(g.item_a.y_mm)},
                                       {mm_to_nm(g.item_b.x_mm), mm_to_nm(g.item_b.y_mm)}};
                    const Coord reach = mm_to_nm(need_mm) + mm_to_nm(0.02);
                    const Rect probe = join.bounds().expanded(reach + mm_to_nm(1.0));
                    double worst = 0.0;
                    bool found = false;
                    for (int ei : index.query(probe)) {
                        const Element& e = elems[ei];
                        if (e.net == net.id) continue;
                        if (e.refill) continue;  // derived copper: not an obstruction
                        const double d = gap_to_join(e, join);
                        // Only objects INSIDE the required corridor obstruct.
                        if (d >= need_mm) continue;
                        if (!found || d < worst) {
                            worst = d;
                            found = true;
                            std::string kind, desc;
                            double x = 0, y = 0;
                            describe(e, kind, desc, x, y);
                            g.blocker = desc;
                            g.blocker_net = e.net;
                            const NetInfo* fn = board.find_net(e.net);
                            g.blocker_net_name = fn ? fn->name : std::string();
                            g.blocker_gap_mm = d;
                            g.has_blocker = true;
                            g.blocker_shortfall_mm = need_mm - d;
                        }
                    }
                };
                const auto t_ann0 = std::chrono::steady_clock::now();
                annotate_blocker(best);
                annotate_blocker(best_pads);
                g_ann_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now() - t_ann0).count();
                ni.closest = best;
                ni.closest_with_pads = best_pads;
                out.island_nets.push_back(std::move(ni));
            }
        }
        if (VerifyPhaseClock::enabled())
            g_island_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - t_island0).count();

        int root = dsu.find(pad_elems[0]);
        for (std::size_t k = 1; k < pad_elems.size(); ++k) {
            if (dsu.find(pad_elems[k]) != root) {
                out.connected = false;
                // Attribute to the disconnected pad's terminal.
                //
                // One row per PIN, not per terminal: a power tab is one
                // electrical node spread over up to nine pad records, and each
                // record is its own Terminal, so reporting per terminal turned
                // one broken tab into nine rows (esc-power: 427 rows over 150
                // distinct pins where kicad-cli reports 47). KiCad names the
                // pin, not the pad record, so we do the same.
                std::set<std::pair<std::string, std::string>> reported;
                for (TermId tid : net.terminals) {
                    const Terminal* t = board.find_terminal(tid);
                    if (!t) continue;
                    const auto pin_key = std::make_pair(t->component, t->pin);
                    if (reported.count(pin_key) != 0) continue;
                    for (int ei : pad_elems) {
                        if (elems[ei].term_id == tid && dsu.find(ei) != root) {
                            reported.insert(pin_key);
                            Unconnected u;
                            u.net = net.id;
                            u.net_name = net.name;
                            u.terminal = tid;
                            u.component = t->component;
                            u.pin = t->pin;
                            out.unconnected.push_back(u);
                            break;
                        }
                    }
                }
                break;
            }
        }
    }

    // ---- Width + via rules ----
    clock_.phase("net_analysis");
    // Issue #62: an EXPLICIT `min_track_width: 0` in the project means the
    // design imposes no width floor (the dev board is exactly this: 0.0 in
    // design_settings, 0.100/0.127 mm traces, and 0 width violations from
    // KiCad's own DRC). Inventing a floor from our defaults or from the net
    // class interactive width reported 442 phantom hits on that board.
    const bool width_floor_absent = board.defaults.width_floor_absent;
    for (const auto& t : board.traces) {
        std::string source;
        Coord need = resolver.requiredTraceWidth(t.net, t.layer, ctx, &source);
        if (!width_floor_absent && t.width_nm < need) {
            const NetInfo* n = board.find_net(t.net);
            Violation v;
            v.type = "width";
            v.net_a = t.net;
            v.rule = source;
            v.detail = "trace width " + std::to_string(nm_to_mm(t.width_nm)) + "mm below " +
                       std::to_string(nm_to_mm(need)) + "mm required for net " +
                       (n ? n->name : "?");
            v.x_mm = nm_to_mm((t.a.x + t.b.x) / 2);
            v.y_mm = nm_to_mm((t.a.y + t.b.y) / 2);
            v.layer = t.layer;
            out.violations.push_back(v);
        }
        Rect r = t.segment().bounds().expanded(t.width_nm / 2);
        if (!board.bounds().contains(r)) {
            Violation v;
            v.type = "off_board";
            v.net_a = t.net;
            v.rule = "board_bounds";
            v.detail = "trace copper leaves the board outline";
            v.x_mm = nm_to_mm((t.a.x + t.b.x) / 2);
            v.y_mm = nm_to_mm((t.a.y + t.b.y) / 2);
            v.layer = t.layer;
            out.violations.push_back(v);
        }
    }
    // ---- Issue #11: controlled-impedance check ----
    // Every trace of an impedance-controlled net must sit on an eligible
    // layer with an estimated impedance inside target +/- tolerance. The
    // width floor above already enforces the ampacity minimum, so this
    // predicate is purely the impedance half of the reconciliation.
    for (const auto& t : board.traces) {
        const NetInfo* n = board.find_net(t.net);
        if (!n || !resolver.impedance().has_target(*n)) continue;
        double tol = resolver.impedance().tolerance_for(*n);
        std::string model;
        double est = resolver.impedanceEstimate(t.net, t.layer, t.width_nm, ctx,
                                                &model);
        auto rep = [&]() {
            Violation v;
            v.net_a = t.net;
            v.x_mm = nm_to_mm((t.a.x + t.b.x) / 2);
            v.y_mm = nm_to_mm((t.a.y + t.b.y) / 2);
            v.layer = t.layer;
            return v;
        };
        if (est < 0) {
            Violation v = rep();
            v.type = "impedance";
            v.rule = "impedance_ineligible_layer";
            v.detail = "net " + n->name + " trace on layer " +
                       std::to_string(t.layer) +
                       " has no impedance stackup (no dielectric/er or non-signal)";
            out.violations.push_back(v);
            continue;
        }
        double err = std::fabs(est - n->target_impedance_ohms) / n->target_impedance_ohms;
        if (err > tol + 1e-9) {
            Violation v = rep();
            v.type = "impedance";
            v.rule = model.empty() ? "impedance" : ("impedance_" + model);
            v.detail = "net " + n->name + " estimated " + std::to_string(est) +
                       " ohms vs target " + std::to_string(n->target_impedance_ohms) +
                       " ohms (+/-" + std::to_string(tol * 100.0) + "%, error " +
                       std::to_string(err * 100.0) + "%) on layer " +
                       std::to_string(t.layer) + " [" + model + "]";
            out.violations.push_back(v);
        }
    }
    // S5: per-(net, layer) same-net connectivity is shared across all
    // over-current vias instead of rebuilding the per-layer DSU per via.
    // Union order (element order, a<b pairs, bounds prefilter) is identical
    // to the old inline rebuild, so partitions — and verdicts — match
    // exactly. DSU::find is const (mutable path compression), hence the
    // cache is safe to share read-only.
    struct LayerConn {
        std::vector<int> nodes;   // element indices present on the layer
        std::vector<int> pos_of;  // element index -> position in nodes
        DSU dsu{0};
    };
    std::map<std::pair<NetId, LayerId>, LayerConn> layer_conns;
    auto layer_conn = [&](NetId net, LayerId layer) -> const LayerConn& {
        auto key = std::make_pair(net, layer);
        auto it = layer_conns.find(key);
        if (it != layer_conns.end()) return it->second;
        LayerConn lc;
        lc.pos_of.assign(elems.size(), -1);
        lc.nodes.reserve(elems.size());
        for (std::size_t ei = 0; ei < elems.size(); ++ei) {
            if (elems[ei].net != net) continue;
            if (!elem_present_on(elems[ei], layer)) continue;
            lc.pos_of[ei] = static_cast<int>(lc.nodes.size());
            lc.nodes.push_back(static_cast<int>(ei));
        }
        lc.dsu = DSU(static_cast<int>(lc.nodes.size()));
        for (std::size_t a = 0; a < lc.nodes.size(); ++a) {
            for (std::size_t b = a + 1; b < lc.nodes.size(); ++b) {
                const Element& ea = elems[lc.nodes[a]];
                const Element& eb = elems[lc.nodes[b]];
                if (!elem_bounds(ea).intersects(elem_bounds(eb))) continue;
                if (elem_layer_touch(ea, eb))
                    lc.dsu.unite(static_cast<int>(a), static_cast<int>(b));
            }
        }
        return layer_conns.emplace(key, std::move(lc)).first->second;
    };
    for (std::size_t vi = 0; vi < board.vias.size(); ++vi) {
        const Via& v = board.vias[vi];
        const NetInfo* n = board.find_net(v.net);
        if (!n) continue;
        bool dummy = false;
        double current = resolver.current().effective_current(*n, board.defaults, dummy);
        // Resolve the style actually used: named class wins when present so a
        // legal-but-small class reports over-current instead of "unknown".
        ViaStyle style;
        bool have_style = false;
        bool named_unknown = false;
        if (!v.via_class.empty()) {
            have_style = resolver.lookup_via_style(v.via_class, style);
            named_unknown = !have_style;
        } else {
            LayerSpan span{v.top_layer, v.bottom_layer};
            have_style = resolver.select_via(v.net, span, style);
        }
        if (named_unknown) {
            Violation x;
            x.type = "via_class";
            x.net_a = v.net;
            x.rule = "via_class_unknown";
            x.detail = "via uses unknown class '" + v.via_class + "'";
            x.x_mm = nm_to_mm(v.pos.x);
            x.y_mm = nm_to_mm(v.pos.y);
            out.violations.push_back(x);
        } else if (!have_style) {
            // No single via carries this current. Routed bundles always name
            // their class (see the cluster check below), so class-less copper
            // here is user input: report the parallel count the net needs.
            int need = 1;
            std::string best;
            for (const auto& s : resolver.via_styles()) {
                bool dummy2 = false;
                double ic = resolver.current().effective_current(*n, board.defaults, dummy2);
                int k = s.max_current_a > 0
                            ? std::max(1, static_cast<int>(
                                              std::ceil(ic / s.max_current_a)))
                            : 1;
                if (best.empty() || k < need) {
                    need = k;
                    best = s.name;
                }
            }
            Violation x;
            x.type = "via_current";
            x.net_a = v.net;
            x.rule = "via_current_class";
            x.detail = "no via class meets " + std::to_string(current) + "A for net " +
                       n->name + " (needs " + std::to_string(need) +
                       " parallel vias of '" + best + "')";
            x.x_mm = nm_to_mm(v.pos.x);
            x.y_mm = nm_to_mm(v.pos.y);
            out.violations.push_back(x);
        } else if (current > style.max_current_a) {
            // Parallel-bundle allowance (issues #5/#25): a via over its
            // single limit still passes only when it sits inside a proven
            // same-net/same-class parallel transition cluster: >= need vias
            // (itself included) within the bundle diameter that are tied
            // together on BOTH transition layers through same-net
            // trace/via/pad copper on each layer (the planner's star stubs
            // satisfy this). Nearby-but-unstitched vias do not share
            // current, so they never pass. An isolated over-current via
            // still fails.
            bool dummy3 = false;
            double ic = resolver.current().effective_current(*n, board.defaults, dummy3);
            int need = style.max_current_a > 0
                           ? std::max(1, static_cast<int>(
                                             std::ceil(ic / style.max_current_a)))
                           : 1;
            int nearby = 0;
            int connected = 0;
            if (need > 1) {
                Coord window = 2 * via_bundle_radius(style, need);
                LayerId lo = std::min(v.top_layer, v.bottom_layer);
                LayerId hi = std::max(v.top_layer, v.bottom_layer);
                std::vector<int> pool;
                for (std::size_t wi = 0; wi < board.vias.size(); ++wi) {
                    const Via& w = board.vias[wi];
                    if (w.net != v.net) continue;
                    if (w.via_class != v.via_class) continue;
                    LayerId wlo = std::min(w.top_layer, w.bottom_layer);
                    LayerId whi = std::max(w.top_layer, w.bottom_layer);
                    if (whi < lo || wlo > hi) continue;
                    if (manhattan(w.pos, v.pos) <= window)
                        pool.push_back(static_cast<int>(wi));
                }
                std::sort(pool.begin(), pool.end(), [&](int a, int b) {
                    const Via& va = board.vias[static_cast<std::size_t>(a)];
                    const Via& vb = board.vias[static_cast<std::size_t>(b)];
                    if (va.pos.x != vb.pos.x) return va.pos.x < vb.pos.x;
                    if (va.pos.y != vb.pos.y) return va.pos.y < vb.pos.y;
                    if (va.top_layer != vb.top_layer)
                        return va.top_layer < vb.top_layer;
                    return va.bottom_layer < vb.bottom_layer;
                });
                nearby = static_cast<int>(pool.size());
                if (nearby >= need) {
                    const std::size_t via_base =
                        board.terminals.size() + board.traces.size();
                    const int v_elem = static_cast<int>(via_base + vi);
                    std::vector<LayerId> layers{lo};
                    if (hi != lo) layers.push_back(hi);
                    std::vector<int> cluster = pool;
                    for (LayerId layer : layers) {
                        const LayerConn& lc = layer_conn(v.net, layer);
                        if (v_elem < 0 ||
                            static_cast<std::size_t>(v_elem) >= lc.pos_of.size() ||
                            lc.pos_of[static_cast<std::size_t>(v_elem)] < 0) {
                            cluster.clear();
                            break;
                        }
                        int root = lc.dsu.find(
                            lc.pos_of[static_cast<std::size_t>(v_elem)]);
                        std::vector<int> next;
                        next.reserve(cluster.size());
                        for (int idx : cluster) {
                            std::size_t e =
                                via_base + static_cast<std::size_t>(idx);
                            if (e >= lc.pos_of.size() || lc.pos_of[e] < 0)
                                continue;
                            if (lc.dsu.find(lc.pos_of[e]) == root)
                                next.push_back(idx);
                        }
                        cluster = std::move(next);
                        if (static_cast<int>(cluster.size()) < need) break;
                    }
                    connected = static_cast<int>(cluster.size());
                }
            }
            if (need <= 1 || connected < need) {
                Violation x;
                x.type = "via_current";
                x.net_a = v.net;
                x.rule = "via_current_class";
                x.detail = "via class '" + style.name + "' carries " +
                           std::to_string(current) + "A over " +
                           std::to_string(style.max_current_a) + "A limit";
                if (need > 1)
                    x.detail += " (needs " + std::to_string(need) + " in parallel, found " +
                                std::to_string(nearby) + " nearby, " +
                                std::to_string(connected) + " connected)";
                x.x_mm = nm_to_mm(v.pos.x);
                x.y_mm = nm_to_mm(v.pos.y);
                out.violations.push_back(x);
            }
        }
    }

    // ---- Clearance between foreign copper ----
    clock_.phase("width_impedance");
    // S5: net-pair needs are resolved once (the resolver is pure for a fixed
    // board/ctx) and reused for every element pair; the max over the same
    // matrix bounds index queries exactly as before.
    std::map<std::pair<NetId, NetId>, std::pair<Coord, std::string>> need_cache;
    auto need_for = [&](NetId na, NetId nb) -> const std::pair<Coord, std::string>& {
        auto key = std::make_pair(na, nb);
        auto it = need_cache.find(key);
        if (it != need_cache.end()) return it->second;
        std::string source;
        Coord v = resolver.requiredClearance(na, nb, 0, ctx, &source);
        return need_cache.emplace(key, std::make_pair(v, source)).first->second;
    };
    Coord max_clear = board.defaults.clearance_nm;
    for (std::size_t i = 0; i < board.nets.size(); ++i) {
        for (std::size_t j = i + 1; j < board.nets.size(); ++j) {
            max_clear = std::max(
                max_clear, need_for(board.nets[i].id, board.nets[j].id).first);
        }
    }
    for (std::size_t i = 0; i < elems.size(); ++i) {
        Rect area = elem_bounds(elems[i]).expanded(max_clear + 1);
        for (int j : index.query(area)) {
            if (j <= static_cast<int>(i)) continue;
            const Element& a = elems[i];
            const Element& b = elems[j];
            if (a.net == b.net) continue;
            // Issue #13: P/N coupling is governed by the pair gap, not by
            // the voltage table. Generic clearance skips declared pairs;
            // verify_one_pair enforces the gap exactly below.
            if (pair_declared(board, a.net, b.net)) continue;
            if (!elem_layer_overlap(a, b)) continue;
            // A refill pour is derived copper: the zone is re-poured around
            // whatever we commit, so it never sources a clearance violation.
            // See PlaneZone::refill.
            if (a.refill || b.refill) continue;
            const auto& need_src = need_for(a.net, b.net);
            Coord need = need_src.first;
            const std::string& source = need_src.second;
            // DRC acceptance tolerance: KiCad's max_error is how far under a
            // rule copper may sit before DRC reports it (its geometry engine is
            // integer-nm while rules are millimetres), NOT a manufacture floor.
            // Adopting it makes our verdict agree with KiCad's on real boards
            // without relaxing anything the design actually promises. 0 on
            // programmatic boards keeps unit-test behaviour bit-exact.
            if (board.defaults.max_error_nm > 0 && need > board.defaults.max_error_nm)
                need -= board.defaults.max_error_nm;
            if (!elem_gap_ok(a, b, need)) {
                const NetInfo* na = board.find_net(a.net);
                const NetInfo* nb = board.find_net(b.net);
                Violation v;
                v.type = "clearance";
                v.net_a = a.net;
                v.net_b = b.net;
                v.rule = source;
                double gap_mm = elem_gap_mm(a, b);
                auto kind_name = [](Element::Kind k) {
                    switch (k) {
                        case Element::Kind::kTrace: return "trace";
                        case Element::Kind::kPad: return "pad";
                        case Element::Kind::kVia: return "via";
                        case Element::Kind::kPlane: return "plane";
                    }
                    return "?";
                };
                v.detail = "clearance " + std::to_string(gap_mm) + "mm below " +
                           std::to_string(nm_to_mm(need)) + "mm between " +
                           (na ? na->name : "?") + " (" + kind_name(a.kind) +
                           ", L" + std::to_string(a.layer) + ") and " +
                           (nb ? nb->name : "?") + " (" + kind_name(b.kind) +
                           ", L" + std::to_string(b.layer) + ")";
                // Explainability (issue #6): when a per-net floor raised the
                // stage-1 candidate, report both so agents can see why.
                ClearanceResolution res = resolver.clearanceResolution(a.net, b.net, 0, ctx);
                if (res.floor_applied) {
                    v.detail += " [candidate=" + res.candidate_source + " " +
                                std::to_string(nm_to_mm(res.candidate_nm)) + "mm floor=" +
                                std::to_string(nm_to_mm(res.floor_nm)) + "mm]";
                }
                Point rep = elem_rep(a, b);
                v.x_mm = nm_to_mm(rep.x);
                v.y_mm = nm_to_mm(rep.y);
                v.layer = a.layer;
                out.violations.push_back(v);
            }
        }
    }

    // ---- Keepout intrusions ----
    clock_.phase("clearance");
    // Each region enforces only what its kind forbids: wire kinds block
    // traces, via kinds block via barrels, generic blocks everything, and
    // a placement keepout only flags pads. Bend/elongation keepouts map to
    // wire enforcement (the model has no bend/elongation objects).
    for (const auto& ko : board.keepouts) {
        for (const auto& t : board.traces) {
            if (!ko.keepout_blocks_trace()) continue;
            if (ko.layer != kAllLayers && ko.layer != t.layer) continue;
            Rect copper = t.segment().bounds().expanded(t.width_nm / 2);
            if (copper.intersects(ko.rect)) {
                Violation v;
                v.type = "overlap";
                v.net_a = t.net;
                v.rule = "keepout";
                v.detail = "trace enters keepout" +
                           (ko.reason.empty() ? "" : " (" + ko.reason + ")");
                v.x_mm = nm_to_mm((t.a.x + t.b.x) / 2);
                v.y_mm = nm_to_mm((t.a.y + t.b.y) / 2);
                v.layer = t.layer;
                out.violations.push_back(v);
            }
        }
        for (const auto& vv : board.vias) {
            if (!ko.keepout_blocks_via()) continue;
            if (ko.layer != kAllLayers &&
                (vv.top_layer > ko.layer || vv.bottom_layer < ko.layer))
                continue;
            Rect copper = Rect::from_center_size(vv.pos, vv.outer_d_nm, vv.outer_d_nm);
            if (copper.intersects(ko.rect)) {
                Violation v;
                v.type = "overlap";
                v.net_a = vv.net;
                v.rule = "keepout";
                v.detail = "via enters keepout" +
                           (ko.reason.empty() ? "" : " (" + ko.reason + ")");
                v.x_mm = nm_to_mm(vv.pos.x);
                v.y_mm = nm_to_mm(vv.pos.y);
                v.layer = vv.top_layer;
                out.violations.push_back(v);
            }
        }
        for (const auto& t : board.terminals) {
            if (!ko.keepout_blocks_pad()) continue;
            if (ko.layer != kAllLayers && ko.layer != t.layer) continue;
            // Pads landing in keepouts: flag only when the pad center is inside
            // (pads are fixed input; full DRC of imports is Prompt-5 work).
            if (ko.rect.contains(t.pos)) {
                Violation v;
                v.type = "overlap";
                v.net_a = t.net;
                v.rule = "keepout";
                v.detail = "pad inside keepout" +
                           (ko.reason.empty() ? "" : " (" + ko.reason + ")");
                v.x_mm = nm_to_mm(t.pos.x);
                v.y_mm = nm_to_mm(t.pos.y);
                v.layer = t.layer;
                out.violations.push_back(v);
            }
        }
    }

    clock_.phase("keepout");
    // ---- Issue #13: pair-aware verification from committed copper ----
    // Pair declarations sorted by id for determinism. Uses traces/vias/pads
    // only, never router metadata. Each failing aspect is a hard violation
    // so the final success gate (COMPLETE requires verifier clean) refuses
    // bad pairs. S5: per-net member lists are indexed once here (ascending
    // board order, identical to the old per-pair rescans).
    {
        NetMembers traces_of, vias_of, terms_of;
        for (std::size_t i = 0; i < board.traces.size(); ++i)
            traces_of[board.traces[i].net].push_back(i);
        for (std::size_t i = 0; i < board.vias.size(); ++i)
            vias_of[board.vias[i].net].push_back(i);
        for (std::size_t i = 0; i < board.terminals.size(); ++i)
            terms_of[board.terminals[i].net].push_back(i);
        std::vector<DiffPair> pairs_sorted = board.diffpairs;
        std::sort(pairs_sorted.begin(), pairs_sorted.end(),
                  [](const DiffPair& a, const DiffPair& b) { return a.id < b.id; });
        for (const auto& pr : pairs_sorted) {
            out.pairs.push_back(
                verify_one_pair(board, pr, out.violations, traces_of, vias_of, terms_of));
        }
    }

    clock_.phase("keepout2");
    // Shared reporting helpers for the rule checks below. Function scope, not
    // inside the hole block, because min_copper_edge_clearance runs after that
    // block closes.
    auto emit = [&](const char* type, const char* rule, std::string detail,
                    Point at, LayerId layer, NetId na) {
        Violation v;
        v.type = type;
        v.rule = rule;
        v.net_a = na;
        v.detail = std::move(detail);
        v.x_mm = nm_to_mm(at.x);
        v.y_mm = nm_to_mm(at.y);
        v.layer = layer;
        out.violations.push_back(std::move(v));
    };
    auto mm3 = [](double v) {
        char b[32];
        std::snprintf(b, sizeof b, "%.4f", v);
        return std::string(b);
    };
    // Distance from a point to the nearest copper of one element (nm), for the
    // kinds whose shape the hole query needs.
    auto point_to_elem = [](const Element& e, Point p) -> double {
        if (e.kind == Element::Kind::kTrace) {
            return padgeom_detail::point_seg_dist(
                static_cast<double>(p.x), static_cast<double>(p.y),
                static_cast<double>(e.seg.a.x), static_cast<double>(e.seg.a.y),
                static_cast<double>(e.seg.b.x), static_cast<double>(e.seg.b.y)) -
                   static_cast<double>(e.width) / 2.0;
        }
        if (e.kind == Element::Kind::kVia) {
            return std::hypot(static_cast<double>(e.via_pos.x - p.x),
                              static_cast<double>(e.via_pos.y - p.y)) -
                   static_cast<double>(e.via_d) / 2.0;
        }
        if (e.term != nullptr) {
            return pad_seg_dist(*e.term, static_cast<double>(p.x),
                                static_cast<double>(p.y), static_cast<double>(p.x),
                                static_cast<double>(p.y));
        }
        // Fallback: exact point-to-rectangle distance on the bounding box.
        const double dx = std::max({static_cast<double>(e.rect.x1 - p.x), 0.0,
                                    static_cast<double>(p.x - e.rect.x2)});
        const double dy = std::max({static_cast<double>(e.rect.y1 - p.y), 0.0,
                                    static_cast<double>(p.y - e.rect.y2)});
        return std::hypot(dx, dy);
    };

    // ---- Hole / via floors (native DRC parity) ----
    // KiCad validates four hole constraints this verifier never checked:
    // `min_via_diameter`, `min_through_hole_diameter`, `min_via_annular_width`
    // and `min_hole_to_hole`. All four were imported into BoardDefaults by
    // apply_project_rules() and then read by nobody, so `router verify` printed
    // "PASS: connected, legal" on geometry KiCad's own DRC rejects.
    //
    // Measured with kicad-cli 9.0.7 on synthetic fixtures before this block
    // existed (board floor min_hole_to_hole 0.25, min_via_diameter 0.6,
    // min_via_annular_width 0.1, min_through_hole_diameter 0.3):
    //   * two same-net vias, 0.30 drills, centres 0.40 apart (hole gap 0.10)
    //     -> we said legal; KiCad: "Drilled hole too close to other hole
    //        (board setup constraints min 0.2495 mm; actual 0.1000 mm)".
    //   * one via 0.50 outer / 0.40 drill (annular 0.050)
    //     -> we said legal; KiCad: "Annular width (min 0.1000 mm; actual
    //        0.0500 mm)" AND "Via diameter (min 0.6000 mm; actual 0.5000 mm)".
    //
    // Every check uses KiCad's own tolerance: `max_error` is how far under a
    // rule geometry may sit before DRC reports it -- KiCad printed "min
    // 0.2495 mm" for a 0.25 mm rule, i.e. floor - max_error. Applying the raw
    // floor would invent violations from integer-nm rounding that KiCad
    // accepts, which is the exact failure mode issue #62 documented.
    //
    // Deliberately NOT checked here (imported, still surfaced as import
    // warnings): min_hole_clearance and min_copper_edge_clearance. Both need
    // hole-vs-arbitrary-copper and copper-vs-outline geometry that this
    // element model cannot express exactly yet (pad shapes are approximated by
    // their bounding box for the hole query, which can only OVER-report), so
    // claiming parity for them would be dishonest.
    if (board.defaults.min_via_diameter_nm > 0 ||
        board.defaults.min_through_hole_nm > 0 ||
        board.defaults.min_via_annular_nm > 0 ||
        board.defaults.min_hole_to_hole_nm > 0 ||
        board.defaults.min_hole_clearance_nm > 0) {
        struct Hole {
            Point pos{};
            Coord d = 0;
            NetId net = -1;
            bool is_via = false;
            Coord outer = 0;
            // Layers the barrel plates copper on. A via spans top..bottom; a
            // PTH pad reaches EVERY board layer. Layer ids are not contiguous
            // across board types, so 'every layer' is a flag, not a sentinel
            // span (kAllLayers == -1 would invert span_overlap).
            LayerId lo = 0;
            LayerId hi = 0;
            bool all_layers = false;
            // Laser-drilled HDI via (`(via micro ...)`). It is inert to the
            // through-hole drill floor, has its own `min_microvia_drill` floor,
            // and is exempt from hole-to-hole spacing against another microvia.
            bool is_micro = false;
            // The pad owning this hole (nullptr for a via), so the hole query
            // can skip the land that surrounds it.
            const Terminal* term = nullptr;
            std::string what;  // "via" | "pad U1.4"
        };
        std::vector<Hole> holes;
        holes.reserve(board.vias.size() + board.terminals.size() +
                      board.mechanical_pads.size());
        // The importer fans one physical PTH pad into one Terminal per copper
        // layer (`*.Cu` / thru_hole), so the SAME hole appears up to N times at
        // the same position. Without this dedupe every pad compared against
        // itself and reported "pad J7.2 and pad J7.2 holes -1.7000mm apart"
        // (measured: 24-54 self-pairs per pad on the dev board). Identity here
        // is (position, drill): two distinct holes cannot occupy one point.
        std::set<std::tuple<Coord, Coord, Coord>> seen_holes;
        const Coord tol = board.defaults.max_error_nm;
        auto short_by = [&](Coord actual, Coord floor) -> Coord {
            const Coord need = floor - tol;
            return need > actual ? need - actual : 0;
        };
        for (const auto& v : board.vias) {
            if (v.hole_d_nm <= 0) continue;
            Hole h;
            h.pos = v.pos;
            h.d = v.hole_d_nm;
            h.net = v.net;
            h.is_via = true;
            h.outer = v.outer_d_nm;
            h.is_micro = v.micro();
            h.lo = v.top_layer;
            h.hi = v.bottom_layer;
            h.what = "via";
            holes.push_back(std::move(h));
        }
        for (const auto& t : board.terminals) {
            if (t.hole_d_nm <= 0) continue;
            if (!seen_holes.emplace(t.pos.x, t.pos.y, t.hole_d_nm).second) continue;
            Hole h;
            h.pos = t.pos;
            h.d = t.hole_d_nm;
            h.net = t.net;
            h.all_layers = true;
            h.term = &t;
            h.what = "pad " + t.component + "." + t.pin;
            holes.push_back(std::move(h));
        }
        for (const auto& t : board.mechanical_pads) {
            if (t.hole_d_nm <= 0) continue;
            if (!seen_holes.emplace(t.pos.x, t.pos.y, t.hole_d_nm).second) continue;
            Hole h;
            h.pos = t.pos;
            h.d = t.hole_d_nm;
            h.net = -1;
            h.all_layers = true;
            h.term = &t;
            h.what = "pad " + t.component + "." + t.pin;
            holes.push_back(std::move(h));
        }

        // ---- min_via_diameter / min_through_hole_diameter / annular ----
        // Per-hole, independent of any neighbour.
        if (board.defaults.min_via_diameter_nm > 0) {
            for (const auto& h : holes) {
                if (!h.is_via) continue;
                // A microvia's diameter floor is project- and .kicad_dru-
                // dependent (measured: the same 0.20/0.10 microvia is clean
                // under devboard's and microarch's projects and a violation
                // under drone's and sdr's, and microarch only reaches 0.20
                // because its .kicad_dru relaxes the constraint). This
                // importer does not evaluate .kicad_dru, so charging the
                // through-via floor against inherited microvias would invent
                // violations on a board whose designer permitted the
                // geometry. Same reasoning as the annular floor.
                if (h.is_micro) continue;
                const Coord s = short_by(h.outer, board.defaults.min_via_diameter_nm);
                if (s <= 0) continue;
                emit("via_diameter", "min_via_diameter",
                     "via diameter " + mm3(nm_to_mm(h.outer)) +
                         "mm below board floor " +
                         mm3(nm_to_mm(board.defaults.min_via_diameter_nm)) +
                         "mm (short " + mm3(nm_to_mm(s)) + "mm)",
                     h.pos, 0, h.net);
            }
        }
        if (board.defaults.min_through_hole_nm > 0) {
            for (const auto& h : holes) {
                // A microvia is laser-drilled and is not governed by the
                // through-hole floor: measured with kicad-cli 9.0.7, a 0.10 mm
                // microvia drill passes a 0.50 mm min_through_hole_diameter.
                if (h.is_micro) continue;
                const Coord s = short_by(h.d, board.defaults.min_through_hole_nm);
                if (s <= 0) continue;
                emit("drill_out_of_range", "min_through_hole_diameter",
                     h.what + " hole " + mm3(nm_to_mm(h.d)) +
                         "mm below board floor " +
                         mm3(nm_to_mm(board.defaults.min_through_hole_nm)) +
                         "mm (short " + mm3(nm_to_mm(s)) + "mm)",
                     h.pos, 0, h.net);
            }
        }
        // ---- min_microvia_drill ----
        // The HDI counterpart of the through-hole floor, and the only HDI floor
        // that is unconditional (KiCad fires it regardless of any .kicad_dru).
        if (board.defaults.min_microvia_drill_nm > 0) {
            for (const auto& h : holes) {
                if (!h.is_micro) continue;
                const Coord s = short_by(h.d, board.defaults.min_microvia_drill_nm);
                if (s <= 0) continue;
                emit("microvia_drill_out_of_range", "min_microvia_drill",
                     h.what + " microvia hole " + mm3(nm_to_mm(h.d)) +
                         "mm below board floor " +
                         mm3(nm_to_mm(board.defaults.min_microvia_drill_nm)) +
                         "mm (short " + mm3(nm_to_mm(s)) + "mm)",
                     h.pos, 0, h.net);
            }
        }
        if (board.defaults.min_via_annular_nm > 0) {
            for (const auto& h : holes) {
                if (!h.is_via) continue;
                // An inherited MICROVIA is exempt from the board-wide annular
                // floor, for three measured reasons:
                //   * a laser microvia's ring is a different process number
                //     from a plated through-hole annulus -- microarch's own
                //     .kicad_dru says so in as many words and sets 0.05 mm;
                //   * the effective floor is therefore project- and .kicad_dru-
                //     dependent, and this importer does not evaluate .kicad_dru
                //     conditions (firing it produced 376 rows on microarch
                //     where kicad-cli 9.0.7 reports none);
                //   * the router never EMITS a microvia -- every via it
                //     constructs is a through-via -- so exempting them cannot
                //     hide a router-created defect. Through-vias, including
                //     inherited ones, are still charged below.
                if (h.is_micro) continue;
                if (h.outer <= h.d) {
                    emit("annular_width", "min_via_annular_width",
                         "via barrel " + mm3(nm_to_mm(h.outer)) +
                             "mm is not wider than its " + mm3(nm_to_mm(h.d)) +
                             "mm hole (no annular ring)",
                         h.pos, 0, h.net);
                    continue;
                }
                const Coord annular = (h.outer - h.d) / 2;
                const Coord s = short_by(annular, board.defaults.min_via_annular_nm);
                if (s <= 0) continue;
                emit("annular_width", "min_via_annular_width",
                     "annular ring " + mm3(nm_to_mm(annular)) +
                         "mm below board floor " +
                         mm3(nm_to_mm(board.defaults.min_via_annular_nm)) +
                         "mm (short " + mm3(nm_to_mm(s)) + "mm)",
                     h.pos, 0, h.net);
            }
        }

        // ---- min_hole_to_hole ----
        // Edge-to-edge gap between two drilled holes. Sweep on x so this stays
        // linear-ish on a 2,000-via board instead of a full n^2.
        if (board.defaults.min_hole_to_hole_nm > 0 && holes.size() > 1) {
            std::vector<int> order(holes.size());
            for (std::size_t i = 0; i < order.size(); ++i)
                order[i] = static_cast<int>(i);
            std::sort(order.begin(), order.end(), [&](int a, int b) {
                if (holes[a].pos.x != holes[b].pos.x) return holes[a].pos.x < holes[b].pos.x;
                return holes[a].pos.y < holes[b].pos.y;
            });
            Coord max_d = 0;
            for (const auto& h : holes) max_d = std::max(max_d, h.d);
            // Two holes can only be too close if their centres are within
            // (r_a + r_b + need); bound the reach with the largest radius and
            // the raw floor.
            const Coord reach =
                max_d + board.defaults.min_hole_to_hole_nm + 1;
            for (std::size_t oi = 0; oi < order.size(); ++oi) {
                const Hole& a = holes[order[oi]];
                for (std::size_t oj = oi + 1; oj < order.size(); ++oj) {
                    const Hole& b = holes[order[oj]];
                    // Microvia to microvia is exempt at ANY distance, including
                    // exactly coincident and across different nets: measured
                    // with kicad-cli 9.0.7, 0.25 mm apart (same span, different
                    // span, different nets) and fully stacked (same net,
                    // different nets) all report nothing. A microvia against a
                    // THROUGH via is NOT exempt, so the exemption needs both
                    // sides to be microvias.
                    if (a.is_micro && b.is_micro) continue;
                    const Coord dx = b.pos.x - a.pos.x;
                    if (dx > reach) break;
                    const Coord dy = b.pos.y - a.pos.y;
                    const Coord centre2 = dx * dx + dy * dy;
                    if (centre2 > reach * reach) continue;
                    const Coord centre = static_cast<Coord>(
                        std::sqrt(static_cast<long double>(centre2)));
                    const Coord gap = centre - (a.d + b.d) / 2;
                    const Coord s = short_by(gap, board.defaults.min_hole_to_hole_nm);
                    if (s <= 0) continue;
                    const Point mid{(a.pos.x + b.pos.x) / 2, (a.pos.y + b.pos.y) / 2};
                    emit("hole_to_hole", "min_hole_to_hole",
                         a.what + " and " + b.what + " holes " +
                             mm3(nm_to_mm(gap)) + "mm apart, below board floor " +
                             mm3(nm_to_mm(board.defaults.min_hole_to_hole_nm)) +
                             "mm (short " + mm3(nm_to_mm(s)) + "mm)",
                         mid, 0, a.net);
                }
            }
        }
        // ---- min_hole_clearance ----
        // Gap between a drilled hole's EDGE and foreign copper, measured with
        // kicad-cli 9.0.7 (bench/out/_rules2), which prints
        // "Hole clearance violation (board setup constraints hole clearance
        // 0.2500 mm; actual 0.2250 mm)":
        //   * a NETLESS pad is a participant -- netless-hole vs netless-pad and
        //     netted-hole vs netless-pad both report, so the query must not
        //     require a net on either side;
        //   * SAME-net copper is exempt (a 0.20 mm gap produced no row when the
        //     hole and the copper shared a net);
        //   * the tolerance is a FIXED 500 nm, NOT max_error: at a 0.30 floor
        //     0.2995 passes and 0.299 reports, and that boundary did not move
        //     when max_error went from 0.005 to 0.02.
        // Pours are skipped -- a fill is recomputed around committed copper
        // (PlaneZone::refill), so charging a hole against the fill snapshot
        // would report a state the re-pour removes.
        if (board.defaults.min_hole_clearance_nm > 0) {
            const Coord floor_nm = board.defaults.min_hole_clearance_nm;
            constexpr Coord kHoleClearTol = 500;  // KiCad's fixed tolerance
            const double need = static_cast<double>(floor_nm - kHoleClearTol);
            for (const auto& h : holes) {
                const double hole_r = static_cast<double>(h.d) / 2.0;
                // A pad's own land surrounds its hole, so it can never be the
                // foreign copper that hole violates. Terminals are fanned one
                // per copper layer, so identity is (component, pin, position),
                // not the Terminal pointer.
                auto is_own_pad = [&](const Element& e) {
                    if (h.term == nullptr || e.term == nullptr) return false;
                    return e.term->component == h.term->component &&
                           e.term->pin == h.term->pin &&
                           e.term->pos.x == h.term->pos.x &&
                           e.term->pos.y == h.term->pos.y;
                };
                auto reaches_hole = [&](const Element& e) {
                    if (h.all_layers) return true;
                    const LayerId lo = e.kind == Element::Kind::kVia ? e.lo : e.layer;
                    const LayerId hi = e.kind == Element::Kind::kVia ? e.hi : e.layer;
                    return conn::span_overlap(h.lo, h.hi, lo, hi);
                };
                const Coord reach = h.d / 2 + floor_nm + 1;
                const Rect probe =
                    Rect::from_points(Point{h.pos.x - reach, h.pos.y - reach},
                                     Point{h.pos.x + reach, h.pos.y + reach});
                for (int ei : index.query(probe)) {
                    const Element& e = elems[static_cast<std::size_t>(ei)];
                    if (e.kind == Element::Kind::kPlane) continue;  // derived fill
                    if (e.refill) continue;
                    if (h.net >= 0 && h.net == e.net) continue;  // same net: exempt
                    if (is_own_pad(e)) continue;
                    if (!reaches_hole(e)) continue;
                    double d = point_to_elem(e, h.pos) - hole_r;
                    if (d < 0.0) d = 0.0;
                    if (d + 1.0 >= need) continue;
                    const char* kind = e.kind == Element::Kind::kTrace ? "trace"
                                     : e.kind == Element::Kind::kVia   ? "via"
                                                                       : "pad";
                    const NetInfo* en = board.find_net(e.net);
                    emit("hole_clearance", "min_hole_clearance",
                         h.what + " hole is " + mm3(d / 1e6) + "mm from " + kind +
                             " copper [" + (en ? en->name : std::string("<no net>")) +
                             "], below board floor " + mm3(nm_to_mm(floor_nm)) + "mm",
                         h.pos, e.layer, h.net);
                    break;  // one report per hole keeps the count meaningful
                }
            }
        }
    }

    // ---- min_copper_edge_clearance ----
    // Imported into BoardDefaults and read by nobody, so `router verify` said
    // "PASS: connected, legal" on copper KiCad rejects with "Board edge
    // clearance violation (board setup constraints edge clearance 0.5000 mm;
    // actual 0.1000 mm)". Measured semantics, kicad-cli 9.0.7:
    //   * participants: tracks, vias and pads, INCLUDING netless pads;
    //   * reference surface: the Edge.Cuts CENTRELINE -- the 0.05 mm stroke is
    //     not subtracted (a trace 0.10 mm from the line reports actual 0.1000);
    //   * tolerance: EXACT. 0.4999 fails a 0.5000 floor and 0.5000 passes; the
    //     boundary did not move when max_error rose from 0.005 to 0.02.
    // Pour fills are skipped: KiCad reported nothing for a zone 1 mm inside the
    // border, and a fill is recomputed around the copper we commit anyway.
    if (board.defaults.min_copper_edge_clearance_nm > 0 && !board.outline.empty()) {
        const Coord floor_nm = board.defaults.min_copper_edge_clearance_nm;
        constexpr double kPi = padgeom_detail::kPi;
        // Flatten the declared Edge.Cuts records into polylines (nm). Arcs are
        // sampled through their own start/mid/end: a chord would sit inside the
        // real keepout at a rounded corner and under-report the gap.
        std::vector<std::vector<Point>> edge_polys;
        auto arc_points = [&](const OutlineRecord& r) {
            std::vector<Point> pts;
            pts.push_back(r.a);
            const double ax = static_cast<double>(r.a.x), ay = static_cast<double>(r.a.y);
            const double bx = static_cast<double>(r.mid.x), by = static_cast<double>(r.mid.y);
            const double cx = static_cast<double>(r.b.x), cy = static_cast<double>(r.b.y);
            const double det = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
            if (std::fabs(det) < 1e-9) {
                pts.push_back(r.b);
                return pts;
            }
            const double a2 = ax * ax + ay * ay, b2 = bx * bx + by * by,
                         c2 = cx * cx + cy * cy;
            const double ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / det;
            const double uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / det;
            const double rad = std::hypot(ax - ux, ay - uy);
            if (rad <= 0.0) {
                pts.push_back(r.b);
                return pts;
            }
            auto norm = [](double t) {
                while (t < 0.0) t += 2.0 * kPi;
                while (t >= 2.0 * kPi) t -= 2.0 * kPi;
                return t;
            };
            const double a0 = norm(std::atan2(ay - uy, ax - ux));
            const double am = norm(std::atan2(by - uy, bx - ux));
            const double a1 = norm(std::atan2(cy - uy, cx - ux));
            double sweep = norm(a1 - a0);
            if (norm(am - a0) > sweep) sweep -= 2.0 * kPi;
            const int steps =
                std::max(2, static_cast<int>(std::fabs(sweep) * rad / 25000.0));
            for (int i = 1; i <= steps; ++i) {
                const double t = a0 + sweep * (static_cast<double>(i) / steps);
                pts.push_back(Point{
                    static_cast<Coord>(std::llround(ux + rad * std::cos(t))),
                    static_cast<Coord>(std::llround(uy + rad * std::sin(t)))});
            }
            return pts;
        };
        for (const auto& r : board.outline) {
            switch (r.kind) {
                case OutlineRecord::kLine:
                    edge_polys.push_back({r.a, r.b});
                    break;
                case OutlineRecord::kRect: {
                    const Coord x1 = std::min(r.a.x, r.b.x), x2 = std::max(r.a.x, r.b.x);
                    const Coord y1 = std::min(r.a.y, r.b.y), y2 = std::max(r.a.y, r.b.y);
                    edge_polys.push_back(
                        {Point{x1, y1}, Point{x2, y1}, Point{x2, y2}, Point{x1, y2},
                         Point{x1, y1}});
                    break;
                }
                case OutlineRecord::kCircle: {
                    const int steps = 64;
                    std::vector<Point> ring;
                    ring.reserve(static_cast<std::size_t>(steps) + 1);
                    for (int i = 0; i <= steps; ++i) {
                        const double t = 2.0 * kPi * i / steps;
                        ring.push_back(Point{
                            static_cast<Coord>(std::llround(r.a.x + r.radius * std::cos(t))),
                            static_cast<Coord>(std::llround(r.a.y + r.radius * std::sin(t)))});
                    }
                    edge_polys.push_back(std::move(ring));
                    break;
                }
                case OutlineRecord::kArc:
                    edge_polys.push_back(arc_points(r));
                    break;
                case OutlineRecord::kPoly:
                    if (r.pts.size() >= 2) edge_polys.push_back(r.pts);
                    break;
            }
        }
        if (!edge_polys.empty()) {
            auto dist_to_edge = [&](double px, double py) {
                double best = 1e30;
                for (const auto& poly : edge_polys) {
                    if (poly.size() < 2) continue;
                    for (std::size_t i = 0; i + 1 < poly.size(); ++i)
                        best = std::min(best, padgeom_detail::point_seg_dist(
                                                  px, py,
                                                  static_cast<double>(poly[i].x),
                                                  static_cast<double>(poly[i].y),
                                                  static_cast<double>(poly[i + 1].x),
                                                  static_cast<double>(poly[i + 1].y)));
                }
                return best;
            };
            // Cheap reject. It must be a SEGMENT-to-box test, not vertex
            // containment: a trace running parallel to an edge sits within the
            // floor of that edge while both of the edge's endpoints are far
            // away, so a vertex test silently skipped every parallel segment
            // (measured: e2_trace_gap0499 reported nothing). Comparing each edge
            // segment's box, grown by the floor, against the copper's box is
            // conservative in the right direction -- it can only include more.
            auto far_from_edge = [&](const Rect& r) {
                const Rect grown = r.expanded(floor_nm + 1);
                for (const auto& poly : edge_polys) {
                    for (std::size_t i = 0; i + 1 < poly.size(); ++i) {
                        if (grown.intersects(
                                Rect::from_points(poly[i], poly[i + 1])))
                            return false;
                    }
                }
                return true;
            };
            for (const auto& t : board.traces) {
                if (far_from_edge(t.segment().bounds().expanded(t.width_nm / 2 + 1)))
                    continue;
                // Sample the centreline: the minimum of a segment against a
                // polygon is not always at an endpoint, and a 0.25 mm step
                // cannot skip a violation of a 0.1-0.5 mm floor.
                const double len = std::hypot(static_cast<double>(t.b.x - t.a.x),
                                              static_cast<double>(t.b.y - t.a.y));
                const int steps = std::max(1, static_cast<int>(len / 250000.0));
                double gap = 1e30;
                for (int i = 0; i <= steps; ++i) {
                    const double f = static_cast<double>(i) / steps;
                    gap = std::min(gap, dist_to_edge(
                                            static_cast<double>(t.a.x) + (t.b.x - t.a.x) * f,
                                            static_cast<double>(t.a.y) + (t.b.y - t.a.y) * f));
                }
                gap -= static_cast<double>(t.width_nm) / 2.0;
                if (gap + 1.0 >= static_cast<double>(floor_nm)) continue;
                const NetInfo* n = board.find_net(t.net);
                emit("copper_edge_clearance", "min_copper_edge_clearance",
                     "trace copper is " + mm3(std::max(0.0, gap) / 1e6) +
                         "mm from the board edge, below board floor " +
                         mm3(nm_to_mm(floor_nm)) + "mm (" +
                         (n ? n->name : std::string("<no net>")) + ")",
                     t.a, t.layer, t.net);
            }
            for (const auto& v : board.vias) {
                const double gap = dist_to_edge(static_cast<double>(v.pos.x),
                                                static_cast<double>(v.pos.y)) -
                                   static_cast<double>(v.outer_d_nm) / 2.0;
                if (gap + 1.0 >= static_cast<double>(floor_nm)) continue;
                const NetInfo* n = board.find_net(v.net);
                emit("copper_edge_clearance", "min_copper_edge_clearance",
                     "via copper is " + mm3(std::max(0.0, gap) / 1e6) +
                         "mm from the board edge, below board floor " +
                         mm3(nm_to_mm(floor_nm)) + "mm (" +
                         (n ? n->name : std::string("<no net>")) + ")",
                     v.pos, v.top_layer, v.net);
            }
            // Distance from a pad's COPPER (not its centre) to the edge. The
            // first version passed the pad centre as both endpoints of a
            // degenerate segment, which returns 0 by construction and made every
            // pad in the corner read "0.0000mm from the board edge" -- KiCad
            // reported nothing for that pad. pad_seg_dist folds the pad's own
            // corner radius, so the minimum over edge segments is the real gap.
            auto pad_edge_dist = [&](const Terminal& t) {
                double best = 1e30;
                for (const auto& poly : edge_polys) {
                    if (poly.size() < 2) continue;
                    for (std::size_t i = 0; i + 1 < poly.size(); ++i)
                        best = std::min(best, pad_seg_dist(
                                                  t, static_cast<double>(poly[i].x),
                                                  static_cast<double>(poly[i].y),
                                                  static_cast<double>(poly[i + 1].x),
                                                  static_cast<double>(poly[i + 1].y)));
                }
                return best;
            };
            auto check_pad = [&](const Terminal& t, bool netless) {
                if (far_from_edge(t.pad_rect())) return;
                const double d = pad_edge_dist(t);
                if (d + 1.0 >= static_cast<double>(floor_nm)) return;
                emit("copper_edge_clearance", "min_copper_edge_clearance",
                     "pad " + t.component + "." + t.pin + (netless ? " (no net)" : "") +
                         " copper is " + mm3(d / 1e6) +
                         "mm from the board edge, below board floor " +
                         mm3(nm_to_mm(floor_nm)) + "mm",
                     t.pos, t.layer, t.net);
            };
            for (const auto& t : board.terminals) check_pad(t, false);
            for (const auto& t : board.mechanical_pads) check_pad(t, true);
        }
    }

    out.legal = out.violations.empty();
    out.ok = out.connected && out.legal;
    clock_.phase("diffpairs");
    if (VerifyPhaseClock::enabled())
        std::fprintf(stderr,
                     "[verify]   island_block %9.1f ms (annotate %.1f, pairs %.1f)\n",
                     g_island_ns / 1e6, g_ann_ns / 1e6, g_pair_ns / 1e6);
    if (VerifyPhaseClock::enabled())
        std::fprintf(stderr,
                     "[verify]   gap calls %llu (plane-plane %llu) plane-plane %.1f ms\n",
                     (unsigned long long)g_pair_calls, (unsigned long long)g_pp_calls,
                     g_pp_ns / 1e6);
    return out;
}

}  // namespace copperline
