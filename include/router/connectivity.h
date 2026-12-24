// Copperline: shared connectivity primitives (D1).
//
// Single home for the copper-touch DSU machinery previously cloned in
// route_tree.cpp and verifier.cpp (~120 dup lines). Header-only so no
// build re-configure is needed.
//
// Design: fully parameterized on element accessors (functors), so both
// call sites keep their own element structs. The verifier stays
// STANDALONE: this header depends only on board.h/geometry.h (integer-nm
// primitives + plane polygon helpers) and never on engine state.
//
// Plane semantics (issue #16, preserved verbatim from both clones):
//   - plane+plane with the same island id unites by declared stitching,
//     unless same_island_unites=false (per-layer proof for via bundles).
//   - different-island planes unite only through visible same-layer
//     geometric bridging (vertex containment or edge crossing).
//   - copper+plane touches when the copper hits the plane polygon on an
//     overlapping layer (trace -> seg test, else rect test).
//   - plain copper touches on overlapping layers: trace/trace -> segment
//     intersection, trace/other -> segment-rect, else rect overlap.
#pragma once

#include <numeric>
#include <vector>

#include "router/board.h"

namespace copperline {
namespace conn {

// Disjoint-set union for same-net connectivity. Deterministic: union by
// attachment order only (no ranks keyed on data), path compression.
class DSU {
  public:
    explicit DSU(int n) : p_(static_cast<std::size_t>(n)) {
        std::iota(p_.begin(), p_.end(), 0);
    }
    // Const find: path compression mutates only the cache (mutable), so
    // cached per-layer partitions (S5) can be shared read-only.
    int find(int x) const {
        int& slot = p_[static_cast<std::size_t>(x)];
        return slot == x ? x : slot = find(slot);
    }
    void unite(int a, int b) { p_[static_cast<std::size_t>(find(a))] = find(b); }

  private:
    mutable std::vector<int> p_;
};

// Layer-span overlap for via spans vs single layers.
inline bool span_overlap(LayerId a_lo, LayerId a_hi, LayerId b_lo, LayerId b_hi) {
    return a_lo <= b_hi && b_lo <= a_hi;
}

// Generic copper-touch predicate. Element access is entirely through the
// functor parameters, so route_tree's Elem and the verifier's Element (or
// any future store) share one exact implementation.
//
// Functor contracts:
//   is_plane(const E&) -> bool, is_trace(const E&) -> bool
//   lo_of/hi_of(const E&) -> LayerId (via span; single layer returns layer)
//   layer_of(const E&) -> LayerId (single-layer elements)
//   rect_of(const E&) -> const Rect& (pad/via disc/plane bbox)
//   seg_of(const E&) -> const Segment& (traces)
//   island_of(const E&) -> int (planes)
//   poly_of(const E&) -> const std::vector<Point>* (planes, board-owned)
//
// `idx_of` is optional (defaults to nullptr for every element). It returns the
// plane's edge grid, which turns the two plane-vs-copper hit tests below from
// "walk all of the pour's vertices" into "walk the few edges near the query".
// That matters because a real pour snakes around every pad: on drone-arm main
// /GND has 213 terminals against a 277-island pour set whose largest island is
// 17,355 vertices, so `collect_net_copper` re-paired 213 pads x 277 islands
// through the linear predicate and cost 780 ms per rebuild -- 125 s of a 300 s
// budget inside `regenerate_net`, which runs once per affected net per epoch.
// Passing the grid here is sound because `plane_index_rect_hits` and
// `plane_index_seg_hits` are exact twins of the linear forms (same answer, same
// boundary convention), not approximations.
template <typename E, typename IsPlaneFn, typename IsTraceFn, typename LoFn,
          typename HiFn, typename LayerFn, typename RectFn, typename SegFn,
          typename IslandFn, typename PolyFn, typename IdxFn, typename WidthFn>
bool copper_touch_generic(const E& a, const E& b, IsPlaneFn is_plane,
                          IsTraceFn is_trace, LoFn lo_of, HiFn hi_of,
                          LayerFn layer_of, RectFn rect_of, SegFn seg_of,
                          IslandFn island_of, PolyFn poly_of, IdxFn idx_of,
                          WidthFn width_of,
                          bool same_island_unites = true) {
    (void)layer_of;  // spans (lo/hi) carry single-layer identity; kept for
                     // accessor symmetry across element stores.
    const bool a_plane = is_plane(a);
    const bool b_plane = is_plane(b);
    if (a_plane && b_plane) {
        if (same_island_unites && island_of(a) == island_of(b)) return true;
        LayerId a_lo = lo_of(a), a_hi = hi_of(a);
        LayerId b_lo = lo_of(b), b_hi = hi_of(b);
        if (!span_overlap(a_lo, a_hi, b_lo, b_hi)) return false;
        const std::vector<Point>* pa = poly_of(a);
        const std::vector<Point>* pb = poly_of(b);
        if (!pa || !pb) return false;
        // EXACT bbox gate before the O(n*m) edge pairing below.
        //
        // Pour islands are correct-by-default spatially disjoint, and this loop
        // is the dominant cost of connectivity on a poured board: it was
        // measured at 234 s for /GND alone on drone-arm main (19 tasks, 277 GND
        // islands), because every island pair with an overlapping layer span
        // walked all |pa| x |pb| edge pairs even when the islands are centimetres
        // apart. Disjoint rects cannot contain or cross each other, so returning
        // false is exact, not a heuristic. The rect accessor already returns the
        // plane's cached bounds for plane elements.
        if (!rect_of(a).intersects(rect_of(b))) return false;
        // Both loops below are exact, and both are served by the plane edge grid
        // when the caller supplies it (`idx_of`). This is the other half of the
        // connectivity cost: the bbox gate above cannot fire between a
        // board-covering pour and a small island sitting inside it, so the
        // biggest /GND island (17,355 vertices) used to be walked against every
        // other island's vertices -- 17,355 x 16,801 containment calls plus the
        // same number of edge-pair intersections, for ONE pair. Indexed forms
        // answer the identical question in O(edges near the query).
        const PlaneIndex* pidx_a = idx_of(a);
        const PlaneIndex* pidx_b = idx_of(b);
        auto contains_in = [](const PlaneIndex* idx, const std::vector<Point>& poly,
                              Point p) {
            return idx != nullptr ? plane_index_contains(*idx, poly, p)
                                  : plane_poly_contains(poly, p);
        };
        for (const auto& p : *pa) {
            if (contains_in(pidx_b, *pb, p)) return true;
        }
        for (const auto& p : *pb) {
            if (contains_in(pidx_a, *pa, p)) return true;
        }
        // Edge crossings: probe with whichever polygon is cheaper and let the
        // other one's grid answer. `plane_index_seg_hits` is an exact twin of
        // the linear hit test, so a crossing verdict is unchanged; and its
        // endpoint-containment short-circuit can only agree, because a crossing
        // edge with an endpoint inside the other polygon has already returned
        // true from the loops above.
        const std::vector<Point>& probe = (pa->size() <= pb->size()) ? *pa : *pb;
        const std::vector<Point>& target = (pa->size() <= pb->size()) ? *pb : *pa;
        const PlaneIndex* target_idx = (pa->size() <= pb->size()) ? pidx_b : pidx_a;
        const std::size_t n = probe.size();
        if (target_idx != nullptr) {
            for (std::size_t i = 0; i < n; ++i)
                if (plane_index_seg_hits(*target_idx, target,
                                         {probe[i], probe[(i + 1) % n]}))
                    return true;
            return false;
        }
        const std::size_t m = target.size();
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = 0; j < m; ++j) {
                if (seg_intersects_seg({probe[i], probe[(i + 1) % n]},
                                       {target[j], target[(j + 1) % m]}))
                    return true;
            }
        }
        return false;
    }
    if (a_plane || b_plane) {
        const E& pl = a_plane ? a : b;
        const E& other = a_plane ? b : a;
        if (!span_overlap(lo_of(pl), hi_of(pl), lo_of(other), hi_of(other)))
            return false;
        const std::vector<Point>* poly = poly_of(pl);
        if (!poly) return false;
        // The plane's own cached bounds are an exact prefilter for both hit
        // forms: a trace or pad outside the pour's box cannot touch it. Without
        // this the predicates walk all 17k vertices of the largest island on
        // every query, which is what made connectivity checks the top cost.
        const Rect& plane_box = rect_of(pl);
        const PlaneIndex* pidx = idx_of(pl);
        if (is_trace(other)) {
            // Issue #54 follow-up: a trace is copper of its full width, so a
            // wide track whose CENTRELINE sits outside the pour can still have
            // its copper overlapping it. Measuring the centreline alone calls
            // that disconnected, and on esc-power a single 4 mm-wide bridging
            // segment (net 4 M1_SNA, `(width 4)` at y=34.2) spans R1A.1 to the
            // Q1AL power-tab and is exactly that shape -- KiCad reports the net
            // connected, a centreline test reports two islands. Compare the
            // squared centreline-to-polygon distance against the half width
            // instead; a zero-width or widthless element degenerates to the old
            // hit test, because need == 0 means "touching or inside".
            // The cheap hit test answers the common case (centreline inside or
            // crossing the pour), so keep it first and only pay for a distance
            // query when it fails. Cost order matters here: this predicate runs
            // per pair during island decomposition.
            if (seg_of(other).bounds().intersects(plane_box)) {
                const bool touches = pidx != nullptr
                                         ? plane_index_seg_hits(*pidx, *poly, seg_of(other))
                                         : plane_seg_hits_poly(seg_of(other), *poly);
                if (touches) return true;
            }
            const Coord w = width_of(other);
            const Coord half = w > 0 ? w / 2 : 0;
            if (half <= 0) return false;
            // The segment's copper box, not just its centreline box, is the
            // exact prefilter: copper outside the pour's box cannot touch it.
            if (!seg_of(other).bounds().expanded(half).intersects(plane_box))
                return false;
            const __int128 d2 = pidx != nullptr
                                    ? plane_index_seg_dist2(*pidx, *poly, seg_of(other))
                                    : plane_seg_poly_dist2(seg_of(other), *poly, &plane_box);
            return d2 <= (__int128)half * half;
        }
        if (!rect_of(other).intersects(plane_box)) return false;
        if (pidx != nullptr) return plane_index_rect_hits(*pidx, *poly, rect_of(other));
        return plane_rect_hits_poly(rect_of(other), *poly, &plane_box);
    }
    if (!span_overlap(lo_of(a), hi_of(a), lo_of(b), hi_of(b))) return false;
    const bool a_trace = is_trace(a);
    const bool b_trace = is_trace(b);
    // Issue #54: copper touches on EDGE distance, not centrelines. The
    // callers' `rect_of` for a trace is its inflated copper box (bounds
    // expanded by half the width, see the router's own element stores), so
    // testing the segment against the other trace's rect -- rather than
    // centreline against centreline -- is what makes two parallel tracks whose
    // copper overlaps one island. A centreline test calls a 0.25 mm track pair
    // 0.06 mm apart "separate" even though their copper overlaps by 0.19 mm,
    // and a repair pass then aims at copper that is already joined.
    if (a_trace && b_trace) {
        const Coord wa = width_of(a);
        const Coord wb = width_of(b);
        if (wa >= 0 && wb >= 0) {
            // Edge distance: copper touches when the centrelines are closer
            // than the sum of the half-widths. `reach` IS that sum, so the
            // test is d <= reach (squared to avoid the sqrt), NOT d <= reach/2.
            //
            // This used to read `4 * d2 < reach * reach`, which is d < reach/2
            // -- exactly half the true reach. It made copper that visibly
            // overlap count as separate, and disagreed with the reporting layer
            // by a factor of two: `elem_gap_mm` (verifier.cpp) reports
            // gap = d - (wa+wb)/2, so it calls a pair joined whenever d <= reach.
            // Probe, two 0.20mm traces, centreline separation:
            //   0.05 TOUCH/gap -0.150 | 0.09 TOUCH/-0.110
            //   0.11 separate/-0.090  | 0.15 separate/-0.050  <-- DISAGREED
            // At 0.11mm the two 0.20mm tracks overlap by 0.09mm of copper while
            // the verifier reported two islands -- the exact phantom "two-island
            // join" shape of issue #59, fabricated by this line.
            //
            // `<=` rather than `<` so a pair touching edge-to-edge (d == reach)
            // unites, matching elem_gap_mm's clamp of 0 at that same distance.
            const Coord reach = (wa + wb) / 2;
            if (seg_intersects_seg(seg_of(a), seg_of(b))) return true;
            return (__int128)seg_seg_dist2(seg_of(a), seg_of(b)) <=
                   (__int128)reach * reach;
        }
        return seg_intersects_seg(seg_of(a), seg_of(b));
    }
    // Same edge-distance rule for a trace against anything else. A wide track's
    // copper reaches half its width either side of the centreline, so a
    // centreline lying just outside a pad's box can still overlap it. Measured
    // on esc-power: the 4 mm bridging segment on net 4 (M1_SNA) runs at y=34.2
    // while R1A.1 spans y 34.5..36.3, so the centreline misses the pad by
    // 0.30 mm -- but the copper covers it by 1.70 mm. KiCad reports the net
    // connected; a centreline test reported two islands and called it open.
    // The cheap hit test stays first (it answers the common case); the distance
    // path is only reached when the centreline misses.
    auto trace_reaches_rect = [&](const Segment& s, Coord w, const Rect& r) {
        if (seg_intersects_rect(s, r)) return true;
        const Coord half = w > 0 ? w / 2 : 0;
        if (half <= 0) return false;
        if (!s.bounds().expanded(half).intersects(r)) return false;
        return (__int128)seg_rect_dist2(s, r) <= (__int128)half * half;
    };
    if (a_trace) return trace_reaches_rect(seg_of(a), width_of(a), rect_of(b));
    if (b_trace) return trace_reaches_rect(seg_of(b), width_of(b), rect_of(a));
    return rect_of(a).intersects(rect_of(b));
}

// Plain-data convenience form (no functors): pass resolved spans/flags.
inline bool copper_touch_resolved(bool a_plane, bool b_plane, bool a_trace,
                                  bool b_trace, LayerId a_lo, LayerId a_hi,
                                  LayerId b_lo, LayerId b_hi,
                                  const Rect& a_rect, const Rect& b_rect,
                                  const Segment& a_seg, const Segment& b_seg,
                                  int a_island, int b_island,
                                  const std::vector<Point>* a_poly,
                                  const std::vector<Point>* b_poly,
                                  Coord a_width = -1, Coord b_width = -1,
                                  bool same_island_unites = true) {
    struct View {
        bool plane, trace;
        LayerId lo, hi, layer;
        const Rect* rect;
        const Segment* seg;
        int island;
        const std::vector<Point>* poly;
        Coord width;
    };
    View va{a_plane, a_trace, a_lo, a_hi, a_lo, &a_rect, &a_seg, a_island, a_poly,
             a_width};
    View vb{b_plane, b_trace, b_lo, b_hi, b_lo, &b_rect, &b_seg, b_island, b_poly,
             b_width};
    auto is_plane = [](const View& e) { return e.plane; };
    auto is_trace = [](const View& e) { return e.trace; };
    auto lo_of = [](const View& e) { return e.lo; };
    auto hi_of = [](const View& e) { return e.hi; };
    auto layer_of = [](const View& e) { return e.layer; };
    auto rect_of = [](const View& e) -> const Rect& { return *e.rect; };
    auto seg_of = [](const View& e) -> const Segment& { return *e.seg; };
    auto island_of = [](const View& e) { return e.island; };
    auto poly_of = [](const View& e) { return e.poly; };
    auto no_idx = [](const View&) -> const PlaneIndex* { return nullptr; };
    auto width_of = [](const View& e) { return e.width; };
    return copper_touch_generic(va, vb, is_plane, is_trace, lo_of, hi_of,
                                layer_of, rect_of, seg_of, island_of, poly_of,
                                no_idx, width_of, same_island_unites);
}

}  // namespace conn
}  // namespace copperline
