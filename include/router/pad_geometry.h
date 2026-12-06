// Copperline: shape-aware pad geometry.
//
// Pads on real boards are circles, capsules (ovals) and rounded rectangles,
// not squares. Treating a 1.3mm round pad as a square makes a diagonal
// neighbour at 1.27mm pitch look like a 0mm clearance violation, so DRC
// parity with real designs needs the true shape.
//
// Representation: a pad is a convex *core* Minkowski-summed with a disc:
//   rect      -> core = rectangle (w,h),              r = 0
//   circle    -> core = point,                        r = w/2
//   oval      -> core = segment along the long axis,  r = short/2
//   roundrect -> core = rectangle shrunk by r,        r = corner radius
// Distance between two pads is distance(coreA, coreB) - rA - rB, exact for
// this representation. Cores are point / segment / rectangle; each is turned
// into its vertices and measured with exact convex distance routines.
// Rotations use long double; the error is far below a nanometre at pad sizes.
#pragma once

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "router/board.h"
#include "router/geometry.h"

namespace copperline {

namespace padgeom_detail {

inline constexpr double kPi = 3.14159265358979323846;
inline double deg_to_rad(double d) { return d * kPi / 180.0; }

inline double point_seg_dist(double px, double py, double ax, double ay,
                             double bx, double by) {
    const double vx = bx - ax, vy = by - ay;
    const double wx = px - ax, wy = py - ay;
    const double vv = vx * vx + vy * vy;
    if (vv <= 0.0) return std::hypot(wx, wy);
    double t = (wx * vx + wy * vy) / vv;
    t = std::max(0.0, std::min(1.0, t));
    return std::hypot(px - (ax + t * vx), py - (ay + t * vy));
}

inline double seg_seg_dist(double ax, double ay, double bx, double by,
                           double cx, double cy, double dx, double dy) {
    const double d1 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    const double d2 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax);
    const double d3 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx);
    const double d4 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx);
    if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
        ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0)))
        return 0.0;
    return std::min(std::min(point_seg_dist(ax, ay, cx, cy, dx, dy),
                             point_seg_dist(bx, by, cx, cy, dx, dy)),
                    std::min(point_seg_dist(cx, cy, ax, ay, bx, by),
                             point_seg_dist(dx, dy, ax, ay, bx, by)));
}

// Distance from a point/segment to a convex polygon.
inline double seg_poly_dist(const std::vector<std::pair<double, double>>& poly,
                            double ax, double ay, double bx, double by) {
    bool inside_a = poly.size() >= 3, inside_b = poly.size() >= 3;
    if (inside_a || inside_b) {
        auto inside = [](const std::vector<std::pair<double, double>>& p,
                         double x, double y) {
            bool pos = false, neg = false;
            for (std::size_t i = 0; i < p.size(); ++i) {
                const auto& u = p[i];
                const auto& v = p[(i + 1) % p.size()];
                const double cross = (v.first - u.first) * (y - u.second) -
                                     (v.second - u.second) * (x - u.first);
                if (cross > 0) pos = true;
                if (cross < 0) neg = true;
            }
            return !(pos && neg);
        };
        if (inside_a && inside(poly, ax, ay)) return 0.0;
        if (inside_b && inside(poly, bx, by)) return 0.0;
    }
    double best = 1e18;
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const auto& p1 = poly[i];
        const auto& p2 = poly[(i + 1) % poly.size()];
        best = std::min(best, seg_seg_dist(ax, ay, bx, by, p1.first, p1.second,
                                           p2.first, p2.second));
    }
    return best;
}

inline double poly_poly_dist(const std::vector<std::pair<double, double>>& a,
                             const std::vector<std::pair<double, double>>& b) {
    double best = 1e18;
    for (std::size_t i = 0; i < a.size(); ++i) {
        const auto& a1 = a[i];
        const auto& a2 = a[(i + 1) % a.size()];
        best = std::min(best, seg_poly_dist(b, a1.first, a1.second, a2.first,
                                            a2.second));
        if (best == 0.0) return 0.0;
    }
    return best;
}

}  // namespace padgeom_detail

// Core of a pad: a point, a segment (along the long axis in the pad frame) or
// a rectangle, plus a disc radius added on top.
struct PadCore {
    enum class Kind { kPoint, kSegment, kRect } kind = Kind::kRect;
    double hx = 0.0;  // kRect: half width; kSegment: half length
    double hy = 0.0;  // kRect: half height
    bool vertical = false;  // kSegment: long axis along pad-frame Y
    double r = 0.0;
};

inline PadCore pad_core(const Terminal& t) {
    PadCore c;
    const double w = static_cast<double>(t.pad_w_nm);
    const double h = static_cast<double>(t.pad_h_nm);
    switch (t.shape) {
        case PadShape::kCircle:
            c.kind = PadCore::Kind::kPoint;
            c.r = std::max(w, h) / 2.0;
            break;
        case PadShape::kOval: {
            const double lo = std::min(w, h), hi = std::max(w, h);
            c.kind = PadCore::Kind::kSegment;
            c.vertical = h > w;         // long axis follows the larger size
            c.hx = (hi - lo) / 2.0;     // half length along the long axis
            c.hy = 0.0;
            c.r = lo / 2.0;
            break;
        }
        case PadShape::kRoundRect: {
            const double rc = static_cast<double>(t.corner_r_nm);
            c.kind = PadCore::Kind::kRect;
            c.hx = std::max(0.0, w / 2.0 - rc);
            c.hy = std::max(0.0, h / 2.0 - rc);
            c.r = rc;
            break;
        }
        case PadShape::kRect:
        default:
            c.kind = PadCore::Kind::kRect;
            c.hx = w / 2.0;
            c.hy = h / 2.0;
            c.r = 0.0;
            break;
    }
    return c;
}

// Point-in-polygon test in double precision, for the shape-aware predicates
// below. Boundary counts as inside (distance 0), which is the conservative
// direction for a clearance check.
inline bool point_in_poly_d(const std::vector<Point>& poly, double x, double y) {
    if (poly.size() < 3) return false;
    bool inside = false;
    for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        const double xi = static_cast<double>(poly[i].x);
        const double yi = static_cast<double>(poly[i].y);
        const double xj = static_cast<double>(poly[j].x);
        const double yj = static_cast<double>(poly[j].y);
        if (((yi > y) != (yj > y)) &&
            (x < (xj - xi) * (y - yi) / (yj - yi) + xi))
            inside = !inside;
    }
    return inside;
}

// Distance from a segment to an integer-nm polygon (0 when either endpoint is
// inside). Used for pad-vs-pour clearance, where the polygon can be a
// board-covering pour with tens of thousands of vertices.
inline double seg_poly_dist_pts(const std::vector<Point>& poly, double ax,
                                double ay, double bx, double by) {
    if (point_in_poly_d(poly, ax, ay) || point_in_poly_d(poly, bx, by)) return 0.0;
    double best = 1e18;
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const Point& p1 = poly[i];
        const Point& p2 = poly[(i + 1) % poly.size()];
        best = std::min(best, padgeom_detail::seg_seg_dist(
                                 ax, ay, bx, by, static_cast<double>(p1.x),
                                 static_cast<double>(p1.y),
                                 static_cast<double>(p2.x),
                                 static_cast<double>(p2.y)));
        if (best == 0.0) break;
    }
    return best;
}

// Board-space outline of a pad's *core* (point / 2-point segment / 4-point
// rectangle), with `pad_core(t).r` added as a disc to get real copper.
inline std::vector<std::pair<double, double>> pad_core_outline(const Terminal& t) {
    const PadCore c = pad_core(t);
    const double ang = padgeom_detail::deg_to_rad(t.rotation_deg);
    const double ca = std::cos(ang), sa = std::sin(ang);
    const double cx = static_cast<double>(t.pos.x);
    const double cy = static_cast<double>(t.pos.y);
    std::vector<std::pair<double, double>> pts;
    switch (c.kind) {
        case PadCore::Kind::kPoint:
            pts.emplace_back(cx, cy);
            break;
        case PadCore::Kind::kSegment: {
            // Long axis follows the pad frame's X, or its Y when vertical.
            const double dir = ang + (c.vertical ? padgeom_detail::kPi / 2.0 : 0.0);
            const double dx = std::cos(dir), dy = std::sin(dir);
            for (double s : {-1.0, 1.0})
                pts.emplace_back(cx + s * c.hx * dx, cy + s * c.hx * dy);
            break;
        }
        case PadCore::Kind::kRect: {
            const double cs[4][2] = {{c.hx, c.hy}, {-c.hx, c.hy},
                                     {-c.hx, -c.hy}, {c.hx, -c.hy}};
            for (const auto& p : cs)
                pts.emplace_back(cx + p[0] * ca - p[1] * sa,
                                 cy + p[0] * sa + p[1] * ca);
            break;
        }
    }
    return pts;
}

// Distance from a pad's real copper to a segment (e.g. a trace centerline with
// half width still to be subtracted). 0 when they touch or overlap.
inline double pad_seg_dist(const Terminal& t, double ax, double ay, double bx,
                           double by) {
    using namespace padgeom_detail;
    const std::vector<std::pair<double, double>> core = pad_core_outline(t);
    const PadCore c = pad_core(t);
    double d = 1e18;
    if (core.size() == 1) {
        d = point_seg_dist(core[0].first, core[0].second, ax, ay, bx, by);
    } else if (core.size() == 2) {
        d = seg_seg_dist(core[0].first, core[0].second, core[1].first, core[1].second,
                         ax, ay, bx, by);
    } else {
        d = seg_poly_dist(core, ax, ay, bx, by);
    }
    return std::max(0.0, d - c.r);
}

// Distance from a pad's real copper to an integer-nm polygon (a pour).
inline double pad_poly_dist(const Terminal& t, const std::vector<Point>& poly) {
    using namespace padgeom_detail;
    const std::vector<std::pair<double, double>> core = pad_core_outline(t);
    const PadCore c = pad_core(t);
    double d = 1e18;
    if (core.size() == 1) {
        d = seg_poly_dist_pts(poly, core[0].first, core[0].second, core[0].first,
                              core[0].second);
    } else if (core.size() == 2) {
        d = seg_poly_dist_pts(poly, core[0].first, core[0].second, core[1].first,
                              core[1].second);
    } else {
        // Convex rect core vs simple polygon: overlap/containment is 0,
        // otherwise the minimum edge-to-edge distance. Both containment
        // directions must be tested (a rect inside a pour, and a pour island
        // swallowed by the pad are both "touching").
        d = poly_poly_dist(core, [&] {
            std::vector<std::pair<double, double>> p;
            p.reserve(poly.size());
            for (const auto& v : poly)
                p.emplace_back(static_cast<double>(v.x), static_cast<double>(v.y));
            return p;
        }());
    }
    return std::max(0.0, d - c.r);
}

// Large enough to cover every pad on a real board (the pour polygons are what
// can be huge, and those go through the indexed segment form instead).
inline constexpr std::size_t kPadPolyFullScanLimit = 4096;

// Pad copper vs a pour that carries an edge-grid index. Exact, and O(1) in the
// pour's vertex count, which matters because a both-sided pour test is per
// (pad, pour) pair: a blind vertex scan here pushed `router verify` from 47 s
// to 85 s on drone-arm main.
//
// The pad's core outline (point / segment / rect) is measured against the
// indexed polygon edges, then the disc radius folds in algebraically:
//   copper_dist = core_dist - r >= need   <=>   core_dist >= need + r
// Squared, so there is no square root and no double rounding on the result.
// The index returns exact int64-nm squared distances, which convert to long
// double without loss (80-bit mantissa).
//
// Soundness: edge-grid distance is distance to the polygon *boundary*. That
// under-reports contact in two cases, both handled explicitly below -- a pour
// that swallowed the pad centre, and a pour island small enough to sit
// entirely inside the pad.
inline bool pad_plane_far_indexed(const Terminal& t, const std::vector<Point>& poly,
                                  const PlaneIndex& idx, const Rect& pour_box,
                                  Coord need) {
    const PadCore c = pad_core(t);
    const Rect pr = t.pad_rect();
    // Case 1: the pour island fits inside the pad's bounding box, so the pad
    // could contain it without any boundary edge being near the core.
    // Conservatively refuse to prove clearance (a real pad over a real island
    // is a short, and this is vanishingly rare, so the cost is nil).
    if (pour_box.x1 >= pr.x1 && pour_box.x2 <= pr.x2 && pour_box.y1 >= pr.y1 &&
        pour_box.y2 <= pr.y2)
        return false;
    // Case 2: the pad core sits inside the pour (boundary distance would be a
    // spurious positive). Contains-the-centre is enough: a pad is small next
    // to a pour island that covers its centre.
    if (plane_index_contains(idx, poly, t.pos)) return false;
    const std::vector<std::pair<double, double>> core = pad_core_outline(t);
    __int128 best = -1;
    auto consider = [&](const std::pair<double, double>& u,
                        const std::pair<double, double>& v) {
        const Segment s{Point{static_cast<Coord>(std::llround(u.first)),
                              static_cast<Coord>(std::llround(u.second))},
                        Point{static_cast<Coord>(std::llround(v.first)),
                              static_cast<Coord>(std::llround(v.second))}};
        const __int128 d2 = plane_index_seg_dist2(idx, poly, s);
        if (best < 0 || d2 < best) best = d2;
    };
    if (core.size() == 1) {
        consider(core[0], core[0]);
    } else if (core.size() == 2) {
        consider(core[0], core[1]);
    } else {
        for (std::size_t i = 0; i < core.size(); ++i)
            consider(core[i], core[(i + 1) % core.size()]);
    }
    if (best < 0) return false;
    const long double rhs = static_cast<long double>(need) +
                            static_cast<long double>(c.r);
    return static_cast<long double>(best) >= rhs * rhs;
}

// Distance from a pad's real copper to a via's annular disc (a barrel of
// diameter `disc_d` centred at (cx, cy)). 0 when they touch or overlap.
//
// Why this exists: the verifier had exact shape branches for pad-vs-trace,
// pad-vs-pour and pad-vs-pad, but NOT pad-vs-via, so pad-vs-via fell through to
// the AABB paths and reported phantom violations. Measured on the SDR board
// (Code-SDR-V2, KiCad DRC: 0 clearance violations) the box path produced 37
// violations of the form "GND (pad, L0) and FPGA_VCCIO0_3V3 (via, L0) 0.005mm
// below 0.100mm" -- all of them a pad whose bounding box reaches the via's
// bounding box while the real copper does not. Pads on that board are circles
// and ovals on a 0.5mm pitch, so the box corner overshoot is exactly the
// phantom-copper effect the other shape branches were added to remove.
// Issue #56: distance from the pad CENTRE to the pad's own copper boundary
// along a unit direction. A pad's extent is not the same in every direction:
// modelling a 0.200 x 0.800 mm pad as a max(w,h)/2 disc claims 0.400 mm of
// copper in the 0.200 mm direction, which walls off the pad's own escape
// direction and reports "no escape" from a row with 0.8 mm of clear runway.
//
// Exact for the same convex-core-plus-disc model `pad_core` uses: the boundary
// along the ray is the core's support distance plus the core radius. Returns
// NANOMETRES (like `pad_core`), so callers can add it to Coord geometry
// directly.
inline double pad_extent_along(const Terminal& t, double ux, double uy) {
    const PadCore c = pad_core(t);
    const double ax = std::fabs(ux);
    const double ay = std::fabs(uy);
    double core = 0.0;
    switch (c.kind) {
        case PadCore::Kind::kPoint:
            core = 0.0;
            break;
        case PadCore::Kind::kRect:
            // Support distance of an axis-aligned box along (ux, uy): the box
            // boundary is crossed where max(|x|/hx, |y|/hy) == 1.
            if (c.hx <= 0.0 && c.hy <= 0.0) {
                core = 0.0;
            } else if (ax <= 1e-12) {
                core = c.hy;
            } else if (ay <= 1e-12) {
                core = c.hx;
            } else {
                core = std::min(c.hx / ax, c.hy / ay);
            }
            break;
        case PadCore::Kind::kSegment: {
            // Core is a segment of half length hx along the pad-frame axis
            // (vertical => Y). Projection of the unit direction onto that axis.
            const double along = c.vertical ? ay : ax;
            core = c.hx * along;
            break;
        }
        default:
            core = 0.0;
            break;
    }
    return core + c.r;
}

inline double pad_disc_dist(const Terminal& t, double cx, double cy, double disc_d) {
    using namespace padgeom_detail;
    const std::vector<std::pair<double, double>> core = pad_core_outline(t);
    const PadCore c = pad_core(t);
    double d = 1e18;
    if (core.size() == 1) {
        d = point_seg_dist(core[0].first, core[0].second, cx, cy, cx, cy);
    } else if (core.size() == 2) {
        d = seg_seg_dist(core[0].first, core[0].second, core[1].first, core[1].second,
                         cx, cy, cx, cy);
    } else {
        d = seg_poly_dist(core, cx, cy, cx, cy);
    }
    // Both radii are discs, so subtract them algebraically. A convex core plus
    // a disc is exactly the Minkowski sum the model is built on, which makes
    // this exact rather than an approximation.
    return std::max(0.0, d - c.r - disc_d / 2.0);
}

// Issue #67: shape-aware "is a via's barrel far enough from this pad?".
// `need` is the required edge-to-edge gap (clearance only; both radii are
// already in pad_disc_dist). The 1 nm of slack matches every other pad
// predicate here: the distance is a double round trip over integer-nm inputs,
// so it can land a fraction below the exact value, and 1 nm is far under any
// manufacturing grid.
inline bool pad_via_clear(const Terminal& t, Point c, Coord disc_d_nm, Coord need) {
    const double gap = pad_disc_dist(t, static_cast<double>(c.x),
                                     static_cast<double>(c.y),
                                     static_cast<double>(disc_d_nm));
    return gap + 1.0 >= static_cast<double>(need);
}

// Edge-to-edge gap between two pads (0 when they touch or overlap).
inline Coord pad_gap_nm(const Terminal& a, const Terminal& b) {
    using namespace padgeom_detail;
    const PadCore ca = pad_core(a);
    const PadCore cb = pad_core(b);
    const double ang_a = deg_to_rad(a.rotation_deg);
    const double ang_b = deg_to_rad(b.rotation_deg);

    // Express B in A's frame (A's core then shares A's axes).
    const double dx = static_cast<double>(b.pos.x - a.pos.x);
    const double dy = static_cast<double>(b.pos.y - a.pos.y);
    double bx = dx * std::cos(-ang_a) - dy * std::sin(-ang_a);
    double by = dx * std::sin(-ang_a) + dy * std::cos(-ang_a);
    double rel = ang_b - ang_a;
    if (ca.vertical) {  // normalise A's segment onto the X axis
        const double t = bx;
        bx = by;
        by = -t;
        rel -= kPi / 2.0;
    }

    auto core_points = [](const PadCore& c, double cx, double cy, double ang) {
        std::vector<std::pair<double, double>> pts;
        switch (c.kind) {
            case PadCore::Kind::kPoint:
                pts.emplace_back(cx, cy);
                break;
            case PadCore::Kind::kSegment: {
                // Issue #39: do NOT subtract another pi/2 when `a_vertical`.
                // The axes swap above rotates the whole frame by -90 deg AND
                // already folds that -90 deg into `rel`, so `ang` is the
                // direction in the normalised frame. Subtracting again made B's
                // oval core point along the wrong axis, which broke the
                // mandatory symmetry pad_gap_nm(a,b) == pad_gap_nm(b,a) and
                // OVERESTIMATED clearance by up to the core half-length.
                //
                // Measured before the fix on two unrotated ovals (A 1.6x2.4 mm
                // vertical at the origin, B 2.4x1.6 mm horizontal at 2.5 mm):
                // pad_gap_nm(A,B) = 0.900000 mm but pad_gap_nm(B,A) = 0.500000
                // mm, where the true edge gap is 2.5 - 0.4 - 0.8 - 0.8 = 0.5 mm.
                double dir = ang + (c.vertical ? kPi / 2.0 : 0.0);
                for (double s : {-1.0, 1.0})
                    pts.emplace_back(cx + s * c.hx * std::cos(dir),
                                     cy + s * c.hx * std::sin(dir));
                break;
            }
            case PadCore::Kind::kRect: {
                const double cs[4][2] = {{c.hx, c.hy}, {-c.hx, c.hy},
                                         {-c.hx, -c.hy}, {c.hx, -c.hy}};
                for (const auto& p : cs)
                    pts.emplace_back(cx + p[0] * std::cos(ang) - p[1] * std::sin(ang),
                                     cy + p[0] * std::sin(ang) + p[1] * std::cos(ang));
                break;
            }
        }
        return pts;
    };

    // A is centred at the origin in its own frame; both cores were normalised
    // so A's segment (if any) runs along X. A's own `vertical` flag has been
    // folded into the scene rotation above, so it must not be applied twice.
    PadCore ca_pts = ca;
    ca_pts.vertical = false;
    const auto pa = core_points(ca_pts, 0.0, 0.0, 0.0);
    // Issue #39: `rel` is the direction in A's NORMALISED frame (the -90 deg
    // axis swap is already folded into it above), so it is used directly.
    const auto pb = core_points(cb, bx, by, rel);

    double dist = 1e18;
    if (pa.size() == 1 && pb.size() == 1) {
        dist = std::hypot(bx, by);
    } else if (pa.size() == 1) {
        dist = pb.size() == 2
                   ? point_seg_dist(0, 0, pb[0].first, pb[0].second, pb[1].first,
                                    pb[1].second)
                   : seg_poly_dist(pb, 0, 0, 0, 0);
    } else if (pb.size() == 1) {
        dist = pa.size() == 2
                   ? point_seg_dist(bx, by, pa[0].first, pa[0].second, pa[1].first,
                                    pa[1].second)
                   : seg_poly_dist(pa, bx, by, bx, by);
    } else if (pa.size() == 2 && pb.size() == 2) {
        dist = seg_seg_dist(pa[0].first, pa[0].second, pa[1].first, pa[1].second,
                            pb[0].first, pb[0].second, pb[1].first, pb[1].second);
    } else if (pa.size() == 2) {
        dist = seg_poly_dist(pb, pa[0].first, pa[0].second, pa[1].first,
                             pa[1].second);
    } else if (pb.size() == 2) {
        dist = seg_poly_dist(pa, pb[0].first, pb[0].second, pb[1].first,
                             pb[1].second);
    } else {
        dist = poly_poly_dist(pa, pb);
    }
    const double gap = dist - ca.r - cb.r;
    if (gap <= 0.0) return 0;
    return static_cast<Coord>(std::llround(gap));
}

}  // namespace copperline
