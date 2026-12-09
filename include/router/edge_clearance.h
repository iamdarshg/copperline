// Copperline: board-edge (Edge.Cuts) keepout as a ROUTING constraint.
//
// Issue #67 follow-up. `min_copper_edge_clearance` was imported into
// BoardDefaults and enforced by the verifier only. The router's legality checks
// compared copper against `board.bounds()` -- the bounding BOX -- so copper
// could be committed inside the declared edge floor and the overlap surfaced
// for the first time in final verification. That is the same failure shape as
// issue #67 (netless pads): a rule the verifier knows and the search does not.
//
// Measured, kicad-cli 10.0.8, 20 mm square board, project floor 0.5 mm:
//   * a via barrel whose copper sits 0.4750 mm from the edge line reports
//     "Board edge clearance violation (board setup constraints edge clearance
//     0.5000 mm; actual 0.4750 mm)";
//   * the reference surface is the Edge.Cuts CENTRELINE -- the 0.05 mm stroke
//     is not subtracted;
//   * participants are tracks, vias and pads, including netless pads.
//
// The gap is measured from COPPER, not centreline: a trace's gap is
// centre_to_edge - width/2, a via's gap is centre_to_edge - outer_d/2.
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "router/board.h"
#include "router/geometry.h"
#include "router/pad_geometry.h"

namespace copperline {

// Lazily built, shared flattening of the declared Edge.Cuts records. One owner
// for the whole codebase: board.h holds a shared_ptr to this and every legality
// site reads it through Board::edge_polylines(). The outline is fixed at import
// (a router never edits Edge.Cuts), so a copy that inherits the pointer can
// never see stale geometry.
struct EdgePolyCache {
    bool ready = false;
    std::vector<std::vector<Point>> polys;
};

// The declared Edge.Cuts records flattened into polylines (nm). Arcs and
// circles are sampled finely enough that a chord never sits inside the real
// keepout at a rounded corner; a coarse chord would under-report the gap.
// Prefer Board::edge_polylines(), which caches this per board; call this
// directly only when a Board is not available.
inline std::vector<std::vector<Point>> outline_polylines(const Board& board) {
    std::vector<std::vector<Point>> out;
    constexpr double kPi = padgeom_detail::kPi;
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
        const double a2 = ax * ax + ay * ay, b2 = bx * bx + by * by, c2 = cx * cx + cy * cy;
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
        const int steps = std::max(2, static_cast<int>(std::fabs(sweep) * rad / 25000.0));
        for (int i = 1; i <= steps; ++i) {
            const double t = a0 + sweep * (static_cast<double>(i) / steps);
            pts.push_back(Point{static_cast<Coord>(std::llround(ux + rad * std::cos(t))),
                                static_cast<Coord>(std::llround(uy + rad * std::sin(t)))});
        }
        return pts;
    };
    for (const auto& r : board.outline) {
        switch (r.kind) {
            case OutlineRecord::kLine:
                out.push_back({r.a, r.b});
                break;
            case OutlineRecord::kRect: {
                const Coord x1 = std::min(r.a.x, r.b.x), x2 = std::max(r.a.x, r.b.x);
                const Coord y1 = std::min(r.a.y, r.b.y), y2 = std::max(r.a.y, r.b.y);
                out.push_back({Point{x1, y1}, Point{x2, y1}, Point{x2, y2}, Point{x1, y2},
                               Point{x1, y1}});
                break;
            }
            case OutlineRecord::kCircle: {
                constexpr int kSteps = 128;
                std::vector<Point> ring;
                ring.reserve(kSteps + 1);
                for (int i = 0; i <= kSteps; ++i) {
                    const double t = 2.0 * kPi * i / kSteps;
                    ring.push_back(Point{static_cast<Coord>(std::llround(
                                             r.a.x + r.radius * std::cos(t))),
                                         static_cast<Coord>(std::llround(
                                             r.a.y + r.radius * std::sin(t)))});
                }
                out.push_back(std::move(ring));
                break;
            }
            case OutlineRecord::kArc:
                out.push_back(arc_points(r));
                break;
            case OutlineRecord::kPoly:
                if (r.pts.size() >= 2) out.push_back(r.pts);
                break;
        }
    }
    return out;
}

// Minimum distance from a point to any declared edge polyline, in nm.
inline Coord edge_point_dist_nm(const std::vector<std::vector<Point>>& polys, Point p) {
    Coord best = -1;
    for (const auto& poly : polys) {
        for (std::size_t i = 0; i + 1 < poly.size(); ++i) {
            const Coord d2 = point_seg_dist2(p, Segment{poly[i], poly[i + 1]});
            if (best < 0 || d2 < best) best = d2;
        }
    }
    return best < 0 ? -1 : isqrt_nearest(best);
}

// Minimum distance between a segment and any declared edge polyline, in nm.
inline Coord edge_seg_dist_nm(const std::vector<std::vector<Point>>& polys, Segment s) {
    Coord best = -1;
    for (const auto& poly : polys) {
        for (std::size_t i = 0; i + 1 < poly.size(); ++i) {
            const Coord d2 = seg_seg_dist2(s, Segment{poly[i], poly[i + 1]});
            if (best < 0 || d2 < best) best = d2;
        }
    }
    return best < 0 ? -1 : isqrt_nearest(best);
}

// A trace of full width `width_nm` on a board whose edge floor is `floor_nm`.
// Returns true when the copper keeps the floor (or the board declares no floor
// and no outline at all). One nanometre of slack for the integer rounding, far
// below any usable grid; the verifier's own tolerance is the same.
inline bool edge_trace_legal(const std::vector<std::vector<Point>>& polys, Segment s,
                             Coord width_nm, Coord floor_nm) {
    if (floor_nm <= 0 || polys.empty()) return true;
    const Coord d = edge_seg_dist_nm(polys, s);
    if (d < 0) return true;
    return static_cast<double>(d) - static_cast<double>(width_nm) / 2.0 + 1.0 >=
           static_cast<double>(floor_nm);
}

// A via/pad disc of diameter `d_nm` centred at `p`.
inline bool edge_disc_legal(const std::vector<std::vector<Point>>& polys, Point p, Coord d_nm,
                            Coord floor_nm) {
    if (floor_nm <= 0 || polys.empty()) return true;
    const Coord d = edge_point_dist_nm(polys, p);
    if (d < 0) return true;
    return static_cast<double>(d) - static_cast<double>(d_nm) / 2.0 + 1.0 >=
           static_cast<double>(floor_nm);
}

}  // namespace copperline