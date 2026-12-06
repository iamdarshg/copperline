// Angle conformance guard for octilinear (0/45/90 degree) routing.
//
// Why this exists: two different mechanisms can put an off-grid angle on a
// board, and neither one is visible from the emit call itself.
//
//   1. Copper the router creates. The A* GRID is Manhattan-only (4 directions,
//      see src/astar.cpp), but the sparse graph deliberately offers a "direct
//      arbitrary-angle line-of-sight" edge between a diagonal node pair
//      (src/sparse_graph.cpp, Issue #2/#3), and the pad-escape code prefers a
//      direct arbitrary-angle leg when one phase clears (src/escape.cpp,
//      Issue #17). Both are good for wire length and both can emit a chord at
//      e.g. 46.43 degrees. --octilinear turns those two sources off, so the
//      router's own copper is then axis-aligned or an exact-45.
//   2. Copper that was already on the board. Imported traces, arcs flattened
//      to chords, hand-placed fills -- no routing policy can remove these, and
//      only a whole-board check sees them.
//
// This guard is the single answer to both: it censuses every trace on the
// board we are about to write, so the flag's promise ("only 0/45/90 copper
// leaves this router") is enforced rather than assumed.
//
// The tolerance is not cosmetic. Board coordinates are integer nanometres, so
// a geometrically exact 45 degree segment is only exactly 45 degrees when its
// dx and dy happen to be the same integer. A segment from a rounded import
// can differ by a few nm in one axis; treating that as "not 45" would make the
// guard reject boards that are visually and electrically octilinear. The
// default tolerance is 1 micrometre of axis mismatch, which is 0.1% of a
// 1 mm segment and far below any fabricable feature.
#pragma once

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "router/board.h"

namespace copperline {

// One offending segment, kept small and printable so a refusal can name what
// it refused: which net, which layer, where, and how far off the nearest
// allowed direction it is.
struct AngleOffender {
    NetId net = -1;
    LayerId layer = 0;
    Coord ax = 0, ay = 0, bx = 0, by = 0;
    double angle_deg = 0.0;    // measured, folded into [0, 90]
    double nearest_deg = 0.0;  // nearest of 0, 45, 90
};

struct AngleReport {
    std::size_t segments_total = 0;
    std::size_t horizontal = 0;
    std::size_t vertical = 0;
    std::size_t diagonal = 0;
    std::size_t offending = 0;
    // Split of the offenders by origin. This is the honest question a reader
    // actually asks ("is this my board or is this the router?"), and it cannot
    // be answered by staring at the emitted board: an imported trace and a
    // router trace look identical once written. Filled only when the caller
    // supplies the pre-route traces; both stay 0 otherwise.
    std::size_t from_input = 0;
    std::size_t from_router = 0;
    // Capped sample so a pathological board cannot blow up the report.
    std::vector<AngleOffender> sample;
    static constexpr std::size_t kMaxSample = 8;

    bool ok() const { return offending == 0; }
};

// True when the segment lies along 0, 45 or 90 degrees within `tol_nm` of
// axis mismatch. Degenerate (zero-length) segments are not angles and are
// ignored by the census, but they also cannot be an offender, so they return
// true.
inline bool segment_is_octilinear(Point a, Point b, Coord tol_nm) {
    const Coord dx = a.x > b.x ? a.x - b.x : b.x - a.x;
    const Coord dy = a.y > b.y ? a.y - b.y : b.y - a.y;
    if (dx == 0 || dy == 0) return true;              // horizontal / vertical
    const Coord diff = dx > dy ? dx - dy : dy - dx;    // |dx - dy|
    return diff <= tol_nm;                             // 45 degrees
}

// Measured angle of the segment folded into [0, 90]; used only for the report.
inline double segment_angle_deg(Point a, Point b) {
    const double dx = std::fabs(static_cast<double>(b.x - a.x));
    const double dy = std::fabs(static_cast<double>(b.y - a.y));
    if (dx == 0.0 && dy == 0.0) return 0.0;
    double deg = std::atan2(dy, dx) * 180.0 / 3.14159265358979323846;
    if (deg > 90.0) deg = 180.0 - deg;
    return deg;
}

// Census the whole board's copper segments against the octilinear rule.
//
// `tol_nm` defaults to 1000 nm (1 um). Vias are circles and pads are their own
// shapes, so neither is an "angle" and neither is checked; only traces carry a
// direction. Returns the full census so a caller can report what it saw, not
// just pass/fail.
// Same census, but splits each offender into "was already on the input board"
// vs "the router created it". `input` is the board BEFORE routing; pass nullptr
// when no such board exists (then both counters stay 0 and the report does not
// guess). The match is exact on (net, layer, endpoints) because an imported
// trace is carried through unchanged, so this is an identity test, not a
// heuristic.
inline AngleReport check_octilinear(const Board& board, const Board* input = nullptr,
                                    Coord tol_nm = 1000) {
    AngleReport rep;
    for (const auto& t : board.traces) {
        const Point a = t.a;
        const Point b = t.b;
        const Coord dx = a.x > b.x ? a.x - b.x : b.x - a.x;
        const Coord dy = a.y > b.y ? a.y - b.y : b.y - a.y;
        if (dx == 0 && dy == 0) continue;  // degenerate: not an angle
        ++rep.segments_total;
        if (segment_is_octilinear(a, b, tol_nm)) {
            if (dy == 0) {
                ++rep.horizontal;
            } else if (dx == 0) {
                ++rep.vertical;
            } else {
                ++rep.diagonal;
            }
            continue;
        }
        ++rep.offending;
        if (input != nullptr) {
            bool inherited = false;
            for (const auto& s : input->traces) {
                if (s.net == t.net && s.layer == t.layer &&
                    ((s.a == a && s.b == b) || (s.a == b && s.b == a))) {
                    inherited = true;
                    break;
                }
            }
            if (inherited) {
                ++rep.from_input;
            } else {
                ++rep.from_router;
            }
        }
        if (rep.sample.size() < AngleReport::kMaxSample) {
            AngleOffender o;
            o.net = t.net;
            o.layer = t.layer;
            o.ax = a.x;
            o.ay = a.y;
            o.bx = b.x;
            o.by = b.y;
            o.angle_deg = segment_angle_deg(a, b);
            const double to_0 = o.angle_deg;
            const double to_45 = std::fabs(o.angle_deg - 45.0);
            const double to_90 = 90.0 - o.angle_deg;
            o.nearest_deg = to_0 <= to_45 && to_0 <= to_90
                                ? 0.0
                                : (to_45 <= to_90 ? 45.0 : 90.0);
            rep.sample.push_back(o);
        }
    }
    return rep;
}

// Human-readable refusal. Blames the right party: when the caller supplied the
// pre-route board, the message states the split (imported vs router-made)
// instead of assuming the angles were inherited.
inline std::string format_angle_refusal(const AngleReport& rep,
                                        const std::string& board_path) {
    std::string s;
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "%zu of %zu segments are not on a 0/45/90 degree grid "
                  "(board: %s)\n",
                  rep.offending, rep.segments_total, board_path.c_str());
    s += buf;
    std::snprintf(buf, sizeof(buf),
                  "  mine: %zu horizontal, %zu vertical, %zu diagonal (45)\n",
                  rep.horizontal, rep.vertical, rep.diagonal);
    s += buf;
    if (rep.from_input + rep.from_router > 0) {
        std::snprintf(buf, sizeof(buf),
                      "  origin: %zu already on the input board, %zu created "
                      "by this router\n",
                      rep.from_input, rep.from_router);
        s += buf;
    }
    for (const auto& o : rep.sample) {
        std::snprintf(buf, sizeof(buf),
                      "  net %d layer %d  (%.3f, %.3f) -> (%.3f, %.3f)  "
                      "%.2f deg (nearest allowed %.0f)\n",
                      static_cast<int>(o.net), static_cast<int>(o.layer),
                      nm_to_mm(o.ax), nm_to_mm(o.ay), nm_to_mm(o.bx),
                      nm_to_mm(o.by), o.angle_deg, o.nearest_deg);
        s += buf;
    }
    if (rep.offending > rep.sample.size()) {
        std::snprintf(buf, sizeof(buf), "  ... and %zu more\n",
                      rep.offending - rep.sample.size());
        s += buf;
    }
    s +=
        "This router emits only horizontal, vertical and exact-45 degree\n"
        "segments in octilinear mode: the sparse graph's direct\n"
        "arbitrary-angle edge and the pad-escape direct chord are both off.\n"
        "Refusing to write so a board that violates the requested grid is\n"
        "never silently emitted.\n";
    return s;
}

}  // namespace copperline
