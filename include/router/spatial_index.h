// Copperline: uniform-grid spatial index over copper rectangles.
//
// A supporting query structure only — the router's principal representation
// stays vector geometry (segments/rects) plus the sparse routing graph, per
// the architecture spec. Never a fine raster of the board.
#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "router/geometry.h"

namespace copperline {

// Issue #67: kMechanicalPad is a netless pad -- real copper on a real board
// with no net to own it, indexed separately so `index` resolves against
// Board::mechanical_pads instead of Board::terminals. Appended rather than
// reordered so existing values keep their meaning.
enum class CopperKind {
    kTrace = 0,
    kPad = 1,
    kVia = 2,
    kKeepout = 3,
    kMechanicalPad = 4
};

struct IndexedRect {
    Rect rect{};
    NetId net = -1;  // -1 for keepouts (foreign to every net)
    LayerId layer = kAllLayers;
    CopperKind kind = CopperKind::kTrace;
    int index = -1;  // index into the source array
};

class SpatialIndex {
  public:
    explicit SpatialIndex(Coord cell_nm = mm_to_nm(1.0));

    void insert(const IndexedRect& item);
    // All items whose rect intersects the query (touching counts).
    std::vector<int> query(const Rect& area) const;
    // Same but appends into the caller's buffer (avoids a per-query vector).
    void query_into(const Rect& area, std::vector<int>& out) const;
    const IndexedRect& item(int id) const { return items_[id]; }
    std::size_t size() const { return items_.size(); }

  private:
    Coord cell_nm_;
    std::vector<IndexedRect> items_;
    // cell key -> item ids. Key packs two 32-bit cell coords.
    //
    // Hash map, not a sorted/linear vector: the previous linear scan over
    // every populated cell made each lookup O(cells) and each insert O(cells),
    // i.e. O(cells^2) to build a board-sized index. This is the escape/verify
    // neighbour probe, run millions of times per board, so the scan dominated
    // both stages. Iteration order is still the same x-major, y-minor loop
    // over the query rectangle, and within a cell ids stay in insertion order,
    // so query() returns the identical sequence as before.
    std::unordered_map<std::int64_t, std::vector<int>> cells_;

    static std::int64_t key(Coord cx, Coord cy);
};

}  // namespace copperline