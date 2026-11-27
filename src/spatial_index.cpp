#include "router/spatial_index.h"

namespace copperline {

namespace {

// Duplicate suppression for a multi-cell item, without the old
// std::vector<char> seen(items_.size()) that was allocated and zeroed on
// EVERY query (O(items) per probe in an inner loop). A thread-local stamp
// buffer keyed by a rolling generation gives the same "first occurrence wins"
// semantics the seen-buffer had, and is safe under the concurrent queries the
// escape stage issues against one shared read-only index.
struct QueryScratch {
    std::vector<std::uint32_t> stamp;
    std::uint32_t gen = 0;
};

thread_local QueryScratch t_query_scratch;

}  // namespace

SpatialIndex::SpatialIndex(Coord cell_nm) : cell_nm_(cell_nm > 0 ? cell_nm : mm_to_nm(1.0)) {}

std::int64_t SpatialIndex::key(Coord cx, Coord cy) {
    return (cx << 32) ^ (cy & 0xFFFFFFFFLL);
}

void SpatialIndex::insert(const IndexedRect& item) {
    int id = static_cast<int>(items_.size());
    items_.push_back(item);
    Coord cx0 = item.rect.x1 / cell_nm_;
    Coord cy0 = item.rect.y1 / cell_nm_;
    Coord cx1 = item.rect.x2 / cell_nm_;
    Coord cy1 = item.rect.y2 / cell_nm_;
    // Negative coords: C++ truncation goes toward zero; widen by one to be safe.
    if (item.rect.x1 < 0) --cx0;
    if (item.rect.y1 < 0) --cy0;
    for (Coord cx = cx0; cx <= cx1; ++cx) {
        for (Coord cy = cy0; cy <= cy1; ++cy) {
            cells_[key(cx, cy)].push_back(id);
        }
    }
}

void SpatialIndex::query_into(const Rect& area, std::vector<int>& out) const {
    if (items_.empty()) return;
    QueryScratch& s = t_query_scratch;
    if (s.stamp.size() < items_.size()) s.stamp.resize(items_.size(), 0);
    if (++s.gen == 0) {  // generation wrapped: reset and restart
        std::fill(s.stamp.begin(), s.stamp.end(), 0);
        s.gen = 1;
    }
    const std::uint32_t gen = s.gen;
    Coord cx0 = area.x1 / cell_nm_;
    Coord cy0 = area.y1 / cell_nm_;
    Coord cx1 = area.x2 / cell_nm_;
    Coord cy1 = area.y2 / cell_nm_;
    if (area.x1 < 0) --cx0;
    if (area.y1 < 0) --cy0;
    for (Coord cx = cx0; cx <= cx1; ++cx) {
        for (Coord cy = cy0; cy <= cy1; ++cy) {
            auto it = cells_.find(key(cx, cy));
            if (it == cells_.end()) continue;
            for (int id : it->second) {
                std::uint32_t& mark = s.stamp[static_cast<std::size_t>(id)];
                if (mark == gen) continue;
                mark = gen;
                if (items_[static_cast<std::size_t>(id)].rect.intersects(area))
                    out.push_back(id);
            }
        }
    }
}

std::vector<int> SpatialIndex::query(const Rect& area) const {
    std::vector<int> out;
    query_into(area, out);
    return out;
}

}  // namespace copperline