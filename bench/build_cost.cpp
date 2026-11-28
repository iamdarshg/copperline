// Where does SparseRoutingGraph::build_multi spend its time on a real board?
//
// Measured problem this probe attacks (600 s / 8-thread run on drone-arm main):
//   gb_calls=2224 gb_nodes=799022 gb_edges=41107570
//   obstacles=17.4 s bases=57.6 s nodes=274.9 s edges=1075.5 s via=82.1 s
//   astar_ms = 20 ms total  =>  graph CONSTRUCTION is the whole cost.
//
// The probe imports the board, synthesises two task shapes that mirror what the
// engine actually builds --
//   * FULL-BOARD tasks: the same task/dst resolution parallel.cpp does
//     (route_tree -> task_src_point/task_dst_point, copper contacts,
//     plane-entry targets) built against the whole snapshot;
//   * WINDOW tasks: the escape shape -- local_escape_board(work, corridor)
//     around a pad->portal segment, built pad->portal on the window board;
// -- and times build_multi over them, reading the process-wide phase
// accumulators (sparse_graph_build_phases) before/after each batch.
//
// It then answers:
//   1. phase split per build (obstacles/bases/nodes/edges/via/finalize);
//   2. scaling with SparseGraphBudget at (384,16) (384,8) (128,16) (128,8)
//      (64,8) (2048,64);
//   3. the pour contribution, by rebuilding against in-memory board copies with
//      the big pour islands (>5000 vertices) erased, and with ALL planes erased;
//   4. edge counts split by aligned_edges / knn_edges / via_edges.
//
// Nothing here modifies src/ or include/; src is READ-ONLY by construction.
//
//   c++ -std=c++20 -O2 -I include bench/build_cost.cpp build/librouter_core.a \
//       -o bench/build_cost.exe -static
//   bench/build_cost.exe <board.kicad_pcb>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <map>
#include <string>
#include <vector>

#include "router/board.h"
#include "router/escape.h"
#include "router/route_tree.h"
#include "router/rules.h"
#include "router/sparse_graph.h"

using namespace copperline;
using clk = std::chrono::steady_clock;

static double ms_since(clk::time_point t) {
    return std::chrono::duration<double, std::milli>(clk::now() - t).count();
}

// ---------------------------------------------------------------------------
// Phase accumulators (process-wide, summed across builds by the library).
// ---------------------------------------------------------------------------
struct Phases {
    std::int64_t obstacles = 0, bases = 0, nodes = 0, edges = 0, via = 0, finalize = 0;
    std::int64_t calls = 0, nodes_total = 0, edges_total = 0;
    std::int64_t aligned = 0, knn = 0, via_edges = 0;
};

static Phases snap() {
    const SparseBuildPhases p = sparse_graph_build_phases();
    Phases o;
    o.obstacles = p.obstacles_ns;
    o.bases = p.bases_ns;
    o.nodes = p.nodes_ns;
    o.edges = p.edges_ns;
    o.via = p.via_ns;
    o.finalize = p.finalize_ns;
    o.calls = p.calls;
    o.nodes_total = p.nodes_total;
    o.edges_total = p.edges_total;
    o.aligned = p.aligned_edges;
    o.knn = p.knn_edges;
    o.via_edges = p.via_edges;
    return o;
}

static Phases sub(const Phases& b, const Phases& a) {
    Phases d;
    d.obstacles = b.obstacles - a.obstacles;
    d.bases = b.bases - a.bases;
    d.nodes = b.nodes - a.nodes;
    d.edges = b.edges - a.edges;
    d.via = b.via - a.via;
    d.finalize = b.finalize - a.finalize;
    d.calls = b.calls - a.calls;
    d.nodes_total = b.nodes_total - a.nodes_total;
    d.edges_total = b.edges_total - a.edges_total;
    d.aligned = b.aligned - a.aligned;
    d.knn = b.knn - a.knn;
    d.via_edges = b.via_edges - a.via_edges;
    return d;
}

static double ms(std::int64_t ns) { return static_cast<double>(ns) / 1.0e6; }

// ---------------------------------------------------------------------------
// Board-shape census: what geometry each variant actually carries.
// ---------------------------------------------------------------------------
struct BoardShape {
    std::size_t nets = 0, terminals = 0, traces = 0, vias = 0, keepouts = 0, planes = 0;
    std::size_t largest_poly = 0, poly_verts = 0;
    std::size_t big_islands_gt5000 = 0, big_island_verts = 0;
};

static BoardShape shape_of(const Board& b) {
    BoardShape s;
    s.nets = b.nets.size();
    s.terminals = b.terminals.size();
    s.traces = b.traces.size();
    s.vias = b.vias.size();
    s.keepouts = b.keepouts.size();
    s.planes = b.planes.size();
    for (const auto& z : b.planes) {
        s.poly_verts += z.poly.size();
        s.largest_poly = std::max(s.largest_poly, z.poly.size());
        if (z.poly.size() > 5000) {
            ++s.big_islands_gt5000;
            s.big_island_verts += z.poly.size();
        }
    }
    return s;
}

static void print_shape(const char* tag, const Board& b) {
    const BoardShape s = shape_of(b);
    std::printf("%-22s nets=%-4zu terms=%-4zu traces=%-5zu vias=%-5zu keep=%-3zu "
                "planes=%-4zu poly_verts=%-6zu largest=%-6zu >5000: %zu islands/%zu verts\n",
                tag, s.nets, s.terminals, s.traces, s.vias, s.keepouts, s.planes,
                s.poly_verts, s.largest_poly, s.big_islands_gt5000, s.big_island_verts);
}

// Verbatim mechanics of src/escape.cpp:41 local_escape_board (in an anonymous
// namespace there, so it cannot be linked; reproduced here so the window shape
// is measured exactly as escape builds it).
static Board make_window_board(const Board& work, const Rect& window) {
    Board local;
    local.width_nm = work.width_nm;
    local.height_nm = work.height_nm;
    local.layers = work.layers;
    local.nets = work.nets;
    local.defaults = work.defaults;
    local.source_format = work.source_format;
    local.source_file = work.source_file;
    for (const auto& t : work.terminals)
        if (t.pad_rect().intersects(window)) local.terminals.push_back(t);
    for (const auto& s : work.traces)
        if (s.segment().bounds().expanded(s.width_nm).intersects(window))
            local.traces.push_back(s);
    for (const auto& v : work.vias)
        if (Rect::from_center_size(v.pos, v.outer_d_nm, v.outer_d_nm).intersects(window))
            local.vias.push_back(v);
    for (const auto& k : work.keepouts)
        if (k.rect.intersects(window)) local.keepouts.push_back(k);
    for (const auto& z : work.planes)
        if (z.bounds().intersects(window)) local.planes.push_back(z);
    return local;
}

// ---------------------------------------------------------------------------
// Task specs.
// ---------------------------------------------------------------------------
struct TaskSpec {
    std::string label;
    NetId net = -1;
    Point src{};
    LayerId src_layer = 0;
    std::vector<SparseTarget> dsts;
    Coord width_nm = 0;
    bool plane_target = false;
    Coord span_nm = 0;
    int window_board = -1;  // -1 = full board, else index into window_boards
    std::size_t window_planes = 0;
    std::size_t window_largest_poly = 0;
};

// Full-board tasks: same resolution as parallel.cpp (non-pair branch).
static std::vector<TaskSpec> make_full_tasks(const Board& board,
                                            const RuleResolver& resolver) {
    std::vector<TaskSpec> all;
    for (const auto& n : board.nets) {
        if (n.terminals.empty()) continue;
        RouteTree tree = build_route_tree(board, n.id);
        for (const auto& task : tree.tasks) {
            TaskSpec s;
            s.net = task.net;
            s.src = task_src_point(board, task);
            s.src_layer = task_src_layer(board, task);
            if (task.has_copper_target) {
                std::vector<TermId> target_comp;
                for (const auto& grp : net_terminal_components(board, task.net)) {
                    if (std::find(grp.begin(), grp.end(), task.b) != grp.end()) {
                        target_comp = grp;
                        break;
                    }
                }
                if (target_comp.empty()) target_comp = {task.b};
                const std::vector<CopperTarget> contacts =
                    copper_contacts_for(board, task.net, task.a, target_comp, 8);
                for (const auto& ct : contacts) s.dsts.push_back({ct.p, ct.layer});
                if (s.dsts.empty()) {
                    if (const Terminal* tb = board.find_terminal(task.b))
                        s.dsts.push_back({tb->pos, tb->layer});
                }
            } else {
                if (const Terminal* tb = board.find_terminal(task.b))
                    s.dsts.push_back({tb->pos, tb->layer});
            }
            if (task.has_plane_target) {
                int pid = -1, island = 0;
                Point entry{};
                LayerId elayer = task.plane_layer;
                if (nearest_plane_target(board, task.net, s.src, s.src_layer, pid, entry,
                                         elayer, island)) {
                    s.dsts.clear();
                    s.dsts.push_back({entry, elayer});
                    s.plane_target = true;
                }
            }
            if (s.dsts.empty()) continue;
            for (const auto& d : s.dsts)
                s.span_nm = std::max(s.span_nm, manhattan(s.src, d.p));
            const TraceRule rule = resolver.traceRule(s.net, s.src_layer, kAnyRegion);
            s.width_nm = rule.pref_width_nm > 0 ? rule.pref_width_nm
                                                : board.defaults.trace_width_nm;
            const NetInfo* ni = board.find_net(s.net);
            s.label = std::string(ni ? ni->name : "?") +
                      (s.plane_target ? "->plane" : "->pad");
            all.push_back(std::move(s));
        }
    }
    std::sort(all.begin(), all.end(), [](const TaskSpec& a, const TaskSpec& b) {
        if (a.span_nm != b.span_nm) return a.span_nm > b.span_nm;
        if (a.net != b.net) return a.net < b.net;
        return a.src < b.src;
    });
    return all;
}

// Deterministic spread over the span-sorted list: keeps long and short tasks.
static std::vector<TaskSpec> sample_spread(const std::vector<TaskSpec>& all, std::size_t want) {
    std::vector<TaskSpec> out;
    if (all.empty() || want == 0) return out;
    const std::size_t n = std::min(want, all.size());
    for (std::size_t i = 0; i < n; ++i) {
        std::size_t idx = (i * all.size()) / n;
        if (idx >= all.size()) idx = all.size() - 1;
        out.push_back(all[idx]);
    }
    return out;
}

// Window tasks: the escape shape (pad -> boundary portal on a corridor board).
static std::vector<TaskSpec> make_window_tasks(const Board& board, const RuleResolver& resolver,
                                               const ElectricalContext& ctx,
                                               std::vector<Board>& window_boards,
                                               std::size_t max_tasks) {
    std::vector<TaskSpec> out;
    FinePitchDetector detector;
    const std::vector<FinePitchFootprint> fps = detector.detect(board, resolver, ctx);
    std::printf("fine-pitch footprints detected: %zu\n", fps.size());
    for (const auto& fp : fps) {
        if (out.size() >= max_tasks) break;
        const EscapeBoundary boundary = build_escape_boundary(board, fp, 0);
        if (boundary.portals.empty()) continue;
        int taken_here = 0;
        for (TermId tid : fp.members) {
            if (out.size() >= max_tasks || taken_here >= 2) break;
            const Terminal* t = board.find_terminal(tid);
            if (t == nullptr || t->net < 0) continue;
            // Nearest portal to this pad, deterministic.
            const EscapePortal* best = nullptr;
            Coord best_d = 0;
            for (const auto& p : boundary.portals) {
                const Coord d = manhattan(t->pos, p.pos);
                if (best == nullptr || d < best_d || (d == best_d && p.id < best->id)) {
                    best = &p;
                    best_d = d;
                }
            }
            if (best == nullptr) continue;
            std::string wsrc;
            Coord width = resolver.requiredTraceWidth(t->net, t->layer, ctx, &wsrc);
            if (width <= 0) width = board.defaults.trace_width_nm;
            // src/escape.cpp:948 corridor construction, verbatim.
            const Coord pitch = fp.pitch_nm > 0 ? fp.pitch_nm : mm_to_nm(1.27);
            const Rect corridor =
                Rect::from_points(t->pos, best->pos)
                    .expanded(2 * pitch + width + fp.clearance_nm);
            Board local = make_window_board(board, corridor);
            const BoardShape ws = shape_of(local);
            window_boards.push_back(std::move(local));
            TaskSpec s;
            s.net = t->net;
            s.src = t->pos;
            s.src_layer = t->layer;
            s.dsts.push_back({best->pos, t->layer});
            s.width_nm = width;
            s.span_nm = manhattan(t->pos, best->pos);
            s.window_board = static_cast<int>(window_boards.size()) - 1;
            s.window_planes = ws.planes;
            s.window_largest_poly = ws.largest_poly;
            const NetInfo* ni = board.find_net(t->net);
            s.label = std::string(ni ? ni->name : "?") + "@" + fp.component + "->portal";
            out.push_back(std::move(s));
            ++taken_here;
        }
    }
    return out;
}

// Plane spatial-index census: is the 17k-vertex island actually indexed?
// seg_legal_vs uses plane_index_seg_far when index_ptr() is live and falls back
// to a linear plane_seg_poly_dist2 scan (~O(V) per probe) when it is not.
static void print_plane_index_census(const Board& b) {
    std::size_t indexed = 0, unindexed = 0;
    std::size_t indexed_verts = 0, unindexed_verts = 0;
    std::size_t largest_indexed = 0, largest_unindexed = 0;
    for (const auto& z : b.planes) {
        const bool has = z.index_ptr() != nullptr;
        if (has) {
            ++indexed;
            indexed_verts += z.poly.size();
            largest_indexed = std::max(largest_indexed, z.poly.size());
        } else {
            ++unindexed;
            unindexed_verts += z.poly.size();
            largest_unindexed = std::max(largest_unindexed, z.poly.size());
        }
    }
    std::printf("plane plane-index census: indexed=%zu planes/%zu verts (largest %zu) | "
                "UNindexed=%zu planes/%zu verts (largest %zu)\n",
                indexed, indexed_verts, largest_indexed, unindexed, unindexed_verts,
                largest_unindexed);
    // The specific question: what does the largest island look like?
    std::size_t biggest = 0;
    const PlaneZone* bz = nullptr;
    for (const auto& z : b.planes)
        if (z.poly.size() > biggest) {
            biggest = z.poly.size();
            bz = &z;
        }
    if (bz != nullptr)
        std::printf("  largest island: id=%d net=%d layer=%d island=%d verts=%zu indexed=%d "
                    "bbox=%.1f x %.1f mm\n",
                    bz->id, bz->net, bz->layer, bz->island, bz->poly.size(),
                    (int)(bz->index_ptr() != nullptr), nm_to_mm(bz->bounds().width()),
                    nm_to_mm(bz->bounds().height()));
}

// Decimate a polygon down to ~max_verts while keeping its rough shape. Used only
// to isolate "how much of the per-probe cost is vertex count": the shape becomes
// a coarse approximation, so numbers are a COST probe, not a legality-faithful
// board.
static Board with_decimated_pours(const Board& board, std::size_t big, std::size_t max_verts) {
    Board b = board;
    for (auto& z : b.planes) {
        if (z.poly.size() <= big) continue;
        const std::size_t stride = std::max<std::size_t>(1, z.poly.size() / max_verts);
        std::vector<Point> coarse;
        coarse.reserve(z.poly.size() / stride + 1);
        for (std::size_t i = 0; i < z.poly.size(); i += stride) coarse.push_back(z.poly[i]);
        if (coarse.size() < 3) coarse = z.poly;
        z.poly = std::move(coarse);
        z.index.reset();
        z.bounds_valid = false;
        z.refresh_bounds();
    }
    return b;
}

// Replace big islands with their bounding-box corners: keeps a plane obstacle in
// the same place, removes the vertex count entirely.
static Board with_pours_as_bbox(const Board& board, std::size_t big) {
    Board b = board;
    for (auto& z : b.planes) {
        if (z.poly.size() <= big) continue;
        const Rect bb = z.compute_bounds();
        z.poly = {Point{bb.x1, bb.y1}, Point{bb.x2, bb.y1}, Point{bb.x2, bb.y2},
                  Point{bb.x1, bb.y2}};
        z.index.reset();
        z.bounds_valid = false;
        z.refresh_bounds();
    }
    return b;
}

// Board copies that isolate the pour contribution.
static Board without_big_pours(const Board& board, std::size_t vert_limit) {
    Board b = board;
    std::vector<PlaneZone> kept;
    kept.reserve(b.planes.size());
    for (const auto& z : b.planes)
        if (z.poly.size() <= vert_limit) kept.push_back(z);
    b.planes = std::move(kept);
    return b;
}

static Board without_planes(const Board& board) {
    Board b = board;
    b.planes.clear();
    return b;
}

// ---------------------------------------------------------------------------
// (Q1) Where do "knn edges per node" above k_nearest come from?
//
// knn_edges counts EDGES, not pairs: decide_edge emits a direct edge plus up to
// two elbow (Manhattan) alternatives for one diagonal pair, so a single
// attempted pair can commit 1..3 edges. This census groups each node's edges by
// destination and reports the multiplicity histogram; 2 and 3 means elbow
// fan-out, 1 with duplicated (from,to) would mean duplicate insertion.
// ---------------------------------------------------------------------------
struct EdgeCensus {
    std::size_t nodes = 0, edges = 0, via = 0;
    std::size_t nonvia_edges = 0;      // non-via EDGES (an elbow pair counts 1 per leg)
    std::size_t directed_pairs = 0;    // distinct (from,to) with >=1 edge
    std::size_t unordered_pairs = 0;   // distinct {from,to}
    std::size_t mult1 = 0, mult2 = 0, mult3 = 0, mult_more = 0;
    std::size_t aligned_dest = 0, diag_dest = 0;
};

static EdgeCensus census_graph(const SparseRoutingGraph& g) {
    EdgeCensus c;
    c.nodes = g.nodes().size();
    std::vector<std::pair<int, int>> ordered;  // (from, to), one per non-via edge
    for (int i = 0; i < static_cast<int>(g.nodes().size()); ++i) {
        std::map<int, int> per_dst;
        for (const auto& e : g.edges(i)) {
            ++c.edges;
            if (e.is_via) {
                ++c.via;
                continue;
            }
            ++c.nonvia_edges;
            ++per_dst[e.to];
            ordered.push_back({i, e.to});
            if (g.nodes()[i].p.x == g.nodes()[e.to].p.x ||
                g.nodes()[i].p.y == g.nodes()[e.to].p.y)
                ++c.aligned_dest;
            else
                ++c.diag_dest;
        }
        for (const auto& kv : per_dst) {
            ++c.directed_pairs;
            if (kv.second == 1) ++c.mult1;
            else if (kv.second == 2) ++c.mult2;
            else if (kv.second == 3) ++c.mult3;
            else ++c.mult_more;
        }
    }
    std::vector<std::pair<int, int>> un = ordered;
    for (auto& p : un)
        if (p.second < p.first) std::swap(p.first, p.second);
    std::sort(un.begin(), un.end());
    un.erase(std::unique(un.begin(), un.end()), un.end());
    c.unordered_pairs = un.size();
    return c;
}

static void print_edge_census(const char* tag, const EdgeCensus& c, std::int64_t knn_edges,
                              std::int64_t aligned_edges, double k_used) {
    const double n = c.nodes > 0 ? static_cast<double>(c.nodes) : 1.0;
    std::printf("  %s: nodes=%zu edges=%zu (%.1f/node) via=%zu nonvia_edges=%zu\n", tag, c.nodes,
                c.edges, (double)c.edges / n, c.via, c.nonvia_edges);
    std::printf("    distinct directed (from,to) pairs=%zu (%.1f/node) | undirected pairs=%zu "
                "| edges per directed pair=%.2f\n",
                c.directed_pairs, (double)c.directed_pairs / n, c.unordered_pairs,
                c.directed_pairs > 0 ? (double)c.nonvia_edges / (double)c.directed_pairs : 0.0);
    std::printf("    pairs by edge multiplicity: 1 edge=%zu 2=%zu 3=%zu >3=%zu\n", c.mult1,
                c.mult2, c.mult3, c.mult_more);
    std::printf("    pair endpoints: aligned(shared x or y)=%zu diagonal=%zu\n", c.aligned_dest,
                c.diag_dest);
    std::printf("    pass counters per build: aligned=%lld knn=%lld edges | k_nearest=%.0f "
                "=> directed pairs/node = %.1f vs capacity %.0f (%.0f%% saturated)\n",
                (long long)aligned_edges, (long long)knn_edges, k_used,
                (double)c.directed_pairs / n, k_used,
                100.0 * (double)c.directed_pairs / n / (k_used > 0 ? k_used : 1.0));
}

// ---------------------------------------------------------------------------
// (Q2) Per-call cost of the plane predicates, on the REAL pour.
//
// seg_legal_vs enters the plane branch whenever the segment bbox expanded by
// dist_min touches the pour's raw box -- always true for a board-covering pour.
// The branch is cheap (a grid lookup) only when the query point lands in a cell
// whose inside/outside flag is resolved; BOUNDARY cells fall back to the exact
// O(V) ray cast. These probes measure the difference on the largest island.
// ---------------------------------------------------------------------------
static void bench_plane_queries(const Board& board) {
    const PlaneZone* big = nullptr;
    for (const auto& z : board.planes)
        if (big == nullptr || z.poly.size() > big->poly.size()) big = &z;
    if (big == nullptr || big->index_ptr() == nullptr) {
        std::printf("  plane microbench: no indexed pour -> skipped\n");
        return;
    }
    const PlaneIndex& idx = *big->index_ptr();
    std::printf("  plane microbench on largest island: id=%d net=%d layer=%d verts=%zu "
                "bbox=%.1f x %.1f mm\n",
                big->id, big->net, big->layer, big->poly.size(),
                nm_to_mm(big->bounds().width()), nm_to_mm(big->bounds().height()));

    // Boundary points: the polygon's own vertices (exactly the points the bases
    // phase emits as candidate nodes for a foreign pour).
    std::vector<Point> boundary;
    for (std::size_t i = 0; i < big->poly.size(); i += 37) boundary.push_back(big->poly[i]);
    // Interior points: cell centres with a resolved flag, sampled sparsely.
    std::vector<Point> interior;
    const Rect bb = big->bounds();
    for (int gy = 1; gy <= 24; ++gy) {
        for (int gx = 1; gx <= 24; ++gx) {
            const Point p{bb.x1 + bb.width() * gx / 25, bb.y1 + bb.height() * gy / 25};
            if (plane_index_contains(idx, big->poly, p)) interior.push_back(p);
        }
    }
    // Outside points: just beyond the bbox (bbox reject path).
    std::vector<Point> outside;
    for (int i = 0; i < 32; ++i)
        outside.push_back({bb.x2 + mm_to_nm(2.0) + i * mm_to_nm(0.1), bb.y1});

    // Geometric census: the grid's cell size vs the polygon's own edge lengths.
    // `build_plane_index` targets ~256 cells on the long side; a cell containing
    // any filed edge is a BOUNDARY cell, and `plane_index_contains` answers those
    // with the exact O(V) ray cast. So if mean edge length is comparable to the
    // cell size, most occupied cells are boundary cells and the grid buys
    // little. This is computable from the public polygon, no internals needed.
    {
        const Coord long_side = std::max(big->bounds().width(), big->bounds().height());
        const Coord cell = std::max<Coord>(1, long_side / 256);
        __int128 perim = 0;
        std::size_t longest = 0, shortest = static_cast<std::size_t>(-1);
        std::size_t edges_longer_than_cell = 0, edges_shorter_than_half_cell = 0;
        for (std::size_t i = 0; i < big->poly.size(); ++i) {
            const Point& a = big->poly[i];
            const Point& b = big->poly[(i + 1) % big->poly.size()];
            const Coord dx = b.x - a.x, dy = b.y - a.y;
            const double len = std::sqrt((double)dx * (double)dx + (double)dy * (double)dy);
            perim += (__int128)std::llround(len);
            const std::size_t li = (std::size_t)std::llround(len);
            longest = std::max(longest, li);
            shortest = std::min(shortest, li);
            if ((double)li > (double)cell) ++edges_longer_than_cell;
            if ((double)li < (double)cell * 0.5) ++edges_shorter_than_half_cell;
        }
        const double mean_edge = (double)perim / (double)big->poly.size();
        std::printf("    grid cell=%.1f um (long side %.1f mm / 256) vs polygon: %zu verts, "
                    "perimeter %.1f mm, mean edge %.1f um (min %zu, max %zu)\n",
                    nm_to_mm(cell) * 1000.0, nm_to_mm(long_side), big->poly.size(),
                    nm_to_mm((Coord)perim), mean_edge / 1000.0, shortest, longest);
        std::printf("    edges longer than a cell: %zu (%.1f%%), shorter than half a cell: %zu "
                    "(%.1f%%) -> mean edge / cell = %.2f\n",
                    edges_longer_than_cell,
                    100.0 * (double)edges_longer_than_cell / (double)big->poly.size(),
                    edges_shorter_than_half_cell,
                    100.0 * (double)edges_shorter_than_half_cell / (double)big->poly.size(),
                    mean_edge / (double)cell);
    }

    auto time_contains = [&](const char* tag, const std::vector<Point>& pts) {
        if (pts.empty()) {
            std::printf("    %-22s (no samples)\n", tag);
            return;
        }
        const int reps = 200;
        const clk::time_point t0 = clk::now();
        std::size_t hits = 0;
        for (int r = 0; r < reps; ++r)
            for (const auto& p : pts) hits += plane_index_contains(idx, big->poly, p) ? 1 : 0;
        const double total_ms = ms_since(t0);
        const double calls = static_cast<double>(reps) * static_cast<double>(pts.size());
        // Same points, LINEAR predicate: the ratio is what the grid actually
        // buys (1.0x means the index is not accelerating this workload).
        const clk::time_point t1 = clk::now();
        std::size_t hits_lin = 0;
        for (int r = 0; r < reps; ++r)
            for (const auto& p : pts) hits_lin += plane_poly_contains(big->poly, p) ? 1 : 0;
        const double lin_ms = ms_since(t1);
        std::printf("    %-22s samples=%-4zu  indexed %8.3f us/call | linear %8.3f us/call "
                    "| speedup %5.2fx (%.0f%% inside, agree=%d)\n",
                    tag, pts.size(), total_ms * 1000.0 / calls, lin_ms * 1000.0 / calls,
                    (total_ms > 0) ? lin_ms / total_ms : 0.0,
                    100.0 * static_cast<double>(hits) / calls, hits == hits_lin);
    };
    time_contains("contains @ boundary", boundary);
    time_contains("contains @ interior", interior);
    time_contains("contains @ outside", outside);

    // The actual probe shape: a zero-length segment (nodes phase) and a short
    // segment (edges phase), both tested with the indexed "provably far" form.
    auto time_seg_far = [&](const char* tag, const std::vector<Segment>& segs) {
        if (segs.empty()) {
            std::printf("    %-22s (no samples)\n", tag);
            return;
        }
        const int reps = 200;
        const Coord need = mm_to_nm(0.2);
        const clk::time_point t0 = clk::now();
        std::size_t far = 0;
        for (int r = 0; r < reps; ++r)
            for (const auto& s : segs)
                far += plane_seg_provably_far(s, big->poly, need, big->bbox_ptr(), &idx) ? 1 : 0;
        const double total_ms = ms_since(t0);
        const double calls = static_cast<double>(reps) * static_cast<double>(segs.size());
        // Linear twin (no bbox, no index): the exact predicate the grid replaces.
        const clk::time_point t1 = clk::now();
        std::size_t far_lin = 0;
        const __int128 need2 = (__int128)need * need;
        for (int r = 0; r < reps; ++r)
            for (const auto& s : segs)
                far_lin += (plane_seg_poly_dist2(s, big->poly) >= need2) ? 1 : 0;
        const double lin_ms = ms_since(t1);
        std::printf("    %-22s samples=%-4zu  indexed %8.3f us/call | linear %8.3f us/call "
                    "| speedup %5.2fx (%.0f%% far, agree=%d)\n",
                    tag, segs.size(), total_ms * 1000.0 / calls, lin_ms * 1000.0 / calls,
                    (total_ms > 0) ? lin_ms / total_ms : 0.0,
                    100.0 * static_cast<double>(far) / calls, far == far_lin);
    };
    std::vector<Segment> pt_on_boundary, pt_inside, pt_outside;
    for (const auto& p : boundary) pt_on_boundary.push_back({p, p});
    for (const auto& p : interior) pt_inside.push_back({p, p});
    for (const auto& p : outside) pt_outside.push_back({p, p});
    time_seg_far("seg_far @ boundary(pt)", pt_on_boundary);
    time_seg_far("seg_far @ interior(pt)", pt_inside);
    time_seg_far("seg_far @ outside(pt)", pt_outside);

    std::vector<Segment> short_in, short_out;
    for (std::size_t i = 0; i + 1 < interior.size(); ++i)
        if (manhattan(interior[i], interior[i + 1]) < mm_to_nm(1.5))
            short_in.push_back({interior[i], interior[i + 1]});
    for (std::size_t i = 0; i + 1 < outside.size(); ++i)
        short_out.push_back({outside[i], outside[i + 1]});
    time_seg_far("seg_far @ interior(seg)", short_in);
    time_seg_far("seg_far @ outside(seg)", short_out);
}

// ---------------------------------------------------------------------------
// (Q3) Are foreign pours on OTHER layers still obstacles -- and still costly?
//
// The obstacles phase pushes every foreign PlaneZone regardless of layer
// (layer_match is only consulted at query time, after the branch decision). The
// bases phase then emits polygon vertex candidates from ALL layers, and the
// nodes phase probes every base on every layer. This variant isolates that by
// dropping exactly the planes whose layer differs from the task's layer.
// ---------------------------------------------------------------------------
struct LayerPourCensus {
    std::size_t layer = 0, planes = 0, verts = 0, big = 0, big_verts = 0;
};

static std::vector<LayerPourCensus> planes_per_layer(const Board& b) {
    std::vector<LayerPourCensus> out;
    for (const auto& l : b.layers) {
        LayerPourCensus c;
        c.layer = l.id;
        for (const auto& z : b.planes) {
            if (z.layer != l.id) continue;
            ++c.planes;
            c.verts += z.poly.size();
            if (z.poly.size() > 5000) {
                ++c.big;
                c.big_verts += z.poly.size();
            }
        }
        out.push_back(c);
    }
    return out;
}

static Board keep_planes_on_layer(const Board& b, LayerId layer) {
    Board o = b;
    std::vector<PlaneZone> keep;
    for (const auto& z : o.planes)
        if (z.layer == layer) keep.push_back(z);
    o.planes = std::move(keep);
    return o;
}

// ---------------------------------------------------------------------------
// One measured configuration: run every task on one board, report the delta.
// ---------------------------------------------------------------------------
struct RunResult {
    std::size_t builds = 0;
    double wall_ms = 0;
    Phases d;
};

static RunResult run_batch(const Board& board, const RuleResolver& resolver, NetId dummy_net,
                           const std::vector<TaskSpec>& tasks, std::size_t task_limit,
                           const std::vector<Board>& window_boards,
                           const SparseGraphBudget& budget, const ElectricalContext& ctx,
                           double max_seconds, bool verbose_per_task) {
    (void)dummy_net;
    RunResult r;
    const clk::time_point t_wall = clk::now();
    const Phases before = snap();
    for (const auto& t : tasks) {
        if (r.builds >= task_limit) break;
        if (ms_since(t_wall) > max_seconds * 1000.0) break;
        const Board& b = (t.window_board >= 0)
                             ? window_boards[static_cast<std::size_t>(t.window_board)]
                             : board;
        const Phases b0 = snap();
        const clk::time_point tb = clk::now();
        SparseRoutingGraph g = SparseRoutingGraph::build_multi(
            b, resolver, t.net, t.src, t.src_layer, t.dsts, t.width_nm, ctx,
            /*clip_path=*/nullptr, /*clip_half_width_nm=*/0, budget, /*exempt_net=*/-1);
        const double one_ms = ms_since(tb);
        const Phases d1 = sub(snap(), b0);
        ++r.builds;
        if (verbose_per_task) {
            std::printf("      %-30s span=%7.2fmm dsts=%-2zu obs=%-4d nodes=%-4d edges=%-5d "
                        "| obs=%6.1f bases=%6.1f nodes=%7.1f edges=%8.1f via=%6.1f fin=%5.1f "
                        "| a/k/v=%lld/%lld/%lld | wall=%7.1fms\n",
                        t.label.c_str(), nm_to_mm(t.span_nm), t.dsts.size(),
                        g.stats().obstacle_count, g.stats().node_count, g.stats().edge_count,
                        ms(d1.obstacles), ms(d1.bases), ms(d1.nodes), ms(d1.edges), ms(d1.via),
                        ms(d1.finalize), (long long)d1.aligned, (long long)d1.knn,
                        (long long)d1.via_edges, one_ms);
        }
    }
    r.wall_ms = ms_since(t_wall);
    r.d = sub(snap(), before);
    return r;
}

static void print_header(const char* what) {
    std::printf("\n== %s ==\n", what);
    // All per-phase columns are PER BUILD (batch delta / calls).
    std::printf("%-26s %5s %8s %9s | %8s %8s %8s %8s %8s %7s | %8s %8s | %8s\n", "config",
                "blds", "nodes", "edges", "obs_ms", "base_ms", "node_ms", "edge_ms", "via_ms",
                "fin_ms", "us/node", "us/edge", "wall/bld");
}

static void print_row(const char* tag, const RunResult& r) {
    const double n = r.d.calls > 0 ? static_cast<double>(r.d.calls) : 1.0;
    const double nodes_avg = static_cast<double>(r.d.nodes_total) / n;
    const double edges_avg = static_cast<double>(r.d.edges_total) / n;
    const double us_per_node = r.d.nodes_total > 0
                                   ? ms(r.d.nodes) * 1000.0 / static_cast<double>(r.d.nodes_total)
                                   : 0.0;
    const double us_per_edge = r.d.edges_total > 0
                                   ? ms(r.d.edges) * 1000.0 / static_cast<double>(r.d.edges_total)
                                   : 0.0;
    std::printf("%-26s %5lld %8.1f %9.1f | %8.2f %8.2f %8.2f %8.2f %8.2f %7.2f | %8.1f %8.1f | %8.1f\n",
                tag, (long long)r.d.calls, nodes_avg, edges_avg, ms(r.d.obstacles) / n,
                ms(r.d.bases) / n, ms(r.d.nodes) / n, ms(r.d.edges) / n, ms(r.d.via) / n,
                ms(r.d.finalize) / n, us_per_node, us_per_edge, r.wall_ms / n);
}

static double phase_total_ms(const Phases& d) {
    return ms(d.obstacles + d.bases + d.nodes + d.edges + d.via + d.finalize);
}

static void print_phase_share(const char* tag, const Phases& d) {
    const double tot = phase_total_ms(d);
    if (tot <= 0) return;
    std::printf("    %s phase share: obstacles=%.1f%% bases=%.1f%% nodes=%.1f%% edges=%.1f%% "
                "via=%.1f%% fin=%.1f%% (sum %.0f ms)\n",
                tag, 100.0 * ms(d.obstacles) / tot, 100.0 * ms(d.bases) / tot,
                100.0 * ms(d.nodes) / tot, 100.0 * ms(d.edges) / tot, 100.0 * ms(d.via) / tot,
                100.0 * ms(d.finalize) / tot, tot);
}

int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: %s <board.kicad_pcb>\n", argv[0]);
        return 2;
    }
    ImportResult res;
    try {
        res = import_board_auto(argv[1]);
    } catch (const std::exception& e) {
        std::printf("import failed: %s\n", e.what());
        return 2;
    }
    const Board& board = res.board;
    std::printf("import warnings: %zu\n", res.warnings.size());
    print_shape("FULL board", board);
    print_plane_index_census(board);

    std::vector<RuleResolver> resolver_store;
    resolver_store.push_back(RuleResolver::defaults_for(board));
    RuleResolver& resolver = resolver_store.back();
    resolver.warm_clearance_table();  // engine.cpp:442 does this once before workers
    ElectricalContext ctx;

    // ---- task sets -------------------------------------------------------
    const std::vector<TaskSpec> full_all = make_full_tasks(board, resolver);
    const std::vector<TaskSpec> full_tasks = sample_spread(full_all, 8);
    std::printf("\nfull-board task pool: %zu tasks from %zu nets (span-sorted)\n",
                full_all.size(), board.nets.size());
    {
        std::size_t plane_tasks = 0;
        for (const auto& t : full_all) plane_tasks += t.plane_target ? 1 : 0;
        std::printf("  of which plane-target tasks: %zu\n", plane_tasks);
        std::printf("  sampled %zu tasks:\n", full_tasks.size());
        for (const auto& t : full_tasks)
            std::printf("    %-24s span=%8.2fmm dsts=%zu plane=%d\n", t.label.c_str(),
                        nm_to_mm(t.span_nm), t.dsts.size(), (int)t.plane_target);
    }

    std::vector<Board> window_boards;
    const std::vector<TaskSpec> window_tasks =
        make_window_tasks(board, resolver, ctx, window_boards, 8);
    std::printf("\nwindow (escape-shape) tasks: %zu, window boards built: %zu\n",
                window_tasks.size(), window_boards.size());
    {
        std::size_t with_big = 0;
        std::size_t max_planes = 0, max_poly = 0;
        for (const auto& t : window_tasks) {
            if (t.window_largest_poly > 5000) ++with_big;
            max_planes = std::max(max_planes, t.window_planes);
            max_poly = std::max(max_poly, t.window_largest_poly);
        }
        std::printf("  CLAIM CHECK: windows carrying a >5000-vertex island: %zu of %zu; "
                    "max planes in a window = %zu; max largest-polygon = %zu vertices\n",
                    with_big, window_tasks.size(), max_planes, max_poly);
        for (const auto& t : window_tasks)
            std::printf("    %-28s span=%7.2fmm planes=%-3zu largest_poly=%-6zu\n",
                        t.label.c_str(), nm_to_mm(t.span_nm), t.window_planes,
                        t.window_largest_poly);
    }

    // ---- board variants ---------------------------------------------------
    Board no_big = without_big_pours(board, 5000);
    Board no_planes = without_planes(board);
    std::printf("\n");
    print_shape("FULL (pour removed)", no_big);
    print_shape("FULL (all planes gone)", no_planes);

    std::vector<Board> window_boards_no_big;
    window_boards_no_big.reserve(window_boards.size());
    for (const auto& wb : window_boards) window_boards_no_big.push_back(without_big_pours(wb, 5000));
    std::vector<Board> window_boards_no_planes;
    window_boards_no_planes.reserve(window_boards.size());
    for (const auto& wb : window_boards) window_boards_no_planes.push_back(without_planes(wb));
    {
        std::size_t p = 0, lp = 0;
        for (const auto& wb : window_boards_no_big) {
            const BoardShape s = shape_of(wb);
            p = std::max(p, s.planes);
            lp = std::max(lp, s.largest_poly);
        }
        std::printf("window boards with >5000 islands erased: max planes=%zu max largest_poly=%zu\n",
                    p, lp);
    }

    const std::vector<Board> empty_boards;

    // ---- (1)+(4) default budget, per-task detail --------------------------
    std::printf("\n########## (1) PHASE SPLIT AT DEFAULT BUDGET (384,16) ##########\n");
    std::printf("  per-build detail, FULL board:\n");
    const SparseGraphBudget def = SparseGraphBudget::defaults();
    RunResult full_def = run_batch(board, resolver, -1, full_tasks, full_tasks.size(),
                                   empty_boards, def, ctx, 600.0, true);
    print_header("FULL default 384/16");
    print_row("FULL 384/16", full_def);
    {
        const double n = full_def.d.calls > 0 ? (double)full_def.d.calls : 1.0;
        std::printf("    edge source split per build: aligned=%.1f knn=%.1f via=%.1f\n",
                    (double)full_def.d.aligned / n, (double)full_def.d.knn / n,
                    (double)full_def.d.via_edges / n);
        print_phase_share("FULL", full_def.d);
    }

    // (Q1) edge multiplicity census on the same production-budget builds.
    std::printf("\n  (Q1) EDGE MULTIPLICITY CENSUS (production budget, full board):\n");
    {
        SparseGraphBudget b = def;
        b.k_nearest = 24;  // mlx's configuration: 17,942 knn edges / 359 nodes
        EdgeCensus tot;
        std::int64_t tot_knn = 0, tot_aligned = 0, tot_via = 0;
        std::size_t builds = 0;
        for (const auto& t : full_tasks) {
            const Phases b0 = snap();
            const clk::time_point tb = clk::now();
            SparseRoutingGraph g = SparseRoutingGraph::build_multi(
                board, resolver, t.net, t.src, t.src_layer, t.dsts, t.width_nm, ctx, nullptr, 0,
                b, -1);
            const double one_ms = ms_since(tb);
            const Phases d1 = sub(snap(), b0);
            const EdgeCensus c = census_graph(g);
            ++builds;
            tot.nodes += c.nodes;
            tot.edges += c.edges;
            tot.via += c.via;
            tot.nonvia_edges += c.nonvia_edges;
            tot.directed_pairs += c.directed_pairs;
            tot.unordered_pairs += c.unordered_pairs;
            tot.mult1 += c.mult1;
            tot.mult2 += c.mult2;
            tot.mult3 += c.mult3;
            tot.mult_more += c.mult_more;
            tot.aligned_dest += c.aligned_dest;
            tot.diag_dest += c.diag_dest;
            tot_knn += d1.knn;
            tot_aligned += d1.aligned;
            tot_via += d1.via_edges;
            std::printf("    %-30s nodes=%-4zu edges=%-6zu (%.1f/node) pairs=%-5zu "
                        "mult1=%-4zu mult2=%-4zu mult3=%-4zu knn=%lld wall=%.0fms\n",
                        t.label.c_str(), c.nodes, c.edges,
                        c.nodes ? (double)c.edges / (double)c.nodes : 0.0, c.directed_pairs,
                        c.mult1, c.mult2, c.mult3, (long long)d1.knn, one_ms);
            (void)tot_via;
        }
        std::printf("    TOTAL over %zu builds (k_nearest=24):\n", builds);
        print_edge_census("census", tot, tot_knn, tot_aligned, 24.0);
        const double nb = builds > 0 ? (double)builds : 1.0;
        std::printf("    knn counter=%.1f EDGES/build for %.1f nodes -> %.1f knn edges/node; "
                    "distinct pairs/node=%.1f vs k=24 (%.0f%%)\n",
                    (double)tot_knn / nb, (double)tot.nodes / nb,
                    tot.nodes > 0 ? (double)tot_knn / (double)tot.nodes : 0.0,
                    tot.nodes > 0 ? (double)tot.directed_pairs / (double)tot.nodes : 0.0,
                    tot.nodes > 0 ? 100.0 * (double)tot.directed_pairs / (double)tot.nodes / 24.0
                                  : 0.0);
    }

    std::printf("\n  per-build detail, WINDOW board (escape shape):\n");
    RunResult win_def = run_batch(board, resolver, -1, window_tasks, window_tasks.size(),
                                  window_boards, def, ctx, 600.0, true);
    print_header("WINDOW default 384/16");
    print_row("WINDOW 384/16", win_def);
    {
        const double n = win_def.d.calls > 0 ? (double)win_def.d.calls : 1.0;
        std::printf("    edge source split per build: aligned=%.1f knn=%.1f via=%.1f\n",
                    (double)win_def.d.aligned / n, (double)win_def.d.knn / n,
                    (double)win_def.d.via_edges / n);
    }

    // ---- (2) budget sweep -------------------------------------------------
    std::printf("\n########## (2) BUDGET SCALING ##########\n");
    struct Cfg {
        const char* tag;
        std::size_t max_bases;
        int k;
        std::size_t limit;
    };
    const Cfg cfgs[] = {
        {"384/16", 384, 16, 8}, {"384/8", 384, 8, 8}, {"128/16", 128, 16, 8},
        {"128/8", 128, 8, 8},   {"64/8", 64, 8, 8},    {"2048/64", 2048, 64, 2},
    };

    print_header("FULL budget sweep");
    for (const auto& c : cfgs) {
        SparseGraphBudget b;
        b.max_bases = c.max_bases;
        b.k_nearest = c.k;
        const RunResult r = run_batch(board, resolver, -1, full_tasks, c.limit, empty_boards, b,
                                      ctx, 180.0, false);
        char tag[64];
        std::snprintf(tag, sizeof(tag), "FULL %s", c.tag);
        print_row(tag, r);
    }

    print_header("WINDOW budget sweep");
    for (const auto& c : cfgs) {
        SparseGraphBudget b;
        b.max_bases = c.max_bases;
        b.k_nearest = c.k;
        const RunResult r = run_batch(board, resolver, -1, window_tasks, c.limit, window_boards, b,
                                      ctx, 180.0, false);
        char tag[64];
        std::snprintf(tag, sizeof(tag), "WINDOW %s", c.tag);
        print_row(tag, r);
    }

    // ---- (3) pour contribution -------------------------------------------
    std::printf("\n########## (3) POUR CONTRIBUTION (default budget 384/16) ##########\n");
    print_header("variant");
    {
        const RunResult r = run_batch(no_big, resolver, -1, full_tasks, full_tasks.size(),
                                      empty_boards, def, ctx, 600.0, false);
        print_row("FULL pour>5000 removed", r);
        const double n = r.d.calls > 0 ? (double)r.d.calls : 1.0;
        std::printf("    edge source split per build: aligned=%.1f knn=%.1f via=%.1f\n",
                    (double)r.d.aligned / n, (double)r.d.knn / n, (double)r.d.via_edges / n);
    }
    {
        const RunResult r = run_batch(no_planes, resolver, -1, full_tasks, full_tasks.size(),
                                      empty_boards, def, ctx, 600.0, false);
        print_row("FULL no planes at all", r);
        const double n = r.d.calls > 0 ? (double)r.d.calls : 1.0;
        std::printf("    edge source split per build: aligned=%.1f knn=%.1f via=%.1f\n",
                    (double)r.d.aligned / n, (double)r.d.knn / n, (double)r.d.via_edges / n);
    }
    {
        const RunResult r = run_batch(board, resolver, -1, window_tasks, window_tasks.size(),
                                      window_boards_no_big, def, ctx, 600.0, false);
        print_row("WINDOW pour>5000 removed", r);
    }
    {
        const RunResult r = run_batch(board, resolver, -1, window_tasks, window_tasks.size(),
                                      window_boards_no_planes, def, ctx, 600.0, false);
        print_row("WINDOW no planes at all", r);
    }

    // ---- (Q2) plane predicate microbenchmark ------------------------------
    std::printf("\n########## (Q2) PLANE PREDICATE COST ON THE REAL POUR ##########\n");
    bench_plane_queries(board);

    // ---- (Q3) are other-layer pours still obstacles / still costly? -------
    std::printf("\n########## (Q3) FOREIGN POURS ON OTHER LAYERS ##########\n");
    {
        const std::vector<LayerPourCensus> per = planes_per_layer(board);
        for (const auto& c : per)
            std::printf("  layer %-2zu planes=%-4zu verts=%-6zu >5000: %zu islands/%zu verts\n",
                        c.layer, c.planes, c.verts, c.big, c.big_verts);
        for (const auto& t : full_tasks)
            std::printf("  task %-28s src_layer=%d\n", t.label.c_str(), (int)t.src_layer);

        // Per-task board that keeps ONLY the pours on the task's own layer.
        // obstacles() pushes every foreign PlaneZone regardless of layer, so
        // this isolates how much of bases/nodes/edges the off-layer pours buy.
        std::vector<Board> same_layer_boards;
        std::vector<TaskSpec> same_layer_tasks = full_tasks;
        same_layer_boards.reserve(full_tasks.size());
        for (std::size_t i = 0; i < same_layer_tasks.size(); ++i) {
            same_layer_boards.push_back(keep_planes_on_layer(board, same_layer_tasks[i].src_layer));
            same_layer_tasks[i].window_board = static_cast<int>(i);
        }
        {
            std::size_t maxp = 0, maxv = 0;
            for (const auto& b : same_layer_boards) {
                const BoardShape s = shape_of(b);
                maxp = std::max(maxp, s.planes);
                maxv = std::max(maxv, s.largest_poly);
            }
            std::printf("  same-layer-only variants: max planes=%zu max largest_poly=%zu\n", maxp,
                        maxv);
        }
        print_header("other-layer pours");
        {
            const RunResult r = run_batch(board, resolver, -1, full_tasks, full_tasks.size(),
                                          empty_boards, def, ctx, 600.0, false);
            print_row("FULL all layers' pours", r);
        }
        {
            const RunResult r = run_batch(board, resolver, -1, same_layer_tasks,
                                          same_layer_tasks.size(), same_layer_boards, def, ctx,
                                          600.0, false);
            print_row("FULL own-layer pours only", r);
            print_phase_share("own-layer", r.d);
            const double n = r.d.calls > 0 ? (double)r.d.calls : 1.0;
            std::printf("    edge source split per build: aligned=%.1f knn=%.1f via=%.1f\n",
                        (double)r.d.aligned / n, (double)r.d.knn / n, (double)r.d.via_edges / n);
        }
        print_row("FULL 384/16 (reference)", full_def);
        print_phase_share("all-layers", full_def.d);
    }

    // ---- (3b) is it the VERTEX COUNT or merely the plane's presence? ------
    // bbox-ified pours keep an obstacle of the same extent but 4 vertices;
    // decimated pours keep a coarse (approximate) outline at ~512 vertices.
    // Both are COST probes: they change legality, so nodes/edges move too.
    std::printf("\n########## (3b) VERTEX COUNT vs PLANE PRESENCE (full, 384/16) ##########\n");
    print_header("variant");
    {
        const Board bb = with_pours_as_bbox(board, 5000);
        print_shape("  bbox-ified pours", bb);
        const RunResult r = run_batch(bb, resolver, -1, full_tasks, full_tasks.size(),
                                      empty_boards, def, ctx, 600.0, false);
        print_row("FULL pours as bbox(4v)", r);
    }
    {
        const Board dec = with_decimated_pours(board, 5000, 512);
        print_shape("  decimated pours", dec);
        print_plane_index_census(dec);
        const RunResult r = run_batch(dec, resolver, -1, full_tasks, full_tasks.size(),
                                      empty_boards, def, ctx, 600.0, false);
        print_row("FULL pours decimated 512v", r);
    }
    {
        const Board dec = with_decimated_pours(board, 5000, 4096);
        print_shape("  decimated pours 4096v", dec);
        const RunResult r = run_batch(dec, resolver, -1, full_tasks, full_tasks.size(),
                                      empty_boards, def, ctx, 600.0, false);
        print_row("FULL pours decimated 4096v", r);
    }

    // ---- summary: what is the per-build time made of? ---------------------
    std::printf("\n########## SUMMARY ##########\n");
    {
        const double n = full_def.d.calls > 0 ? (double)full_def.d.calls : 1.0;
        const double total = ms(full_def.d.obstacles + full_def.d.bases + full_def.d.nodes +
                                full_def.d.edges + full_def.d.via + full_def.d.finalize) / n;
        std::printf("FULL default: %.1f ms/build (%.0f nodes, %.0f edges, %.1f us/edge, %.1f us/node)\n",
                    total, (double)full_def.d.nodes_total / n,
                    (double)full_def.d.edges_total / n,
                    (double)full_def.d.edges_total > 0
                        ? ms(full_def.d.edges) * 1000.0 / (double)full_def.d.edges_total
                        : 0.0,
                    (double)full_def.d.nodes_total > 0
                        ? ms(full_def.d.nodes) * 1000.0 / (double)full_def.d.nodes_total
                        : 0.0);
    }
    {
        const double n = win_def.d.calls > 0 ? (double)win_def.d.calls : 1.0;
        const double total = ms(win_def.d.obstacles + win_def.d.bases + win_def.d.nodes +
                                win_def.d.edges + win_def.d.via + win_def.d.finalize) / n;
        std::printf("WINDOW default: %.1f ms/build (%.0f nodes, %.0f edges, %.1f us/edge)\n", total,
                    (double)win_def.d.nodes_total / n, (double)win_def.d.edges_total / n,
                    (double)win_def.d.edges_total > 0
                        ? ms(win_def.d.edges) * 1000.0 / (double)win_def.d.edges_total
                        : 0.0);
    }
    return 0;
}
