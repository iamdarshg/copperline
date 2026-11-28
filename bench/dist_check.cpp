// Validate the indexed plane distance predicates against their linear twins.
// HARD equivalence gate: a mismatch means the index silently accepts illegal
// copper (clearance) or rejects legal copper.
//
// Ordered LARGEST pour first: the board-covering pour is where the index is the
// hot path in production and where a wrong ring-expansion bound would show up.
// The linear twins walk every polygon vertex (~1.7 ms per call on the 17k-vertex
// pour), so the combo set shrinks with pour size and a wall-clock budget bounds
// the whole run. Progress lines make a truncated run obvious.
//
// usage: dist_check <board.kicad_pcb> [budget_seconds]
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <vector>

#include "router/board.h"

using namespace copperline;

int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: %s <board.kicad_pcb> [budget_seconds]\n", argv[0]);
        return 2;
    }
    const double budget_s = argc > 2 ? std::atof(argv[2]) : 60.0;
    ImportResult res;
    try {
        res = import_board_auto(argv[1]);
    } catch (const std::exception& e) {
        std::printf("import failed: %s\n", e.what());
        return 2;
    }
    const Board& board = res.board;
    std::printf("planes=%zu budget_s=%.1f\n", board.planes.size(), budget_s);

    long long rect_tested = 0, rect_bad = 0;
    long long hits_tested = 0, hits_bad = 0;
    long long seg_tested = 0, seg_bad = 0;
    long long pt_tested = 0, pt_bad = 0;
    long long pours_checked = 0, pours_skipped = 0;

    struct Job { const PlaneZone* z; long long n; };
    std::vector<Job> jobs;
    for (const auto& z : board.planes) {
        if (z.index_ptr() == nullptr || z.poly.size() < 3) continue;
        jobs.push_back(Job{&z, (long long)z.poly.size()});
    }
    std::stable_sort(jobs.begin(), jobs.end(),
                     [](const Job& a, const Job& b) { return a.n > b.n; });

    const auto t0 = std::chrono::steady_clock::now();
    auto elapsed = [&]() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    };

    for (std::size_t ji = 0; ji < jobs.size(); ++ji) {
        const PlaneZone& z = *jobs[ji].z;
        const long long n = jobs[ji].n;
        const PlaneIndex* idx = z.index_ptr();
        const Rect bb = z.bounds();
        const std::vector<Point>& poly = z.poly;
        const double left = budget_s - elapsed();
        if (left <= 0.0) { pours_skipped = (long long)(jobs.size() - ji); break; }
        // Cheap pours get the full combo set; expensive ones get a reduced one.
        const bool big = n > 2000;
        const Coord sizes[2] = {mm_to_nm(0.4), mm_to_nm(2.0)};
        const int n_sizes = big ? 1 : 2;
        const Coord offs_small[5] = {0, mm_to_nm(0.05), mm_to_nm(0.15), mm_to_nm(0.4),
                                    mm_to_nm(1.2)};
        const Coord offs_big[3] = {0, mm_to_nm(0.05), mm_to_nm(0.3)};
        const Coord* offs = big ? offs_big : offs_small;
        const int n_offs = big ? 3 : 5;
        const int n_pos = big ? 1 : 2;
        const double combos = (double)n_sizes * n_offs * 2 * n_pos;
        // ~4 linear calls per combo, each ~n*25ns.
        const double per_combo_s = 4.0 * (double)n * 25e-9;
        const long long affordable =
            (long long)std::max(1.0, (left * 0.6) / (per_combo_s * combos));
        const long long want = std::max<long long>(2, std::min<long long>(affordable, 2000));
        const long long stride = std::max<long long>(1, n / want);

        for (long long i = 0; i < n; i += stride) {
            const Point a = poly[(std::size_t)i];
            const Point b = poly[(std::size_t)((i + 1) % n)];
            const Point mid{(a.x + b.x) / 2, (a.y + b.y) / 2};
            const long double dx = (long double)b.x - (long double)a.x;
            const long double dy = (long double)b.y - (long double)a.y;
            const long double len = std::sqrt(dx * dx + dy * dy);
            const long double ux = len > 0 ? dy / len : 1.0L;
            const long double uy = len > 0 ? -dx / len : 0.0L;
            for (int oi = 0; oi < n_offs; ++oi) {
                const Coord o = offs[oi];
                for (int sgn = -1; sgn <= 1; sgn += 2) {
                    const Coord px = a.x + (Coord)std::llround(ux * (long double)o * sgn);
                    const Coord py = a.y + (Coord)std::llround(uy * (long double)o * sgn);
                    const Coord qx = mid.x + (Coord)std::llround(ux * (long double)o * sgn);
                    const Coord qy = mid.y + (Coord)std::llround(uy * (long double)o * sgn);
                    for (int si = 0; si < n_sizes; ++si) {
                        const Coord sz = sizes[si];
                        for (int which = 0; which < n_pos; ++which) {
                            const Coord x = which ? qx : px;
                            const Coord y = which ? qy : py;
                            {
                                const Rect r{x, y, x + sz, y + sz};
                                const __int128 lin = plane_rect_poly_dist2(r, poly, &bb);
                                const __int128 fast = plane_index_rect_dist2(*idx, poly, r);
                                ++rect_tested;
                                if (lin != fast && ++rect_bad <= 8)
                                    std::printf("RECT BAD net=%d L%d lin=%lld fast=%lld at %lld,%lld sz=%lld\n",
                                                (int)z.net, (int)z.layer, (long long)lin,
                                                (long long)fast, (long long)x, (long long)y,
                                                (long long)sz);
                            }
                            {
                                const Rect r{x, y, x + sz, y + sz};
                                const bool lh = plane_rect_hits_poly(r, poly, &bb);
                                const bool fh = plane_index_rect_hits(*idx, poly, r);
                                ++hits_tested;
                                if (lh != fh && ++hits_bad <= 8)
                                    std::printf("HITS BAD net=%d L%d lin=%d fast=%d at %lld,%lld sz=%lld\n",
                                                (int)z.net, (int)z.layer, (int)lh, (int)fh,
                                                (long long)x, (long long)y, (long long)sz);
                            }
                            {
                                const Segment s{{x - sz, y}, {x + sz, y + sz}};
                                const __int128 ls = plane_seg_poly_dist2(s, poly, &bb);
                                const __int128 fs = plane_index_seg_dist2(*idx, poly, s);
                                ++seg_tested;
                                if (ls != fs && ++seg_bad <= 8)
                                    std::printf("SEG BAD net=%d L%d lin=%lld fast=%lld at %lld,%lld\n",
                                                (int)z.net, (int)z.layer, (long long)ls,
                                                (long long)fs, (long long)x, (long long)y);
                            }
                            {
                                const Point p{x, y};
                                const __int128 lp =
                                    plane_seg_poly_dist2(Segment{p, p}, poly, &bb);
                                const __int128 fp = plane_index_point_dist2(*idx, poly, p);
                                ++pt_tested;
                                if (lp != fp && ++pt_bad <= 8)
                                    std::printf("PT BAD net=%d L%d lin=%lld fast=%lld at %lld,%lld\n",
                                                (int)z.net, (int)z.layer, (long long)lp,
                                                (long long)fp, (long long)x, (long long)y);
                            }
                        }
                    }
                }
            }
        }
        ++pours_checked;
        if (big || (ji % 50) == 0)
            std::printf("  pour %zu/%zu n=%lld stride=%lld bad=%lld/%lld/%lld/%lld t=%.1fs\n",
                        ji + 1, jobs.size(), n, stride, rect_bad, hits_bad, seg_bad,
                        pt_bad, elapsed());
    }
    std::printf("pours_checked=%lld skipped=%lld elapsed=%.1fs\n", pours_checked,
                pours_skipped, elapsed());
    std::printf("rect tested=%lld bad=%lld\n", rect_tested, rect_bad);
    std::printf("hits tested=%lld bad=%lld\n", hits_tested, hits_bad);
    std::printf("seg  tested=%lld bad=%lld\n", seg_tested, seg_bad);
    std::printf("pt   tested=%lld bad=%lld\n", pt_tested, pt_bad);
    const long long total_bad = rect_bad + hits_bad + seg_bad + pt_bad;
    std::printf("%s\n", total_bad == 0 ? "DIST EQUIVALENCE OK" : "DIST EQUIVALENCE FAILED");
    return total_bad == 0 ? 0 : 1;
}
