// Read-only sizeof/ROI probe. Compiles a standalone translation unit that only
// includes the router headers; it does NOT touch build/ and does NOT link the
// router. Purpose: replace guessed bytes-per-element with measured values.
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "router/board.h"
#include "router/impact.h"
#include "router/parallel.h"
#include "router/recovery.h"
#include "router/route_tree.h"
#include "router/sparse_graph.h"

using namespace copperline;

template <typename T>
static void p(const char* name) {
    std::printf("%-28s %5zu\n", name, sizeof(T));
}

int main() {
    std::printf("--- copper / board ---\n");
    p<Point>("Point");
    p<Rect>("Rect");
    p<Segment>("Segment");
    p<TraceSeg>("TraceSeg");
    p<Via>("Via");
    p<Terminal>("Terminal");
    p<Keepout>("Keepout");
    p<NetInfo>("NetInfo");
    p<ConnectionTask>("ConnectionTask");
    p<Corridor>("Corridor");

    std::printf("--- sparse graph ---\n");
    p<SparseNode>("SparseNode");
    p<SparseEdge>("SparseEdge");
    p<SparseRejectedProbe>("SparseRejectedProbe");
    p<FrontierBlockerStat>("FrontierBlockerStat");
    p<HierarchyDiag>("HierarchyDiag");
    p<SparseTarget>("SparseTarget");

    std::printf("--- engine / recovery ---\n");
    p<CandidateRoute>("CandidateRoute");
    p<BlockerHit>("BlockerHit");
    p<OwnedRoute>("OwnedRoute");
    p<BranchResult>("BranchResult");
    p<RipupMove>("RipupMove");
    p<MultiPlyBeamNode>("MultiPlyBeamNode");
    p<ImpactScore>("ImpactScore");  // from router/impact.h

    std::printf("--- container overheads ---\n");
    p<std::vector<int>>("vector<int> (empty)");
    p<std::vector<SparseEdge>>("vector<SparseEdge> (empty)");
    p<std::vector<SparseRejectedProbe>>("vector<SRejProbe> (empty)");
    p<std::map<LayerId, int>>("map<LayerId,int> (empty)");
    p<std::string>("std::string (empty)");

    std::printf("\n--- derived per-task / per-subsystem ---\n");
    // A 4-layer graph build: nodes ~= bases * layers (via layer copies)
    const std::size_t nodes = 506322;      // gb_nodes_total / gb_calls measured
    const std::size_t edges = 31245615;    // gb_edges_total / gb_calls measured
    const std::size_t calls = 1097;
    std::printf("measured gb_nodes_total=%zu gb_edges_total=%zu gb_calls=%zu\n", nodes,
                edges, calls);
    std::printf("avg per build: nodes=%zu edges=%zu\n", nodes / calls, edges / calls);
    return 0;
}
