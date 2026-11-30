// Copperline: BoardVerifier.
//
// Independently derives connectivity and legality from actual committed
// geometry (pads + traces + vias). It shares the RuleResolver's rule set but
// never the engine's search state, so a green verify means the copper itself
// is legal, not merely that the router believed it was.
#pragma once

#include <string>
#include <vector>

#include "router/board.h"
#include "router/json.h"
#include "router/rules.h"

namespace copperline {

struct Violation {
    // clearance | width | via_current | via_class | connectivity(blocked pad
    // reported as unconnected instead) | off_board | overlap
    std::string type;
    NetId net_a = -1;
    NetId net_b = -1;
    std::string rule;    // rule source, e.g. "voltage_table"
    std::string detail;  // human sentence; machines use the other fields
    double x_mm = 0;     // representative location
    double y_mm = 0;
    LayerId layer = 0;
};

struct Unconnected {
    NetId net = -1;
    std::string net_name;
    TermId terminal = -1;
    std::string component;
    std::string pin;
};

// Issue #54: per-net island decomposition.
//
// The unconnected rows below name two ARBITRARY representatives of a net, not
// the location of the break. On real boards that sends a repair pass at a pair
// that is already electrically joined -- measured on a 140 x 100 mm 4-layer
// board, six residual rows all had both DRC-named items inside the SAME
// island, and fifteen repair topologies were then tried against a pair that
// needed no repair.
//
// These structures expose the island structure directly so a repair pass can
// target the closest CROSS-island pair instead. Distances are EDGE distances,
// i.e. half-widths already subtracted, because two 0.25 mm tracks whose
// centrelines are 0.0018 mm apart are one island while a centreline-only
// metric calls them a 0.003 mm gap.
struct IslandItem {
    std::string kind;  // "trace" | "pad" | "via" | "pour"
    std::string desc;  // e.g. "trace 0.25mm", "pad U1.4", "via 0.60/0.30"
    double x_mm = 0;
    double y_mm = 0;
};

struct NetIsland {
    int index = 0;      // 0-based within its net
    int item_count = 0;
    int pad_count = 0;
    std::vector<std::string> pads;  // "U1.4", ... (empty when none)
};

// Closest approach between two different islands of one net.
struct CrossIslandGap {
    bool valid = false;
    int island_a = -1;
    int island_b = -1;
    IslandItem item_a;
    IslandItem item_b;
    double gap_mm = 0.0;  // edge-to-edge; may be 0 when islands overlap
    double x_mm = 0.0;    // midpoint of the closest approach
    double y_mm = 0.0;
    // The foreign object sitting in the straight line between them, when one
    // was found within the required clearance. Without this a rejected
    // candidate and a mis-modelled candidate look identical.
    bool has_blocker = false;
    std::string blocker;  // e.g. "trace /GND 0.25mm", "pad U3.2", "pour 41"
    NetId blocker_net = -1;
    std::string blocker_net_name;
    double blocker_gap_mm = 0.0;
    double blocker_shortfall_mm = 0.0;  // required - measured, when > 0
};

struct NetIslands {
    NetId net = -1;
    std::string net_name;
    int island_count = 0;
    std::vector<NetIsland> islands;
    // Closest cross-island pair overall.
    CrossIslandGap closest;
    // Closest cross-island pair where BOTH sides contain a pad -- the pair a
    // repair pass should prefer, since joining two bare trace stubs can leave
    // the net still split at the pads.
    CrossIslandGap closest_with_pads;
    // True when the island count exceeded the pairwise budget, so `closest`
    // was computed from the largest island only.
    bool pairs_truncated = false;
};

struct PairVerifyDetail {
// Issue #13: independent pair-aware measurement from committed copper.
// The verifier never trusts router metadata (corridor tasks, materializer
// reports). For each declared DiffPair it derives, from traces/vias/pads
// only: total length per member (integer-rounded Euclidean), skew =
// |len(P)-len(N)|, minimum edge gap over coupled sections (exact integer
// math, arbitrary-angle aware), compatible-layer use, paired-via
// count/style/span symmetry and one-member-only detection.
    int pair_id = -1;
    std::string name;
    NetId net_p = -1;
    NetId net_n = -1;
    std::string net_p_name;
    std::string net_n_name;
    double length_p_mm = 0.0;
    double length_n_mm = 0.0;
    double skew_mm = 0.0;
    double worst_gap_err_mm = 0.0;
    bool has_gap_location = false;
    double gap_x_mm = 0.0;
    double gap_y_mm = 0.0;
    LayerId gap_layer = 0;
    int vias_p = 0;
    int vias_n = 0;
    int via_pairs = 0;
    // "" when symmetric; otherwise "count:.." | "span:.." | "style:..".
    std::string via_mismatch;
    // "OK" | "INVALID:<reason>" | combined "+" of
    // ONE_SIDED | LAYER_MISMATCH | GAP_VIOLATION[:too_close|:too_far] |
    // SKEW_EXCEEDED | VIA_MISMATCH:<detail>.
    std::string status = "OK";
    bool ok = true;
    JsonValue to_json() const;
};

struct VerifyResult {
    bool ok = false;  // connected && no violations
    bool connected = false;
    bool legal = false;
    std::vector<Unconnected> unconnected;
    std::vector<Violation> violations;
    std::vector<PairVerifyDetail> pairs;
    // Issue #54: only populated for nets that actually split into >1 island.
    std::vector<NetIslands> island_nets;
    JsonValue to_json() const;
};

class BoardVerifier {
  public:
    VerifyResult verify(const Board& board, const RuleResolver& resolver,
                        const ElectricalContext& ctx) const;
    // S3 scoped fast-reject: true means a DEFINITE violation exists among
    // `net`'s copper near `area` (width, off-board, keepout, foreign
    // clearance via the exact full-verify predicates), so the caller may
    // revert without a full verify. False means "unknown" — the caller must
    // still run the FINAL full verify. Never a false positive: every
    // reported hit would also fail verify(). Connectivity, impedance, via
    // current and pair checks stay full-verify-only.
    bool has_local_violation(const Board& board, const RuleResolver& resolver,
                             const ElectricalContext& ctx, NetId net,
                             const Rect& area) const;
};

}  // namespace copperline
