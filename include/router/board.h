// Copperline: board data model and format importers.
//
// A Board is the single in-memory representation every importer targets:
// native JSON (authoritative schema), KiCad .kicad_pcb (phase 1 ingest),
// with Specctra DSN / SES / IPC-2581 reserved for Prompt 5 behind the same
// Importer interface. All coordinates are integer nanometres.
#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "router/geometry.h"
#include "router/json.h"

namespace copperline {

struct Layer {
    LayerId id = 0;
    std::string name;
    // Preferred routing direction / cost bias (phase 1: informational).
    bool preferred_horizontal = false;
    double cost_multiplier = 1.0;
    // Copper weight in oz (< 0 = inherit board default). 1 oz ~ 35 um.
    // Used by the ampacity width model (issue #7).
    double copper_weight_oz = -1.0;
    // Stackup position for the ampacity model: inner layers use the
    // internal (derated) IPC-2221 constant. Explicit override wins;
    // otherwise outer layers of the stackup count as external.
    bool has_internal_flag = false;
    bool is_internal = false;
    // ---- Issue #11: stackup metadata for impedance-aware routing ----
    // layer_type is "signal" (routable) or "plane" (reference copper).
    std::string layer_type = "signal";
    // Height to the reference plane (dielectric thickness). has_* false =
    // unspecified, in which case the layer is ineligible for impedance
    // solving (the router falls back to current-aware widths).
    bool has_dielectric_thickness = false;
    Coord dielectric_thickness_nm = 0;
    bool has_dielectric_er = false;
    double dielectric_er = 0.0;  // relative permittivity (e.g. FR-4 ~= 4.4)
    // Reference-plane identity: which layer is the impedance reference.
    // kAllLayers (-1) = unspecified (any plane; no preference penalty).
    bool has_ref_plane = false;
    LayerId ref_plane_layer = kAllLayers;
    // Explicit foil thickness override (integer nm). When unset the foil is
    // derived from copper_weight_oz (1 oz ~= 34.8 um).
    bool has_copper_thickness = false;
    Coord copper_thickness_nm = 0;
    // Per-layer estimator override: "" = auto (outer -> microstrip, inner ->
    // stripline), else "microstrip" | "stripline".
    std::string impedance_model;
    // Specctra/Altium layer hints imported as SOFT preferences, never DRC:
    // `direction` is the file's verbatim token ("horizontal", "vertical",
    // "45", "in", "out"; empty = any) and `grid_on` records `(grid on|off)`.
    // preferred_horizontal folds horizontal/vertical so the router can bias
    // ordering without ever rejecting a vertical run on a horizontal layer.
    std::string direction;
    bool grid_on = false;
};

// Copper pad shape. The router needs the true shape for DRC parity with real
// boards: modelling a 1.3 mm round pad as a 1.3 mm square makes a diagonal
// neighbour at 1.27 mm pitch look like a 0 mm clearance violation.
enum class PadShape : int {
    kRect = 0,      // axis-aligned (in pad frame) rectangle
    kCircle = 1,    // rotation invariant
    kOval = 2,      // capsule: semicircular ends along the long axis
    kRoundRect = 3, // rectangle with rounded corners (corner_r_nm)
};

struct Terminal {
    TermId id = 0;
    NetId net = -1;
    Point pos{};
    LayerId layer = 0;
    Coord pad_w_nm = 0;  // copper extent of the pad (true size, not inflated)
    Coord pad_h_nm = 0;
    std::string component;  // e.g. "U1"
    std::string pin;        // e.g. "A3"
    // Pad shape fidelity (appended so positional initialisers keep working).
    PadShape shape = PadShape::kRect;
    double rotation_deg = 0.0;  // absolute pad rotation
    Coord corner_r_nm = 0;      // roundrect corner radius
    // Issue #65: drill diameter for a thru-hole pad. Without it the writer
    // emitted `thru_hole` with no `(drill ...)`, which KiCad rejects as
    // "PTH pad hole size must be larger than 0.000004 mm" (padstack_invalid) and
    // "min hole 0.1000 mm; actual 0.0000 mm" (drill_out_of_range) -- 46 errors
    // on the issue #65 board alone. 0 means "no hole" and stays SMD.
    Coord hole_d_nm = 0;
    // Issue #66: a thru-hole pad's drill may be a SLOT, written by KiCad as
    // `(drill oval <w> <h>)`. hole_d_nm keeps the first dimension (the barrel
    // width) so every existing clearance/hole check keeps its meaning, and the
    // extra dimension plus the shape flag are carried separately so the writer
    // can reproduce the slot instead of emitting a circular hole.
    //
    // Without this a `(drill oval 0.8 1.2)` pad exported as `(drill 0.8)`: the
    // slot length and its orientation are gone, which makes connector and
    // mechanical pads unbuildable even though the barrel itself survives.
    bool hole_is_slot = false;   // true when the authored drill was `oval`
    Coord hole_h_nm = 0;         // second dimension; equals hole_d_nm when round
    // KiCad `(zone_connect N)` on a PAD: how the pour attaches to it.
    // 0 = inherit default, 1 = thermal relief (spokes), 2 = SOLID (poured
    // through, no spokes). This is a PAD property, not a zone one -- verified by
    // block-walking both real boards: 6/6 and 10/10 occurrences sit inside
    // `(pad ...)` and none inside `(zone ...)`.
    //
    // It matters because a heatsink pad authored SOLID and re-emitted as thermal
    // relief changes which pads the pour actually reaches after KiCad refills.
    // Measured: every authored value was dropped, exporting as 0.
    int copper_mode = 0;
    // KiCad `(property pad_prop_heatsink)`: marks a pad as a heatsink land so the
    // GUI/DRC treat it as thermal copper rather than a normal terminal. It is
    // metadata (not geometry) and was dropped on every round trip.
    bool pad_is_heatsink = false;
    // Authored pad PLATING: KiCad `np_thru_hole` is a non-plated hole, and its
    // annular ring is zero by definition. The writer used to infer this from
    // geometry (size == drill), which is wrong for a mounting hole that has a
    // real pad larger than its hole: edf-esc H1-H4 are 2.3mm pad / 2.2mm drill,
    // `np_thru_hole` in the source, and came back as plated `thru_hole`, adding
    // 4 `annular_width (min 0.1; actual 0.05)` errors the input never had.
    bool non_plated = false;
    // Conservative axis-aligned bounding box of the true shape (broadphase
    // and legacy callers). Shape starts at the centre; rotation-aware.
    Rect pad_rect() const;
};

struct TraceSeg {
    NetId net = -1;
    LayerId layer = 0;
    Point a{};
    Point b{};
    Coord width_nm = 0;
    // Issue #15/#26: length-tuning tooth. The LengthTuner builds trombone
    // teeth explicitly per the pair/single tuning spec; teeth are
    // intentional skew-compensation jogs that legitimately leave the pair
    // gap band, so the verifier floor-checks them like all copper but
    // exempts them from the coupled-section ceiling. False for all
    // router-placed and imported copper. Native JSON round-trips it;
    // interchange exports (SES/KiCad/Gerber) do not carry it.
    bool tuning_tooth = false;
    Segment segment() const { return {a, b}; }
};

// How KiCad drills a via. Through is the default, so a board that predates
// these flags keeps its meaning and its serialisation is unchanged.
enum class ViaKind : int {
    kThrough = 0,  // plain `(via ...)`: drilled every layer
    kMicro = 1,    // `(via micro ...)`: laser-drilled HDI via
    kBlind = 2,    // `(via blind ...)`: reaches the outer surface only
    kBuried = 3,   // `(via buried ...)`: interior only, both ends inside
};

struct Via {
    NetId net = -1;
    Point pos{};
    LayerId top_layer = 0;
    LayerId bottom_layer = 0;
    Coord outer_d_nm = 0;
    Coord hole_d_nm = 0;
    std::string via_class;  // style name; empty = board default
    // KiCad writes four via forms: plain `(via ...)` (through), `(via micro
    // ...)` (laser HDI), and `(via blind ...)` / `(via buried ...)` for
    // plated blind and buried vias. The distinction is not cosmetic -- it
    // selects which drill and annular floors apply -- and losing it turned
    // every microvia and blind via into a plated through-hole on export,
    // which is a real manufacturability change. Through is the default so
    // boards written before these flags existed keep their meaning.
    ViaKind kind = ViaKind::kThrough;
    bool micro() const { return kind == ViaKind::kMicro; }
    bool blind() const { return kind == ViaKind::kBlind || kind == ViaKind::kBuried; }
};

// Specctra keepout flavours. The file says what is forbidden inside the
// region; enforcement is per-kind instead of "anything here is illegal".
// Conservative by construction: a kind that only names one object type blocks
// that type (a via keepout still leaves wires legal), while the generic
// `keepout` blocks everything.
enum class KeepoutKind {
    kAll = 0,    // generic (keepout ...) - no copper, no pads, no vias
    kWire,       // (wire_keepout ...) - no traces
    kVia,        // (via_keepout ...) - no vias
    kPlace,      // (place_keepout ...) - no component placement
    kBend,       // (bend_keepout ...) - no wire bends
    kElongate,   // (elongate_keepout ...) - no wire elongation
};

struct Keepout {
    Rect rect{};
    LayerId layer = kAllLayers;  // kAllLayers = applies on every layer
    std::string reason;
    KeepoutKind kind = KeepoutKind::kAll;

    // Verifier/router predicates. Wire kinds block copper; the route model has
    // no bend or elongation objects, so those regions are enforced as plain
    // wire keepouts (documented, never silently widened).
    bool keepout_blocks_trace() const {
        return kind == KeepoutKind::kAll || kind == KeepoutKind::kWire ||
               kind == KeepoutKind::kBend || kind == KeepoutKind::kElongate;
    }
    bool keepout_blocks_via() const {
        return kind == KeepoutKind::kAll || kind == KeepoutKind::kVia;
    }
    // Pads are fixed input: only a generic or placement keepout says a pad
    // must not be there.
    bool keepout_blocks_pad() const {
        return kind == KeepoutKind::kAll || kind == KeepoutKind::kPlace;
    }
};

// Serialized name of a keepout kind ("all"/"wire"/"via"/"place"/"bend"/
// "elongate"); used by the JSON bridge and reports.
inline const char* keepout_kind_name(KeepoutKind k) {
    switch (k) {
        case KeepoutKind::kWire:
            return "wire";
        case KeepoutKind::kVia:
            return "via";
        case KeepoutKind::kPlace:
            return "place";
        case KeepoutKind::kBend:
            return "bend";
        case KeepoutKind::kElongate:
            return "elongate";
        case KeepoutKind::kAll:
        default:
            return "all";
    }
}

inline KeepoutKind keepout_kind_from_name(const std::string& s) {
    if (s == "wire") return KeepoutKind::kWire;
    if (s == "via") return KeepoutKind::kVia;
    if (s == "place") return KeepoutKind::kPlace;
    if (s == "bend") return KeepoutKind::kBend;
    if (s == "elongate") return KeepoutKind::kElongate;
    return KeepoutKind::kAll;
}

// Issue #16: declared power-plane / copper-pour zone.
//
// A plane is fixed copper owned by one net on one layer. Terminals of that
// net may terminate directly into the plane (short low-impedance access)
// instead of running point-to-point traces. `island` groups planes of one
// net into electrically connected sets: planes sharing (net, island) are
// declared connected (e.g. stitched pours); different islands are isolated
// unless routed copper visibly bridges them. `routable` marks whether the
// zone may be used as a routing target (false = reference copper only).
struct PlaneIndex;  // board.cpp: uniform-grid acceleration over poly edges

// Built once per polygon by PlaneZone::refresh_bounds(); shared by every copy.
std::shared_ptr<const PlaneIndex> build_plane_index(const std::vector<Point>& poly,
                                                    const Rect& bounds);

struct PlaneZone {
    int id = -1;
    NetId net = -1;
    LayerId layer = 0;
    std::vector<Point> poly;  // integer-nm polygon, >= 3 points
    int island = 0;
    bool routable = true;
    // KiCad zone attributes the writer must reproduce. Neither is consulted by
    // the router (every pour is treated as declared copper), but dropping them
    // changes the board KiCad re-fills from.
    //
    //   priority      higher wins where two zones overlap. The writer emitted
    //                 none, so every zone landed at the implicit 0 and same-net
    //                 overlapping zones became a hard DRC error
    //                 ("zones_intersect"). Measured: 5 authored priorities per
    //                 board exported as 0.
    int priority = 0;
    // KiCad zone `(connect_pads ...)`: which pads the pour bonds to.
    //   "yes"          every pad of this net connects (the common authored form)
    //   "thru_hole_only"
    //   "no"           pads are NOT connected to the pour
    // The writer used to emit `(connect_pads (clearance 0.2))` with no mode on
    // every zone, and KiCad grades a mode-less connect_pads as "no" -- so every
    // pad that the input had bonded to its pour came back unbonded. Measured on
    // an esc-power import->export with ZERO routing: 141 starved_thermal rows,
    // where the input has none. 36 of that board's 39 zones are authored "yes".
    std::string connect_pads_mode = "yes";
    Coord connect_pads_clearance_nm = mm_to_nm(0.2);

    // True when `poly` is a FILL SNAPSHOT rather than authored copper: the
    // importer read it out of a KiCad `(filled_polygon ...)`, which KiCad
    // recomputes from the zone outline on every `Fill All Zones`. Such a fill
    // occupies all not-yet-used space and automatically keeps its own clearance
    // to copper on other nets, so it is DERIVED copper -- it YIELDS where new
    // copper lands and is re-poured around it.
    //
    // Treating it as immovable instead is what made real boards unrouteable.
    // Measured on drone-arm main (6 layers, 279 islands, the four large fills
    // at 17,355 / 16,801 / 5,024 / 1,457 vertices): the fills cover 93.1% of
    // F.Cu and 95.1% of B.Cu, so the area where a 0.15 mm signal trace is legal
    // collapsed to 1.1% of F.Cu and 0.6% of B.Cu. The board is full of evidence
    // that this is a modelling error rather than a property of the design --
    // 563 signal traces are routed on F.Cu and NOT ONE of them overlaps a
    // foreign pour (0 of 710 across all layers), and 0 of 679 pads and 0 of 401
    // vias sit inside a foreign pour, while 304 vias sit inside their OWN pour.
    // That is exactly what a post-refill board looks like.
    //
    // Consequence for the router: a refill zone is not a clearance obstacle for
    // new copper (see the foreign-pour loops in sparse_graph/simplify/
    // via_bundle/diffpair/hierarchy), and the verifier does not flag new copper
    // against it because the re-pour removes that copper by construction.
    // Authored/hand-built zones leave this false and stay hard obstacles, which
    // is what `tests/test_formats.cpp foreign_pour_blocks_and_clearance_enforced`
    // exercises.
    bool refill = false;

    // Rectangle bounds of `poly`.
    //
    // This is called from every plane-predicate hot path (graph edge legality,
    // verifier clearance, via bundles, escape, diffpair) and each call used to
    // rescan all vertices. That was fine while only 3 coarse zones were
    // imported, but on a real board we now keep every island -- hundreds of
    // polygons, the largest ~17k vertices -- so the rescan dominates:
    // measured on drone-arm main, importing the real pours took escape from
    // 29.6 s to 234 s and the arbiter from 39 s to 302 s with the vertex scan,
    // and returns to baseline once the box is cached.
    //
    // `refresh_bounds()` must be called once by the importer after `poly` is
    // filled (poly is assigned after construction). Until then `bounds()`
    // computes on demand and does NOT write the cache, so it stays const and
    // thread-safe for callers that skipped the refresh.
    Rect bounds() const {
        if (bounds_valid) return cached_bounds;
        return compute_bounds();
    }
    Rect compute_bounds() const;
    void refresh_bounds() {
        cached_bounds = compute_bounds();
        bounds_valid = true;
        index = build_plane_index(poly, cached_bounds);
    }
    // For the optional `bbox` argument of the polygon predicates; nullptr means
    // "no cached box", which is always safe -- it just costs the vertex scan.
    const Rect* bbox_ptr() const { return bounds_valid ? &cached_bounds : nullptr; }
    // Edge-grid accelerator; nullptr when not built (still correct, just slower).
    const PlaneIndex* index_ptr() const { return index.get(); }

    Rect cached_bounds{};
    bool bounds_valid = false;

    // Uniform-grid index over this polygon's edges, built once by
    // refresh_bounds(). A real board imports pours whose bounding box covers
    // most of the board (drone-arm main's F.Cu /GND spans (1,1)-(139,99) with
    // 17,355 vertices), so the bbox test -- which settles "this pour is
    // somewhere else" for small islands -- settles nothing for the big ones:
    // every query still walked all 17k edges. The index makes query cost
    // proportional to the edges NEAR the query instead.
    //
    // shared_ptr keeps PlaneZone cheaply copyable (Board is copied per worker)
    // and shares one immutable index between all copies. Null = not built, in
    // which case the predicates fall back to the exact vertex scan.
    std::shared_ptr<const PlaneIndex> index;
};

// Issue #12: differential-pair declaration.
//
// A pair couples two 2-terminal nets (P/N) that must be planned as one
// corridor resource and materialized as two coupled traces post-route.
// gap_nm is the edge-to-edge target spacing between P and N copper;
// gap_tol_nm is the symmetric tolerance. width_nm (when has_width) is the
// explicit trace width for BOTH members (still floored by the ampacity
// minimum, like any explicit width). preferred_layers restricts corridor
// layer choice (empty = any signal layer). target impedance is
// informational for #12 (single-ended #11 hooks size the width; odd-mode
// solving is out of scope). max_skew_nm caps |len(P)-len(N)| (0 with
// has_max_skew=false = unchecked). via_policy is "paired" (default:
// symmetric paired vias) or "independent" (still committed atomically,
// but each member picks its own transition site when the corridor allows;
// v1 materializes both atomically either way).
struct DiffPair {
    int id = -1;
    std::string name;
    NetId net_p = -1;
    NetId net_n = -1;
    Coord gap_nm = 0;
    Coord gap_tol_nm = 0;
    bool has_width = false;
    Coord width_nm = 0;
    std::vector<LayerId> preferred_layers;
    bool has_impedance = false;
    double target_impedance_ohms = 0.0;
    bool has_max_skew = false;
    Coord max_skew_nm = 0;
    std::string via_policy = "paired";
    // Issue #15: pair-aware length-tuning mode. False (default) tunes the
    // shorter member only (minimum added length to satisfy skew/targets).
    // True tunes both members symmetrically to a common target length
    // (fixes skew to ~0 while meeting single-ended targets on both).
    bool symmetric_tuning = false;
};

struct NetInfo {
    NetId id = -1;
    std::string name;

    // --- current / amperage intent (all optional) ---
    bool has_current = false;
    double current_a = 0.0;  // continuous
    bool has_peak = false;
    double peak_a = 0.0;
    bool has_min_width = false;
    Coord min_width_nm = 0;
    bool has_pref_width = false;
    Coord pref_width_nm = 0;
    std::string width_class;  // user-defined width/current class
    std::string via_class;    // via-class preference
    // KiCad-style per-net clearance floor: the enforced clearance between two
    // nets is max(...) of applicable floors (matches KiCam net-class DRC).
    bool has_min_clearance = false;
    Coord min_clearance_nm = 0;
    // Neckdown: narrower short section (e.g. BGA escape). Legal only when
    // explicitly allowed here or by board rule; the router never invents it.
    bool allow_neckdown = false;
    Coord neck_width_nm = 0;
    Coord neck_max_len_nm = 0;

    // --- voltage intent (optional) ---
    bool has_voltage = false;
    double voltage_v = 0.0;
    std::string voltage_class;

    // --- impedance intent (issue #11, optional) ---
    // Single-ended target impedance. has_impedance false = no controlled
    // impedance (router behavior for the net is unchanged).
    bool has_impedance = false;
    double target_impedance_ohms = 0.0;
    // Fractional tolerance, e.g. 0.10 = +/-10%. Default when the net names
    // a target but no tolerance.
    double impedance_tolerance_frac = 0.10;
    bool has_impedance_tolerance = false;
    // Eligible signal layers for this net. Empty = every eligible signal
    // layer is a candidate. Unknown layer ids are rejected at import.
    std::vector<LayerId> impedance_layers;
    // Preferred reference plane identity. Layers whose ref_plane_layer
    // matches are preferred (soft cost); others stay feasible.
    bool has_impedance_ref_plane = false;
    LayerId impedance_ref_plane = kAllLayers;

    // ---- Issue #15: single-ended length-tuning intent (optional) ----
    // target_length_nm is the desired total committed copper length for
    // this net; length_tol_nm is the symmetric acceptance window. The
    // post-route LengthTuner adds deterministic trombone meanders to reach
    // [target-tol, target+tol]. has_target_length false = no tuning.
    bool has_target_length = false;
    Coord target_length_nm = 0;
    Coord length_tol_nm = 0;

    std::vector<TermId> terminals;
};

struct BoardDefaults {
    Coord trace_width_nm = mm_to_nm(0.2);
    // Hard DRC floor for track width, distinct from trace_width_nm. In KiCad
    // the net class `track_width` is only the interactive-routing default, and
    // the DRC constraint is design_settings.rules.min_track_width. Boards
    // legitimately draw signal traces NARROWER than their interactive default:
    // the dev board routes 0.09mm signals against a 0.10mm class default and an
    // 0.08mm DRC floor, and the SDR uses 0.15mm against a 0.15mm default with a
    // 0.10mm floor. Treating the interactive default as a hard minimum reported
    // 376 and 9216 phantom width violations on boards that KiCad's own DRC
    // passes, because the DRC floor was never imported at all.
    // 0 = unset (no floor imported) -> fall back to trace_width_nm.
    Coord min_track_width_nm = 0;
    // Issue #62: KiCad's design_settings.rules.min_track_width can be an
    // EXPLICIT 0, which means "this design imposes no minimum track width".
    // That is a real, different state from "key missing" -- the dev board
    // ships `min_track_width: 0.0` with `min_clearance: 0.08` and draws 0.100
    // mm and 0.127 mm traces; KiCad's own DRC reports 0 width violations. We
    // first read that 0 as unset and invented 442 `0.100000mm below
    // 0.127000mm` violations. When this flag is set the width check is
    // skipped entirely; clearance, keepout and via rules still apply.
    bool width_floor_absent = false;
    Coord clearance_nm = mm_to_nm(0.15);
    // ---- Issue #67: board minimum vs net-class clearance ----
    // KiCad enforces BOTH the project's `design_settings.rules.min_clearance`
    // and the applicable net class's `clearance`, and the effective value is
    // the LARGER of the two. Verified with kicad-cli 9.0.7 on a two-pad board
    // (0.10mm copper gap) using a real project file for each combination:
    //   project 0.00, Default 0.20 -> "Clearance violation (netclass 'Default'
    //                                  clearance 0.2000 mm; actual 0.1000 mm)"
    //   project 0.30, Default 0.20 -> "Clearance violation (board minimum
    //                                  clearance 0.3000 mm; actual 0.2500 mm)"
    //   project 0.075, Default 0.089, gap 0.08 -> netclass 0.0890 reported
    //   project 0.20, Default 0.00 -> board minimum 0.2000 reported
    // So a project minimum of 0 does NOT disable the class clearance, which is
    // what this importer used to assume: it took min_clearance when the key was
    // present and consulted the Default class only when the key was ABSENT.
    // Both inputs are recorded separately (as the goal requires "unsupported /
    // distinct rules must stay surfaced") and `clearance_nm` carries their max,
    // which is what every clearance query actually needs.
    // 0 means "this input imposes no floor"; -1 is never stored here.
    Coord project_min_clearance_nm = 0;
    Coord default_class_clearance_nm = 0;
    // DRC acceptance tolerance. KiCad's `design_settings.rules.max_error`
    // (0.005mm on every real board here) is not a manufacture floor -- it is
    // how far under a rule copper may sit before DRC *reports* it, because the
    // geometry engine works in integer nm and the rule values are millimetres.
    // Measured on the SDR: 12 of its 16 remaining hits were shortfalls of
    // 1-8 nm (e.g. "0.099999mm below 0.100000mm" nine times), which KiCad's own
    // DRC passes and ours flagged. Adopting the project's tolerance is what
    // makes our verdict agree with KiCad's on all four boards instead of
    // inventing marginal violations.
    // 0 = no tolerance (exact), so programmatic boards and every unit test
    // keep bit-exact behaviour.
    Coord max_error_nm = 0;
    Coord via_outer_nm = mm_to_nm(0.6);
    Coord via_hole_nm = mm_to_nm(0.3);
    // ---- Hole / via floors from design_settings.rules (issue: via parity) ----
    // KiCad validates five hole and via constraints that this importer used to
    // drop on the floor entirely: `min_through_hole_diameter`,
    // `min_via_diameter`, `min_via_annular_width`, `min_hole_clearance` and
    // `min_hole_to_hole`. None of those five keys was read anywhere in src/,
    // so a router-emitted via could be narrower than the board's own declared
    // PTH floor and only KiCad's DRC would ever notice.
    //
    // Enforcement policy (deliberately conservative):
    //   * `min_through_hole_nm` and `min_via_diameter_nm` are raised-into by
    //     clamping `via_hole_nm`/`via_outer_nm` UP. Both are unconditional
    //     floors, so honouring them can never make copper illegal.
    //   * `min_via_annular_nm` is NOT clamped. A `.kicad_dru` legitimately
    //     overrides it with `(constraint annular_width (min ...))` (the
    //     microarch board relaxes 0.100mm to 0.050mm that way), and this
    //     importer does not evaluate .kicad_dru conditions, so silently
    //     widening every via would override a designer's explicit choice.
    //     It is surfaced as a warning instead.
    //   * hole-to-hole / hole-clearance / copper-edge floors are surfaced as
    //     warnings: they constrain PLACEMENT, which the router does not yet
    //     check, so they must be reported rather than assumed satisfied.
    // 0 means "the design declares no such floor".
    Coord min_through_hole_nm = 0;
    Coord min_via_diameter_nm = 0;
    Coord min_via_annular_nm = 0;
    Coord min_hole_clearance_nm = 0;
    Coord min_hole_to_hole_nm = 0;
    Coord min_copper_edge_clearance_nm = 0;
    // ---- HDI microvia floors (same design_settings.rules block) ----
    // `min_microvia_drill` is a real, enforceable floor: a 0.10 mm microvia
    // drill against a 0.15 mm floor reports `microvia_drill_out_of_range`, and
    // the through-hole floor is inert for microvias (0.10 passes a 0.50
    // through-hole floor). It is adopted and checked.
    //
    // `min_microvia_diameter` is adopted for reporting but NOT enforced, for
    // the same reason as the annular floor: the effective floor depends on the
    // whole project and a `.kicad_dru` can override it. Measured on the release
    // boards, one and the same 0.20/0.10 microvia is clean under devboard's and
    // microarch's projects (0.2000 mm) and a violation under drone's and sdr's
    // (0.3000 mm); microarch only reaches 0.20 because its `.kicad_dru` says
    // `(constraint via_diameter (min 0.20mm))`, which this importer does not
    // evaluate. Firing the key would invent violations on a board whose
    // designer explicitly permitted the geometry.
    Coord min_microvia_drill_nm = 0;
    Coord min_microvia_diameter_nm = 0;
    // ---- Blind/buried via permission (design_settings.rules) ----
    // KiCad only permits blind or buried vias when the project says so; the
    // default for a board that does not declare the key is through-vias only.
    // Real projects do state it explicitly: sdr_v2_4l and every Code-SDR project
    // carry `allow_blind_buried_vias: false`, microarch_8l carries `true`.
    //
    // This matters because the router builds a via edge for EVERY ordered layer
    // pair meeting at a point (sparse_graph.cpp), so without this gate it will
    // happily invent F.Cu->In1.Cu / In2.Cu->B.Cu spans that the board cannot be
    // manufactured with. Measured on drone-arm: 38 such partial spans against an
    // input containing 324 through-vias and no blind/buried permission at all.
    // Those spans were also the source of real DRC shorts, because a
    // partial-span via written without its `blind` keyword is read by KiCad as a
    // plated through-hole via and graded against every layer.
    //
    // Through-vias are always permitted, so this only ever gates a span whose
    // top is not the first copper layer or whose bottom is not the last.
    bool allow_blind_buried_vias = false;
    bool allow_microvias = false;
    double default_current_a = 0.5;  // used only when a net has no current data
    double default_voltage_v = 0.0;
    // Ampacity metadata (issue #7): board-level copper weight and allowed
    // temperature rise used when no layer/sidecar/ctx override applies.
    double copper_weight_oz = 1.0;
    double temp_rise_c = 20.0;
};

// Issue #65: the board edge as the file actually declared it. The model used to
// keep only width_nm/height_nm (a bounding box), so the writer synthesised a
// single `gr_rect` and every real outline -- rounded corners, arcs, slots,
// internal cutouts -- was lost on export. Measured on the issue #65 board:
// 36 Edge.Cuts records in, 1 out.
struct OutlineRecord {
    enum Kind { kLine = 0, kArc = 1, kCircle = 2, kRect = 3, kPoly = 4 };
    int kind = kLine;
    Point a{};       // line/rect start, arc start, circle centre
    Point b{};       // line/rect end, arc end
    Point mid{};     // arc midpoint (KiCad's (mid ...))
    Coord radius = 0;         // circle radius
    std::vector<Point> pts;   // poly vertices
    Coord width_nm = mm_to_nm(0.05);
};

struct Board;

// Lazily built, shared flattening of the declared Edge.Cuts records into
// polylines in nm. Defined in src/edge_clearance.cpp so board.h needs only the
// forward declaration. Shared by copies of a Board through a shared_ptr: the
// outline is fixed at import, so the geometry cannot go stale behind us.
struct EdgePolyCache;

struct Board {
    Coord width_nm = 0;
    Coord height_nm = 0;
    std::vector<Layer> layers;
    std::vector<NetInfo> nets;
    std::vector<Terminal> terminals;
    // Authored footprint library id per component, exactly as it appears in
    // `(footprint "Lib:Name" ...)`. The router never consults it; it is carried
    // only so the writer can reproduce it.
    //
    // The writer used to stamp every footprint with its own invented
    // "Copperline:PAD" library, which is installed nowhere, so kicad-cli reports
    // "The current configuration does not include the footprint library
    // Copperline" once per footprint. Measured on the esc-power routed board:
    // 199 of 725 rows, all writer-caused rather than copper.
    std::map<std::string, std::string> component_footprint;
    // Footprint-internal GRAPHICS, per component, kept as re-emittable s-expr
    // text: the `fp_line` / `fp_rect` / `fp_poly` / `fp_circle` / `fp_arc` and
    // `fp_text` items that draw silk, fab and COURTYARD.
    //
    // These were never parsed at all, so the writer emitted footprints with pads
    // and a reference and nothing else. That is not cosmetic: deleting a
    // footprint's courtyard removes it from DRC entirely, so an exported board
    // reports FEWER violations than the input for reasons that have nothing to
    // do with copper. Measured on edf-esc, whose input has 81 courtyard
    // `courtyards_overlap` errors and 80 silk warnings: after a pure
    // import->export those three classes read 0 because the geometry was gone,
    // while real copper errors rose 74 -> 93. The router never edits these
    // items, so carrying them through verbatim is both correct and safe.
    std::map<std::string, std::string> component_graphics;
    // Authored footprint ORIGIN (`(footprint ... (at X Y R))`) per component.
    // The writer used to take the footprint origin from one of its pads, which
    // was invisible while it emitted no graphics. Once footprint-internal
    // geometry is carried through, a shifted origin moves every silk/courtyard
    // item: measured on edf-esc, using a pad origin turned 81 `courtyards_overlap`
    // errors into 111 because the courtyards no longer landed over their parts.
    std::map<std::string, Point> component_origin;
    // UNFILLED copper zones, carried through verbatim as s-expr text.
    //
    // A zone with no `filled_polygon` is a boundary waiting for KiCad to fill it.
    // The importer must NOT treat that outline as solid copper -- doing so
    // fabricates clearance violations, as its comment records. But dropping the
    // zone entirely is a different mistake: kicad-cli REFILLS zones before
    // grading, so an unfilled zone contributes real connectivity to DRC.
    //
    // Measured on edf-esc, which authors 11 zones and ZERO filled_polygon
    // blocks: a `route --timeout 1` round trip fixed 63 unconnected pairs and
    // NEWLY opened 63, netting exactly zero. The new ones were on the plane nets
    // (BAT_B- 46, BAT_B+ 16, GND 8, MOTOR_* 24) -- QB10.1 to QB16.1 was connected
    // in the input purely through the BAT_B- zone, and the export had no zones
    // left to refill. The router was not disconnecting anything; the writer was.
    std::vector<std::string> unfilled_zones;
    std::vector<TraceSeg> traces;  // committed copper (pre-routed + routed)
    std::vector<Via> vias;
    std::vector<Keepout> keepouts;
    std::vector<PlaneZone> planes;  // issue #16: declared plane/zone copper
    std::vector<DiffPair> diffpairs;  // issue #12: differential-pair declarations
    std::vector<OutlineRecord> outline;  // issue #65: Edge.Cuts as declared
    // Flattened edge geometry, shared by copies (see edge_polylines()).
    // Mutable because the accessor is const and fills it on first use; the
    // pointer itself is what is shared, so a Board copy inherits the filled
    // cache without rebuilding.
    mutable std::shared_ptr<EdgePolyCache> edge_cache;
    // Issue #65: pads with no net (mechanical, shield, FBGA keep-outs, no-connect
    // balls). These are deliberately NOT in `terminals`: a netless pad is not a
    // routing endpoint, and adding them there would change every solve. They are
    // kept separately so the writer can emit them, because dropping them makes
    // the land pattern unbuildable. Measured on the issue #65 board: 256 netless
    // pads in the file, 0 in the model, 0 in the output.
    std::vector<Terminal> mechanical_pads;
    BoardDefaults defaults;
    std::string source_format;  // "json" | "kicad_pcb" | ...
    std::string source_file;

    Rect bounds() const { return {0, 0, width_nm, height_nm}; }
    // Declared Edge.Cuts flattened to polylines in nm, built once and shared by
    // copies. Issue #67 follow-up: the edge floor is a routing constraint, and
    // every legality site needs the same geometry, so it has exactly one owner
    // instead of a per-call reconstruction.
    const std::vector<std::vector<Point>>& edge_polylines() const;
    const NetInfo* find_net(NetId id) const;
    NetInfo* find_net(NetId id);
    const NetInfo* find_net_by_name(const std::string& name) const;
    const Terminal* find_terminal(TermId id) const;
    bool valid_layer(LayerId id) const;
};

// ---- Importer framework ----

struct ImportResult {
    Board board;
    std::vector<std::string> warnings;  // non-fatal approximations, all reported
};

class BoardImporter {
  public:
    virtual ~BoardImporter() = default;
    virtual std::string format_name() const = 0;
    // Returns true when this importer claims the file (by extension/content).
    virtual bool claims(const std::string& path, const std::string& head_bytes) const = 0;
    // Throws std::runtime_error with a human reason on invalid input.
    virtual ImportResult import_file(const std::string& path) const = 0;
};

// Native Copperline JSON schema (authoritative, fully specified).
class JsonBoardImporter : public BoardImporter {
  public:
    std::string format_name() const override { return "json"; }
    bool claims(const std::string& path, const std::string& head_bytes) const override;
    ImportResult import_file(const std::string& path) const override;
    // Shared with tests: import from an already-parsed value.
    ImportResult import_value(const JsonValue& root, const std::string& path) const;
};

// KiCad .kicad_pcb s-expression ingest (phase 1 subset; see README).
class KicadPcbImporter : public BoardImporter {
  public:
    std::string format_name() const override { return "kicad_pcb"; }
    bool claims(const std::string& path, const std::string& head_bytes) const override;
    ImportResult import_file(const std::string& path) const override;
    ImportResult import_text(const std::string& text, const std::string& path) const;
};

// Registry: tries importers in order; throws listing supported formats.
ImportResult import_board_auto(const std::string& path);
std::vector<std::string> supported_formats();

// Serialize a (possibly routed) board back to native JSON.
JsonValue board_to_json(const Board& board);

// Serialize a (possibly routed) board to KiCad `.kicad_pcb` s-expression
// text (round-trip safe: import -> export -> re-import preserves nets,
// pads, tracks, vias, zones and net-class rules; see kicad_export.cpp
// for the documented approximations).
// Options for the KiCad writer.
//
// `emit_footprint_graphics` restores each footprint own silk/fab/courtyard.
// It is OFF by default, deliberately.
//
// Restoring them is the faithful thing to do, and on edf-esc it removes 12
// phantom violations (courtyards 111 -> 81, annular 4 -> 0). But on a board
// whose footprints are resolved from a LIBRARY, the router can only reproduce
// the geometry that was cached in the file, so the restored copy is not
// identical to what KiCad would draw from the library -- and kicad-cli then
// reports silk_over_copper / courtyards_overlap against the library form.
// Measured on esc-power, whose input DRC is 0: enabling this turns a 0-violation
// round trip into 120 (81 silk_over_copper, 32 courtyards_overlap, 6
// silk_edge_clearance, 1 clearance). Those rows are real defects in the source
// that were previously invisible, but they are not the router making the board
// worse, and a default cannot claim "0 -> 120 is an improvement".
//
// So: OFF keeps DRC comparable with the input (the release behaviour), ON is for
// anyone who wants the fullest possible round trip.
struct KicadWriteOptions {
    bool emit_footprint_graphics = false;
};

std::string board_to_kicad_pcb(const Board& board);
std::string board_to_kicad_pcb(const Board& board, const KicadWriteOptions& opts);

// ---- Issue #16: integer-nm polygon helpers for plane geometry ----

// Exact point-in-polygon (boundary counts as inside). Deterministic.
bool plane_poly_contains(const std::vector<Point>& poly, Point p);
// Nearest point on the polygon boundary (or the point itself when inside).
Point plane_poly_nearest(const std::vector<Point>& poly, Point p);
// True when the segment touches or crosses the polygon.
bool plane_seg_hits_poly(const Segment& s, const std::vector<Point>& poly);
// True when the rect touches or overlaps the polygon.
//
// `bbox` is an optional precomputed bounds of `poly` (PlaneZone::cached_bounds,
// built once by refresh_bounds()). When supplied, a query whose box is disjoint
// from it returns immediately without touching a vertex. This early-out is
// EXACT for hit detection: disjoint bounding boxes cannot overlap. Pass nullptr
// when no cached box is available -- the predicates stay correct either way.
bool plane_rect_hits_poly(const Rect& r, const std::vector<Point>& poly,
                          const Rect* bbox = nullptr);
// Exact squared centerline distance from a segment to a polygon (0 inside).
__int128 plane_seg_poly_dist2(const Segment& s, const std::vector<Point>& poly,
                              const Rect* bbox = nullptr);
// Exact squared edge-to-edge distance from a rect to a polygon (0 on hit).
__int128 plane_rect_poly_dist2(const Rect& r, const std::vector<Point>& poly,
                               const Rect* bbox = nullptr);

// Exact: is the segment at least `need` from the polygon, using the edge grid?
bool plane_index_seg_far(const PlaneIndex& idx, const std::vector<Point>& poly,
                         const Segment& s, Coord need);
// Exact squared distance from a point to the polygon (0 inside), via the grid.
__int128 plane_index_point_dist2(const PlaneIndex& idx, const std::vector<Point>& poly,
                                 Point p);
// Exact containment (boundary counts as inside), via the grid. Same answer as
// `plane_poly_contains`.
//
// The first implementation ray-cast only through p's own row of cells and was
// WRONG: it misses edges that span rows above and below p. Measured against the
// linear predicate on drone-arm main it disagreed on 156,900 of 770,319 sampled
// points (20%) and silently changed routing (escape's infeasible-pad count
// jumped 64 -> 183). The correct and still-cheap form is the per-cell
// inside/outside flag built with the grid: a cell with no filed edge cannot be
// crossed by any edge, so every point in it is on the same side. Boundary cells
// fall back to the exact ray cast. Re-measured: 0 disagreements in 770,319
// samples (bench/contains_check.cpp).
bool plane_index_contains(const PlaneIndex& idx, const std::vector<Point>& poly,
                          Point p);
// Exact: is the rect at least `need` from the polygon? Visits only the edges
// within `need` of the rect (a superset of every edge that could be nearer), so
// a "far" verdict is sound. This is the sound way to use the grid: an
// UNEXPANDED query would miss the true nearest edge of a rect sitting outside
// the pour, which is exactly how a naive indexed form goes wrong.
bool plane_index_rect_far(const PlaneIndex& idx, const std::vector<Point>& poly,
                          const Rect& r, Coord need);
// Exact: does the rect touch or overlap the polygon? Visits only the edges in
// the cells the rect overlaps (filing guarantees every edge whose bbox meets the
// rect is filed in one of them), so it is a superset of the offending edges.
// Same answer as `plane_rect_hits_poly`.
bool plane_index_rect_hits(const PlaneIndex& idx, const std::vector<Point>& poly,
                           const Rect& r);
// Exact squared distance from a rect to the polygon (0 on hit), via the grid.
// Same answer as `plane_rect_poly_dist2`, but it visits only the edges in the
// cells the rect overlaps. Required for pads against board-covering pours: the
// largest /GND island on drone-arm main has 17,355 vertices spanning the board,
// so the bbox prefilter never fires and the unindexed path dominated both
// `router verify` and the per-epoch legality gate.
__int128 plane_index_rect_dist2(const PlaneIndex& idx, const std::vector<Point>& poly,
                                const Rect& r);
// Exact squared distance from a segment to the polygon (0 on hit), via the grid.
// Reporting-grade twin of `plane_index_seg_far`: same traversal, returns the
// distance instead of a boolean.
__int128 plane_index_seg_dist2(const PlaneIndex& idx, const std::vector<Point>& poly,
                               const Segment& s);
// Exact nearest point on the polygon boundary to `p`, via the grid. Same answer
// as `plane_poly_nearest` (including its lexicographic tie-break), but it visits
// only the edges near p instead of all of them. Required because
// `nearest_plane_target` calls the linear form once per terminal of a
// plane-backed net: /GND on drone-arm main has 213 terminals against a 17,355
// vertex island, which cost 740 ms per route-tree rebuild and 125 s per run in
// `regenerate_net`.
Point plane_index_nearest(const PlaneIndex& idx, const std::vector<Point>& poly, Point p);
// Exact: does the segment touch the polygon (endpoint inside, or an edge
// crossing)? Grid twin of `plane_seg_hits_poly`, same answer. Needed by
// connectivity: `collect_net_copper` re-pairs every same-net pad against every
// same-net pour island, so the linear form walked all 17,355 vertices of the
// biggest /GND island for each of 213 terminals.
bool plane_index_seg_hits(const PlaneIndex& idx, const std::vector<Point>& poly,
                          const Segment& s);

// True when the segment is PROVABLY at least `need` away from the polygon.
//
// Hot-path form of the clearance test, in cost order: (1) the segment's
// bounding box against the polygon's cached box settles "this foreign island is
// elsewhere" in a few integer comparisons; (2) the edge grid (`idx`) visits only
// edges near the query. Both are exact -- the box gap is a lower bound on the
// polygon gap -- so "provably far" never masks a real violation.
//
// All three arguments are optional accelerators: nullptr simply costs more. This
// matters because a real board imports every pour island (drone-arm main keeps
// 279, the largest ~17k vertices spanning the whole board, so its box test never
// fires and the grid is what makes the query affordable).
bool plane_seg_provably_far(const Segment& s, const std::vector<Point>& poly,
                            Coord need, const Rect* bbox = nullptr,
                            const PlaneIndex* idx = nullptr);
// Same, for a via barrel disc of diameter `via_d`.
bool plane_via_provably_far(Point pos, Coord via_d, const std::vector<Point>& poly,
                            Coord need, const Rect* bbox = nullptr,
                            const PlaneIndex* idx = nullptr);

// Typed input failure: lets the CLI map invalid files vs malformed rules
// to distinct process exit codes without parsing prose.
enum class InputKind { kInvalid, kRule };

class BoardError : public std::runtime_error {
  public:
    InputKind kind;
    BoardError(InputKind k, const std::string& msg) : std::runtime_error(msg), kind(k) {}
};

}  // namespace copperline
