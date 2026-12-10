# Changelog

All notable changes to Copperline are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the project
adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Zone attribute round-trip: `(priority N)`, pad-level `(zone_connect N)` and
  `(property pad_prop_heatsink)` are now modelled and re-emitted.
- Zone `(connect_pads MODE (clearance X))` is reproduced with its mode
  (`yes` / `no` / `thru_hole_only`). A mode-less emission reads as "connect no
  pads" in KiCad and silently unwired every bonded pad.
- Per-component footprint library identity, including an authored **empty** id
  (`(footprint "" ...)`), which is a real authored state rather than a gap.

### Fixed

- The exporter renamed every footprint to a synthetic `Copperline:PAD` library,
  which produced one `lib_footprint_issues` DRC row per part.
- A zone's pads came back unbonded after export, reported as `starved_thermal`.
- The `connect_pads` clearance was parsed with an integer-only guard, so a
  decimal clearance (e.g. `0.203`) silently fell back to the default.

### Measured state at this entry

These are round-trip results on real boards with **zero routing**, which isolate
writer fidelity from router behaviour:

| board | input (viol / unconn) | export (viol / unconn) |
|---|---|---|
| esc-power | 0 / 47 | **0 / 47** |
| esc-console | 0 / 68 | 5 / 68 |

The 5 residual esc-console rows are `lib_footprint_mismatch` on R153, R154,
R155, R157 and U8 — a genuine divergence between those footprints and the
installed library, not a writer artifact.

## [0.1.0] — unreleased

Initial feature set. Built as a headless PCB autorouter intended to be driven by
agents: every command emits machine-readable JSON, every decision is reported,
and no step requires a GUI.

### Capabilities

- **Import** — KiCad `.kicad_pcb`, native `.json`, Specctra `.dsn` (subset),
  Gerber RS-274X (subset, `.gbr`/`.gtl`/`.gbl`), IPC-2581C (subset, `.xml`).
- **Export** — native `.json`, Specctra session `.ses`, KiCad `.kicad_pcb`.
- **Commands** — `capabilities`, `analyze`, `verify`, `route`, `escape`,
  `benchmark`, `explain-failure`.
- **Routing** — multi-terminal nets decomposed into connection tasks grown from
  the committed route tree; hierarchical guidance, rip-up and retry, recovery
  search, via-bundle planning, diff-pair corridors, plane/zone targets, and
  intent-aware tuning exemptions.
- **Determinism** — identical inputs and `--seed` produce identical output;
  every report carries a `state_hash` and `board_hash`.
- **Resource bounds** — `--timeout`, `--max-search-nodes`, `--max-epochs`,
  `--memory-budget-mb`, and per-task timeout shares.

### Design rules honoured

The importer reads the project's own rules rather than assuming defaults, and
records both the project minimum and the applicable net-class clearance, using
their **maximum** — which is what KiCad itself enforces. Copper rules honoured
today, verified against the importer source: `min_track_width`,
`min_clearance`, `max_error`, `min_through_hole_diameter`, `min_via_diameter`,
`min_via_annular_width`, `min_hole_clearance`, `min_hole_to_hole`,
`min_copper_edge_clearance`, `min_microvia_drill`, `min_microvia_diameter`.

### Known limitations

- **Round-trip is not yet exact on every board.** esc-power round-trips exactly;
  esc-console carries 5 `lib_footprint_mismatch` rows that are board-data issues.
- **Already-routed boards are the hard case.** Every active board ships fully
  routed, so the router can only add copper to them; added copper that connects
  nothing is a regression. On esc-power the opens move 47 → 37, on esc-console
  68 → 61.
- **Some nets are geometrically blocked.** Measured failures are mostly
  two-island joins where the gap is smaller than the clearance envelope; these
  need a placement or design change, not more search.
- **Silk, text and solder-mask rules are not imported.** `min_silk_clearance`,
  `min_text_height`, `min_text_thickness` and `solder_mask_to_copper_clearance`
  are not read at all today; they do not constrain copper, so routing is
  unaffected, but `verify` will not report them.
- **No `.kicad_dru` conditional-rule evaluation.** Unconditional floors from the
  project file are honoured; conditional rules are surfaced as warnings.
- **Exact integer arithmetic** uses 128-bit intermediates for predicates. The
  implementation is portable C++20 but the wide-integer type is compiler
  dependent; see `include/router/geometry.h`.
- **Fuzzing is not yet in place** (tracked in #33).