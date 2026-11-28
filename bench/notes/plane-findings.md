# Zone/pour clearance findings — main_rev_b.kicad_pcb, 4 plane violations on B.Cu

Read-only investigation; no source edited, no build run. Router used as-is:
`D:\CodeProjects\router\build\router.exe` (21,149,364 B, 2026-11-27 22:53:24).

## 1. What is imported for a zone, and what the verifier compares

`src/kicad.cpp:508-614 parse_copper_zone()` is the whole import path:

- Net from `(net N)` else `(net_name "...")` — `src/kicad.cpp:511-530`. Layers kept
  only if the name ends `.Cu` — `src/kicad.cpp:538-543`.
- Fill lookup: `filled_by_layer` is built from `z->find_all("filled_polygon")`
  keyed by each block's `(layer ...)`, and **only the LAST block per layer
  survives** (`filled_by_layer[id] = fp`, `src/kicad.cpp:546-555`).
- Vertices: `find_child("pts")` (first block only) then every `xy`
  (`src/kicad.cpp:556-571`), capped at `kMaxZoneVertices = 16384`
  (`src/kicad.cpp:73-75`); over cap silently clears the vector.
- An **unfilled** zone is refused, never approximated by its outline:
  `src/kicad.cpp:579-592` (comment records a prior ~70-false-violation incident
  from importing an outline). So the importer stores **KiCad's baked fill**.

Confirmed here: B.Cu `/GND` `GetFilledPolysList()` = 1 outline / 5,024 verts /
0 holes, while `zone.Outline()` (pre-fill boundary) has 4 verts; the file's
`(filled_polygon (layer "B.Cu"))` block has exactly 5,024 `(xy ...)`, identical
point-for-point to pcbnew's list. Stored as
`PlaneZone{id, net, layer, poly, island, routable}`
(`include/router/board.h:193-201`) — **no clearance/knockout field exists**.

Verifier side:

- `Element::Kind::kPlane` carries `rect = z.bounds()`, `poly = &z.poly`
  (`src/verifier.cpp:960-969`).
- Pads carry **only an axis-aligned bounding box**: `e.rect = t.pad_rect()`
  (`src/verifier.cpp:933`), and for `kOval` `Terminal::pad_rect()` computes
  `hx = len*|cos| + r`, `hy = len*|sin| + r` (`src/board.cpp:11-45`) — the
  capsule's **AABB**, not the capsule. `Element` has no shape/rotation field.
- Plane-vs-pad terminates at
  `__int128 d2 = plane_rect_poly_dist2(other.rect, *pl.poly); return d2 >= need*need;`
  (`src/verifier.cpp:204`). `plane_rect_poly_dist2` returns 0 as soon as any rect
  corner is inside the polygon (`src/board.cpp:255-267` → `plane_rect_hits_poly`,
  `src/board.cpp:219-242`).
- The `0.000000` string comes from `elem_gap_mm` →
  `sqrt(plane_rect_poly_dist2)/1e6` (`src/verifier.cpp:252-290`).
- `x_mm/y_mm` is `elem_rep()` = midpoint of the two element **centers**
  (`src/verifier.cpp:292-296`), not a contact point.

The router has **no** knockout concept and needs none: `src/rules.cpp` has no
zone/plane geometry (only impedance ref-plane names, `src/rules.cpp:297,459-460`),
`src/escape.cpp` has zero `plane|zone` matches, and pours enter routing purely as
fixed obstacles via `plane_seg_poly_dist2` / `plane_rect_poly_dist2`
(`src/sparse_graph.cpp:136`, `src/parallel.cpp:1514`, `src/via_bundle.cpp:93-94`,
`src/diffpair.cpp:46,118`, `src/simplify.cpp:97`). Treating the baked fill as
immovable copper is correct.

## 2. Verdict: all 4 plane violations are FALSE POSITIVES — and so are the other 3

The defect is not the polygon. It is the **pad AABB standing in for the pad's
true capsule**.

The pads are J1's USB-C shell pads, `kOval` 1.0x2.1 (x2) and 1.0x1.8 (x2) at
rot 90, at (2.895,80.32), (7.075,80.32), (2.895,71.68), (7.075,71.68). The four
reported points are exactly `midpoint(pad center, plane bbox center (70,50))`
under `elem_rep`: `((2.895+70)/2, (71.68+50)/2) = (36.4475, 60.84)`. That pins
each violation to one shell pad vs the B.Cu `/GND` pour.

KiCad's fill already clears those pads by exactly the zone's 0.2000 mm (all mm):

| pad | fill-vertex → pad shape | file poly + exact capsule | AABB corner → real pad Cu | corner inside fill? | corner → fill boundary |
|---|---|---|---|---|---|
| (2.895,80.32) | 0.200500 | 0.200500 | 0.207108 | **yes, all 4** | 1.468588 |
| (7.075,80.32) | 0.200558 | 0.200500 | 0.207108 | **yes, all 4** | 1.468585 |
| (2.895,71.68) | 0.200500 | 0.200499 | 0.207108 | **yes, all 4** | 1.468595 |
| (7.075,71.68) | 0.200905 | 0.200500 | 0.207108 | **yes, all 4** | 1.468592 |

`0.207108 = hypot(0.50,0.50) − 0.50` is the exact AABB-corner-to-capsule
distance. The router's *bounding box* corners poke 0.2071 mm past real copper and
land ~1.47 mm inside solid GND, so `plane_rect_hits_poly` returns true
(`src/board.cpp:228`), `plane_rect_poly_dist2` returns 0, and the verifier prints
"clearance 0.000000mm below 0.125000mm". The fill is right; the pad model is wrong.

Independent cross-check — KiCad 9.0.7 DRC with the `.kicad_pro` beside the board:
`Found 3 violations / Found 70 unconnected items`, the 3 being 2x
`silk_edge_clearance` + 1x `silk_overlap`. **Zero clearance violations.**
`rule_severities.clearance = "error"`, no `drc_exclusions`, netclass clearance
0.125, `rules.min_clearance 0.125`.

### Correction to the task premise: the other 3 are also false positives

Same AABB defect, via pad-vs-trace `seg_rect_dist2(a.seg, b.rect)`
(`src/verifier.cpp:225-233`). Reconstructing each pair from its `elem_rep`
midpoint, the router's number is exactly `rect↔centerline − w/2`:

| # | pad | trace | router | rect↔centerline − w/2 | true pad-copper gap | rule |
|---|---|---|---|---|---|---|
| 1 | L41.2 `kRoundRect` 0.59x0.64 r=0.1475 rot90 | F.Cu w=0.250 | 0.114638 | 0.239638−0.125 | **0.175735** (grid 0.176157) | 0.125 |
| 2 | L41.2 (same pad) | F.Cu w=0.250 | 0.114758 | 0.239758−0.125 | **0.175799** (grid 0.176235) | 0.125 |
| 3 | R33.2 `kRoundRect` 0.80x0.95 r=0.2000 | F.Cu w=0.200 | 0.121890 | 0.221890−0.100 | **0.204733** (grid 0.205329) | 0.125 |

All three true gaps exceed 0.125 mm, so they are not genuine tight copper and
KiCad correctly reports nothing. (Analytic roundrect-core-to-segment minus corner
radius; the 1 µm `pad.HitTest()` grid is an independent upper bound agreeing to
<0.7 µm.) The router is wrong on **7/7** violations for this board.

### Two separate import defects found (false negatives, not the cause here)

`router analyze` reports only **3 planes** for 5 real copper zones:

- **Last-wins drops islands.** B.Cu `/GND` has 1 `filled_polygon`, but In1.Cu
  `/GND` has **271** and F.Cu `/GND` has 5 (census: 279 blocks — In1 272 = 271 GND
  + 1 3V3, F.Cu 5, B.Cu 1, In2 1). Because `filled_by_layer[id] = fp` overwrites
  (`src/kicad.cpp:552`), In1.Cu `/GND` imports as the **last** block: a 51-vertex,
  0.69x0.69 mm fragment at x 124.655..125.345, y 2.655..3.345, not the
  16,801-vertex pour.
- **Vertex cap silently discards real pours.** In1.Cu `/3V3` (16,801 verts) and
  F.Cu `/GND` (largest block 17,355 of 18,088) exceed `kMaxZoneVertices = 16384`
  and are dropped: `copper zone ignored with warning: degenerate polygon or over
  vertex cap (16384)`. B.Cu `/GND` (5,024) and In2.Cu `/1V1` (1,457) survive —
  exactly why B.Cu is the layer that produced errors.

B.Cu is single-block, so neither defect causes the four violations.

## 3. Minimal correct fix

**Recommend: give the predicates the pad's true shape; do not touch the polygon.**
Reuse the already-trusted core+disc model in `include/router/pad_geometry.h:106-151`,
which the diffpair path already uses through `pad_gap_nm` (`src/verifier.cpp:660`).

1. `include/router/board.h` (beside the polygon helpers, `board.h:384-397`): add
   `__int128 pad_plane_dist2(const Terminal& t, const std::vector<Point>& poly);`
2. `src/board.cpp` (beside `plane_rect_poly_dist2`, `board.cpp:255-267`):
   implement as `min over polygon edges of dist(pad_core(t), edge)` in the pad
   frame, minus `pad_core(t).r`; return 0 when the core is inside. Keep it
   integer/exact like the existing helpers.
3. `src/verifier.cpp:88-102`: add `const Terminal* pad = nullptr;` to `Element`;
   set it in the pad loop at `src/verifier.cpp:925-935`.
4. `src/verifier.cpp:204`: `return pad_plane_dist2(*other.pad, *pl.poly) >= (__int128)need*need;`
5. `src/verifier.cpp:225-233`: replace `seg_rect_dist2(seg, pad->rect)` with
   core-vs-segment distance minus `r` (fixes violations 1-3).
6. `src/verifier.cpp:248`: pad-vs-pad falls through to `rect_gap`; switch to
   `pad_gap_nm(*a.pad, *b.pad) >= need` (latent, not hit on this board).
7. `src/verifier.cpp:252-290` `elem_gap_mm`: report the same true gap so the
   detail string stops claiming `0.000000mm`.

Separately, for the false negatives: emit **one `PlaneZone` per `filled_polygon`
block** (`PlaneZone::island` already exists for exactly this, `board.h:196`)
instead of last-wins, and raise `kMaxZoneVertices` above the observed maximum
(18,088) — e.g. 65,536 — keeping the warning but naming the zone so a dropped
pour is visible.

### Rejected alternatives, and the masking risk

- **(a) Erode the polygon at import per foreign pad.** Wrong. KiCad's fill is
  *already* knocked out by 0.2000 mm; eroding again double-counts, and can hide a
  genuine encroachment by eating the copper that would have proved it. It also
  mutates the polygon connectivity depends on, where a same-net pad must keep
  touching the pour. Not correctable without modelling every foreign copper
  object, not only pads.
- **(b) Exempt plane-vs-foreign-pad when the pad is inside the zone outline.**
  Rejected: this board's outline (1,1)-(139,99) contains *every* pad, including
  ordinary neighbours, so the exemption would silently pass genuinely bad pours —
  the exact failure mode to avoid. It also cannot distinguish "the fill cleared
  this pad" from "no fill was generated here".

The recommended fix keeps the predicate exact, so a pour that truly encroaches on
a real capsule or roundrect still reports, with a truthful non-zero gap. Residual
pre-existing risk, not introduced: the router verifies the *snapshot* fill in the
file, so an edit without re-pour would be judged against stale copper — a refill
currency issue, not a clearance-predicate one.

## 4. Numbers and the commands that produced them

- **Fill geometry / gap (pcbnew).** `"C:\Program Files\KiCad\9.0\bin\python.exe"`
  script: `LoadBoard()`, select `Zones()` where `not GetIsRuleArea()` and `/GND`
  on `B.Cu`, `sp = zone.GetFilledPolysList(layer)` →
  `OutlineCount()=1`, `TotalVertices()=5024`, `zone.Outline().TotalVertices()=4`,
  `zone.GetLocalClearance()=0.2000`, `zone.GetMinThickness()=0.2500`. True gap =
  min over the 5,024 fill vertices of `pad.GetEffectiveShape(B_Cu).Distance(vtx)`,
  cross-checked by exact capsule-vs-polygon math on the file-parsed polygon.
- **AABB corners.** Same script: `pad.GetBoundingBox()` →
  `(1.845..3.945, 79.820..80.820)` and `(6.175..7.975, 79.820..80.820)`;
  `sp.Contains(corner)` True for all 16 corners; `SHAPE.Distance(corner)` =
  0.207108; corner-to-polygon-boundary = 1.4686.
- **Fill map** (50 µm `sp.Contains` grid, x 1.45-4.35, y 79.45-81.20) shows a
  clean capsule-shaped void — the fill does exclude the pad, ruling out an
  outline-as-solid artifact.
- **KiCad DRC:** `& "C:\Program Files\KiCad\9.0\bin\kicad-cli.exe" pcb drc
  --format json --output $env:TEMP\zverify_drc\drc.json --severity-all
  "D:\CodeProjects\drone-arm\hardware\main\rev_b\main_rev_b.kicad_pcb"
  2> drc.err.txt` → exit 0, 20.6 s, JSON 59,847 B, 3 violations (silk only,
  severity warning), 70 unconnected.
- **Router:** `build\router.exe verify <board> --json` → exit 5, 7 violations
  (0.114638 / 0.114758 / 0.121890 pad-vs-trace on L0; 0.000000 x4 pad-vs-plane on
  L3). `build\router.exe analyze <board> --json` → `planes` has 3 entries
  (B.Cu `/GND` bbox 1..139 / 1..99; In1.Cu `/GND` bbox 124.655..125.345 /
  2.655..3.345; In2.Cu `/1V1`), and `import_warnings` carries the two
  "degenerate polygon or over vertex cap (16384)" lines for F.Cu and In1.Cu.
- **Zone/block census + polygon identity:** pure-Python s-expression scan of the
  `.kicad_pcb` — 279 `(filled_polygon ...)` blocks with per-zone vertex counts,
  plus proof that the B.Cu fill's 5,024 `(xy ...)` equal pcbnew's `CPoint()` list.
- **Rule values:** `main_rev_b.kicad_pro` → `net_settings.classes[Default]`
  clearance 0.125, `design_settings.rules.min_clearance` 0.125,
  `rule_severities.clearance = "error"`, no `drc_exclusions`.

### Uncertainty

- The trigger is `plane_rect_hits_poly`'s "rect corner inside polygon" test
  (`src/board.cpp:228`); all four AABB corners of all four pads are inside the
  fill, so it fires. Whether another pad shape would instead take the
  edge-distance path was not exercised.
- The 1 µm `HitTest` grid is a sampling upper bound; the analytic capsule /
  roundrect numbers are the ones to quote.
- The In1.Cu `/GND` last-wins consequence (51-vertex fragment) is inferred from
  `analyze`'s plane bbox matching the last `filled_polygon` in file order; the
  chosen block index was not instrumented directly.