# Torture corpus — hard-but-routable PCB test boards

Five boards spanning 2, 4, 6, 8 and 12 copper layers, each built **from a
hidden solution** so that routability is a construction guarantee rather than
a hope. Every board ships with a machine-checkable certificate proving a legal
routing of every net exists.

```
bench/gen/
  torture_lib.py       geometry + board model + INDEPENDENT checker
  test_torture_lib.py  self-tests (incl. negative controls)
  build_corpus.py      the five boards
  proto_box.py         single-box prototype (fast iteration while designing)
  smoke_route.py       short route run on each board
  report.py            regenerates CORPUS_REPORT.md from the artifacts
  CORPUS_REPORT.md     the measured results
bench/torture/<board>/
  board.json           the challenge board (router input)
  board.solution.json  the certificate
  proof.json           board + solution embedded (what `verify` runs on)
  check.json analyze.json verify.json route-1epoch.json
```

## The idea: provable routability by construction

Hand-drawing a board and hoping it routes produces either a board that is easy
or one that is impossible; you cannot tell which without solving it. So instead
this corpus goes the other way: design a legal routing first, then build a
board around it.

1. Lay down every net's path (explicit Manhattan segments on named layers, with
   vias at every layer change) through a reservation that **refuses** any
   primitive that violates clearance, overlaps foreign copper, or crosses a
   keepout.
2. Only after all paths exist and are verified disjoint, emit the board.
3. Emit a certificate next to it describing every path.
4. Independently re-derive the geometry from the emitted JSON and check it
   again — from the file, not from the generator's bookkeeping.
5. Run the router's own `verify` on a *proof copy* that embeds the solution.
   Two independent oracles on the same certificate.

Because the solution is in hand before the board exists, "the hidden solution
still exists" is true by construction for every obstacle that gets added: the
obstacle filler can only place a keepout in space already proven to be at least
`clearance + margin` away from solution copper.

## The construction: permutation boxes

A board is a grid of *permutation boxes*. A box carries `n` nets across `K`
channel bands. Horizontal copper lives on one layer (`la`), vertical copper on
another (`lb`), so verticals and horizontals can never collide with each other.

Let `p` be the column pitch and give the box a `2n`-column grid at pitch `p`.
Section `s` owns **only the columns of one parity** and applies its own
permutation `sigma_s`:

```
A(s,k) = gx + (2*sigma_s[k] + (s & 1) + 0.5) * p     net k's column in band s
tau(s,k) = Y_s + (n - k - 0.5) * p                   net k's track row in band s
```

Net `k`'s copper, from bottom pad to top pad:

```
pad(A(0,k), y_bot) --vertical on lb--> tau(0,k)
for s in 0..K-1:
    via  (A(s,k),   tau(s,k))          lb -> la
    h    A(s,k) -> A(s+1,k)   on la    at y = tau(s,k)
    via  (A(s+1,k), tau(s,k))          la -> lb
    v    tau(s,k) -> tau(s+1,k) on lb  at x = A(s+1,k)
vertical on lb --> pad(A(K,k), y_top)
```

### Why it is legal — seven claims

Each claim is a separate, checkable statement; all of them are re-verified by
`torture_lib.check_artifacts` on the emitted files.

1. **Verticals in one band never share a column.** `A(s,·)` is a bijection onto
   the parity-`(s&1)` columns, so distinct nets sit `2p` apart.
2. **Adjacent bands cannot touch.** Bands are separated by `GAP >= 4p` in `y`,
   so no `lb` copper from one band can reach another regardless of columns.
3. **Vias in one band never collide.** Band `s` holds vias at `A(s,·)` (one
   parity, `n` of them, arriving from above) and `A(s+1,·)` (the other parity,
   `n`, leaving below). The union is all `2n` columns exactly once, each at
   least `p` apart, and by construction `p - via_outer = 0.12 mm > 0.10 mm`.
4. **A horizontal never meets a foreign via.** Only net `k`'s copper is on row
   `tau(s,k)`, and `tau(s,·)` is injective in `k`, so every other via is at
   least `p` away in `y`.
5. **A vertical never meets a foreign horizontal.** They are on different
   layers.
6. **Every via touches only its own net.** Each sits at the intersection of its
   own net's column and its own net's track row.
7. **Pads.** Column spacing is `2p`; the pad row is separated from band 0 by
   `GAP`.

The derangement matters: a section permutation with a fixed point would make
net `k`'s horizontal zero-length and its two vias coincide, so fixed points are
rotated out.

### Why it is hard (all knobs legitimate)

| knob | how |
|---|---|
| zero slack | `p = 0.42`, `via_outer = 0.30`, clearance `0.10` → `0.12 mm` spare between adjacent vias. There is no legal position to nudge into; a router off the lattice by a few µm fails. |
| forced column changes | an independent derangement per section, so no net can be routed as a straight shot, and a wrong early column choice propagates. |
| shared 1-wide bottleneck | in every inter-band gap a **toothed wall** leaves exactly `n` slots of width `p`, one per net. All `n` nets must thread the *same* boundary, each in its own slot → wrong early decisions wall off later nets and force rip-up. |
| sealed box | an outer ring around the sides and the regions above/below the pad rows, so the combs cannot be bypassed by routing around them. |
| dense fine-pitch fanout | `fanout_block` fields: a BGA-like grid where each net owns a column, with pad/via/trace gaps of `pitch - 0.30 = 0.20 mm` and rows in disjoint `y` bands. |
| layer restriction | every layer outside a box's pair is **walled off across the whole box footprint**, so those nets have exactly two usable layers. This is structural because the board schema has no per-net layer-mask field. |
| mixed via cost | some layers carry `cost_multiplier = 1.6` and `0.5 oz` copper, so vias into them are expensive but still legal. |
| scale | up to 1,920 nets / 3,840 terminals / 39,669 keepouts on a 12-layer board. |

The boards are deliberately large (up to `519 x 558 mm`). The terminal counts
cannot fit in a realistic outline at these design rules; these are stress
inputs for the search, not fabrication candidates.

## The certificate format

`board.solution.json`, schema `copperline/torture-solution/1`:

```jsonc
{
  "schema": "copperline/torture-solution/1",
  "board": "board.json",
  "board_sha256": "65840417...",     // binds the certificate to that exact board
  "generator": "bench/gen/torture_lib.py",
  "units": "mm",
  "clearance_mm": 0.1,
  "trace_width_mm": 0.15,
  "via_outer_mm": 0.3,
  "via_hole_mm": 0.15,
  "note": "Hidden solution: a complete, pairwise-disjoint Manhattan routing ...",
  "stats": {                          // summary, also used by the report
    "nets": 110, "traces": 550, "vias": 440,
    "total_length_mm": 17498.4,
    "longest_net_mm": 269.04,
    "median_net_mm": 155.64
  },
  "nets": [
    {
      "net": "P0_000",
      "length_mm": 256.44,
      "traces": [
        {"layer": 1, "x1_mm": 94.97, "y1_mm": 3.3,
         "x2_mm": 94.97, "y2_mm": 50.29, "width_mm": 0.15},
        {"layer": 0, "x1_mm": 94.97, "y1_mm": 50.29,
         "x2_mm": 3.83,  "y2_mm": 50.29, "width_mm": 0.15}
      ],
      "vias": [
        {"x_mm": 94.97, "y_mm": 50.29, "top_layer": 0, "bottom_layer": 1,
         "outer_mm": 0.3, "hole_mm": 0.15}
      ]
    }
  ]
}
```

`board_sha256` is what makes this a certificate and not a comment: it pins the
certificate to one exact board file, so editing the board invalidates the
certificate rather than silently changing what was proven. A consumer can check
`sha256(board.json) == certificate.board_sha256` and then verify the geometry.

To reproduce the proof for a board, apply the certificate's traces and vias to
`board.json` and run the router's verifier — that is exactly what
`proof.json` already is:

```powershell
build\router.exe verify bench\torture\torture-4l-bga\proof.json --json
```

`ok: true` means the router's own verifier independently agrees that every net
is connected and that no clearance rule is broken.

## Board format

Native JSON, schema `copperline/board/1`. JSON was chosen over `.kicad_pcb`
deliberately: KiCad layer numbering is not `0..N-1` for more than two layers
(`B.Cu = 31`, inner layers `In1.Cu`, ...), so hand-emitting a correct 12-layer
KiCad file multiplied the chance of a format bug for zero benefit. The router
imports JSON natively, and JSON expresses multi-layer geometry, keepouts and
planes directly.

One schema detail worth knowing: terminal `id` is **global across the board**
(`src/board.cpp:315` throws `duplicate terminal id`), not per net. The emitter
therefore carries one counter across all nets.

## Design rules

| parameter | value | reason |
|---|---|---|
| clearance | 0.10 mm | HDI-class, and comfortably above what the geometry needs |
| trace width | 0.15 mm | `src/rules.cpp:504` enforces a hard 0.15 mm ampacity floor; anything thinner fails `verify` |
| pad | 0.30 mm | round |
| via | 0.30 / 0.15 mm | outer / drill |
| column pitch | 0.42 mm | `p - via_outer = 0.12 > clearance`, zero slack |

## Regenerate

```powershell
cd D:\CodeProjects\router

# 1. library self-tests -- prints ALL LIB TESTS PASSED
python bench\gen\test_torture_lib.py

# 2. all five boards: build, certificate, proof, both oracles
python bench\gen\build_corpus.py --no-route

# one board at a time
python bench\gen\build_corpus.py torture-2l-narrow --no-route

# 3. short route smoke (1 epoch / 30 s / 400 MB)
python bench\gen\smoke_route.py

# 4. rebuild the report from the artifacts
python bench\gen\report.py
```

Boards are deterministic: every permutation is derived from a per-board seed,
so regeneration reproduces identical coordinates (and an identical board
hash).

## Validation status

Every board in this corpus was validated three ways, and all three pass:

1. **My own checker** (`check.json`) — re-derives every pad/trace/via from the
   emitted JSON, checks all pairs with an exact sweep-and-prune, checks
   connectivity by union-find. Reports the true minimum inter-net gap.
2. **`router analyze`** — parses the board; layer / net / terminal counts match
   the generator exactly; zero import warnings.
3. **`router verify` on `proof.json`** — `ok=true`, `connected=true`,
   `legal=true`, zero violations on all five boards.

Nothing in the corpus is unvalidated. See `CORPUS_REPORT.md` for per-board
numbers, including the shortest-budget routing smoke results.

## Honest limitations

* **No electrical validity is claimed.** Nets carry current/voltage fields so
  the width and impedance machinery has something to read, and some are named
  like differential pairs, but no impedance, crosstalk, timing or SI model was
  solved. The brief allows diff-pair-ish naming "for flavour" as long as no
  electrical claim is made — so none is made.
* **Routability is proven for the hidden solution, not for every solution.**
  The certificate proves *a* legal routing exists. It does not prove any
  particular router will find one within a given budget — and the smoke runs
  show the router does not at 30 s, which is the intended hardness.
* **The clearance model is conservative.** Circles are tested as their bounding
  squares, so a solution that passes this checker also passes an exact
  round-copper DRC. The reported minimum gap is therefore a lower bound; it can
  understate the true gap but never overstate it.
* **`verify`'s own verdict depends on the ampacity floor.** Trace width is
  0.15 mm to satisfy `src/rules.cpp:504`; a thinner corpus would be legal by
  clearance but rejected by the width rule.