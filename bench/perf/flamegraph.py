#!/usr/bin/env python3
"""flamegraph.py — turn a Copperline route report (or perf-sampler summary) into a
self-contained SVG "call-flame-style" stage chart plus a stacked-bar summary.

WHAT THIS IS AND IS NOT
-----------------------
The router does not ship call-stack samples, so this is NOT a CPU flamegraph of
functions. It is a flame-style rendering of the router's OWN stage clocks, which it
prints on stderr with --time-stages:

    {"event":"stage_timings", "escape_ms":..., "workers_ms":..., "graph_ms":...}
    {"event":"cli_timings",   "import_ms":..., "cli_verify_ms":...}

Two different kinds of number live in that event, and mixing them would produce a
chart that lies about where time goes:

  * WALL-CLOCK STAGES — escape, taskgen, batch, workers, arbiter, recovery,
    materialize, tuning, attribution, verify, optimizer, hash. These are sequential
    boundaries taken from one thread's clock (src/engine.cpp:652..2957). Their sum is
    ~= stats.time_ms, so they tile the engine's timeline.

  * THREAD-SUMMED SUB-PHASES — guide, graph, soft, astar, fill (RoutePhaseTiming,
    include/router/parallel.h:330-336) and all gb_* counters (src/sparse_graph.cpp).
    These are accumulated by every worker thread via atomic fetch_add, so with 8
    threads they can total MORE than the wall-clock stage that contains them. They
    are nested under `workers` and drawn as CPU-sum, explicitly labelled.

So the chart nests: engine total -> wall stages -> (workers -> thread-summed
sub-phases). Widths are honest per level; a child can be wider than 100% of its
parent only for thread-summed nodes, and those are hatched + labelled "CPU-sum".

Usage (stdlib only):
    python bench/perf/flamegraph.py                     # newest report under bench/
    python bench/perf/flamegraph.py <report.json|summary.json|.err>
    python bench/perf/flamegraph.py <file> --outdir bench/perf/out --open

Exit codes: 0 ok, 2 unreadable input / no stage timings found.
"""

from __future__ import annotations

import argparse
import html
import json
import os
import sys
from pathlib import Path

# --------------------------------------------------------------------------------------
# Stage taxonomy. Order matters: it is the assembly order in src/engine.cpp.
# --------------------------------------------------------------------------------------

# Sequential wall-clock engine stages, in execution order.
WALL_STAGES = [
    ("escape_ms", "escape"),
    ("taskgen_ms", "taskgen"),
    ("batch_ms", "batch"),
    ("workers_ms", "workers"),
    ("arbiter_ms", "arbiter"),
    ("recovery_ms", "recovery"),
    ("materialize_ms", "materialize"),
    ("tuning_ms", "tuning"),
    ("attribution_ms", "attribution"),
    ("verify_ms", "verify"),
    ("optimizer_ms", "optimizer"),
    ("hash_ms", "hash"),
]

# Worker-internal, thread-summed (CPU-ish, can exceed the wall stage). Nested under workers.
CPU_SUM_UNDER_WORKERS = [
    ("graph_ms", "graph (build)"),
    ("guide_ms", "guidance"),
    ("soft_ms", "soft-cost"),
    ("astar_ms", "astar"),
    ("fill_ms", "fill"),
]

# Sparse-graph build sections (src/sparse_graph.cpp), also thread-summed; nested under graph.
GRAPH_SECTIONS = [
    ("gb_edges_ms", "edges"),
    ("gb_via_ms", "vias"),
    ("gb_nodes_ms", "nodes"),
    ("gb_final_ms", "finalize"),
    ("gb_obstacles_ms", "obstacles"),
    ("gb_bases_ms", "bases"),
]

# CLI wrapper stages (src/main.cpp:1519-1528). Separate timeline from the engine.
CLI_STAGES = [
    ("import_ms", "import"),
    ("cli_verify_ms", "cli verify"),
    ("report_json_ms", "report json"),
    ("serialize_write_ms", "serialize"),
]

BOOKKEEPING = {
    "event", "threads", "epochs", "tasks_total", "task_calls", "gb_calls",
    "gb_nodes_total", "gb_edges_total", "gb_aligned_edges", "gb_knn_edges", "gb_via_edges",
    "board_bytes", "output_bytes",
}

PALETTE = {
    "escape": "#c2410c",
    "taskgen": "#a16207",
    "batch": "#4d7c0f",
    "workers": "#0f766e",
    "arbiter": "#7e22ce",
    "recovery": "#b91c1c",
    "materialize": "#1d4ed8",
    "tuning": "#0e7490",
    "attribution": "#9333ea",
    "verify": "#b45309",
    "optimizer": "#166534",
    "hash": "#475569",
}
CPU_SUM_COLOR = "#64748b"
GRAPH_COLOR = "#94a3b8"


# --------------------------------------------------------------------------------------
# Input discovery / parsing
# --------------------------------------------------------------------------------------

def repo_root(start: Path) -> Path:
    """Walk up until a directory containing bench/corpus.json is found."""
    p = start.resolve()
    for cand in [p] + list(p.parents):
        if (cand / "bench" / "corpus.json").exists():
            return cand
    return start.resolve()


def parse_events(path: Path) -> dict:
    """Extract stage_timings / cli_timings / epoch events from a .err or .stdout log."""
    stages, cli, epochs = None, None, []
    with path.open("r", encoding="utf-8", errors="replace") as fh:
        for line in fh:
            s = line.strip()
            if not s.startswith("{"):
                continue
            try:
                obj = json.loads(s)
            except json.JSONDecodeError:
                continue
            ev = obj.get("event")
            if ev == "stage_timings":
                stages = obj
            elif ev == "cli_timings":
                cli = obj
            elif ev == "epoch":
                epochs.append(obj)
    return {"stage_timings": stages, "cli_timings": cli, "epochs": epochs}


def load_source(path: Path) -> dict:
    """Load a source and normalise to {stages, cli, route, wall_hint, origin}.

    Accepts: a perf-sampler summary.json, a bare stage_timings JSON, a route report
    JSON (which has no stage data — we then look for a sibling .err), or a raw .err.
    """
    path = path.resolve()
    out = {"origin": str(path), "stages": None, "cli": None, "route": None, "wall_hint": None}

    if path.suffix.lower() in {".err", ".log", ".stdout"}:
        ev = parse_events(path)
        out["stages"] = ev["stage_timings"]
        out["cli"] = ev["cli_timings"]
        return out

    try:
        raw = json.loads(path.read_text(encoding="utf-8", errors="replace"))
    except (OSError, json.JSONDecodeError) as exc:
        raise SystemExit(f"flamegraph: cannot read {path}: {exc}")

    if not isinstance(raw, dict):
        raise SystemExit(f"flamegraph: {path} is not a JSON object")

    # 1) perf-sampler summary (schema copperline/perf-sampler/1)
    if raw.get("schema") == "copperline/perf-sampler/1":
        out["stages"] = raw.get("stage_timings")
        out["cli"] = raw.get("cli_timings")
        out["wall_hint"] = raw.get("wall_s")
        rep = raw.get("report")
        if isinstance(rep, str) and Path(rep).exists():
            try:
                out["route"] = json.loads(Path(rep).read_text(encoding="utf-8", errors="replace"))
            except (OSError, json.JSONDecodeError):
                pass
        return out

    # 2) a bare stage_timings event object
    if "escape_ms" in raw or raw.get("event") == "stage_timings":
        out["stages"] = raw
        return out

    # 3) a route report (copperline/route-report/1) — stage data lives in the .err
    if raw.get("schema") == "copperline/route-report/1" or "epoch_log" in raw:
        out["route"] = raw
        err = path.with_suffix(".err")
        if err.exists():
            ev = parse_events(err)
            out["stages"] = ev["stage_timings"]
            out["cli"] = ev["cli_timings"]
        if out["stages"] is None:
            # The JSON body also carries an aggregate engine time we can fall back to.
            stats = raw.get("stats") or {}
            if isinstance(stats.get("time_ms"), (int, float)):
                out["wall_hint"] = float(stats["time_ms"]) / 1000.0
        return out

    raise SystemExit(
        f"flamegraph: {path} is not a route report, perf-sampler summary or stage-timings "
        f"event (schema={raw.get('schema')!r})"
    )


def find_newest_source(root: Path) -> Path:
    """Newest artifact that actually carries stage timings, preferring rich sources.

    Ranked rather than "newest file wins": a fragment like cli_timings.json sits next to
    a perfectly good summary.json and would otherwise shadow it.
    """
    ranked: list[tuple[int, float, Path]] = []
    for base in (root / "bench" / "out", root / "bench" / "perf" / "out"):
        if not base.is_dir():
            continue
        for p in base.rglob("*"):
            if not p.is_file():
                continue
            try:
                mtime = p.stat().st_mtime
            except OSError:
                continue
            name, suf = p.name, p.suffix.lower()

            # Tier 0: perf-sampler summaries (stage_timings + cli_timings + wall_s).
            # A selftest summary carries no stage data, so it must not win the ranking.
            if name == "summary.json":
                try:
                    blob = json.loads(p.read_text(encoding="utf-8", errors="replace"))
                except (OSError, json.JSONDecodeError):
                    continue
                if isinstance(blob, dict) and blob.get("stage_timings"):
                    ranked.append((0, mtime, p))
                continue
            # Tier 1: stderr logs that contain the stage_timings event.
            if suf in {".err", ".log"}:
                try:
                    if "stage_timings" in p.read_text(encoding="utf-8", errors="replace"):
                        ranked.append((1, mtime, p))
                except OSError:
                    pass
                continue
            # Tier 2: a stage_timings event dumped on its own.
            if name == "stage_timings.json":
                ranked.append((2, mtime, p))
                continue
            # Tier 3: route reports (no stage data, but we may find a sibling .err).
            if suf == ".json":
                try:
                    head = p.read_text(encoding="utf-8", errors="replace")[:4000]
                except OSError:
                    continue
                if "copperline/route-report/1" in head:
                    ranked.append((3, mtime, p))

    if not ranked:
        raise SystemExit(
            "flamegraph: no stage timings found on disk. Run the router with "
            "--time-stages (e.g. pwsh bench/perf/sample.ps1 -Board drone-arm-main) "
            "or pass an explicit report path."
        )
    ranked.sort(key=lambda t: (t[0], -t[1]))
    return ranked[0][2]


# --------------------------------------------------------------------------------------
# Tree construction
# --------------------------------------------------------------------------------------

def num(d: dict, key: str):
    v = d.get(key)
    if isinstance(v, bool):
        return None
    if isinstance(v, (int, float)):
        return float(v)
    return None


def build_tree(src: dict) -> dict:
    stages = src.get("stages") or {}
    cli = src.get("cli") or {}

    wall_children = []
    wall_total = 0.0
    workers_node = None
    escape_node = None
    for key, label in WALL_STAGES:
        ms = num(stages, key)
        if ms is None:
            continue
        node = {"name": label, "key": key, "ms": ms, "kind": "wall", "children": []}
        wall_total += ms
        if key == "workers_ms":
            workers_node = node
        elif key == "escape_ms":
            escape_node = node
        wall_children.append(node)

    # RoutePhaseTiming (guide/graph/soft/astar/fill) is accumulated inside worker
    # threads, so it nests under `workers`. Its gb_* sections are NOT nested here: they
    # are their own node below, and showing them under both would double-count the same
    # measurement in one picture.
    if workers_node is not None:
        for key, label in CPU_SUM_UNDER_WORKERS:
            ms = num(stages, key)
            if ms is None or ms <= 0:
                continue
            workers_node["children"].append(
                {"name": label, "key": key, "ms": ms, "kind": "cpu_sum", "children": []}
            )

    # The gb_* counters are PROCESS-WIDE cumulators reset once at engine start
    # (src/engine.cpp:410) and reported at the end — they are not scoped to one stage.
    # Empirically gb_edges_ms can be tens of seconds while workers_ms is exactly 0
    # (escape-stage-only runs, measured), so attaching them to `workers` would be a
    # lie. They get their own top-level node instead, attributed by measured evidence.
    gb_total = 0.0
    gb_children = []
    for gkey, glabel in GRAPH_SECTIONS:
        gms = num(stages, gkey)
        if gms is None or gms <= 0:
            continue
        gb_children.append(
            {"name": glabel, "key": gkey, "ms": gms, "kind": "cpu_sum", "children": []}
        )
        gb_total += gms

    gb_node = None
    if gb_children:
        workers_ms = num(stages, "workers_ms") or 0.0
        # A thread-summed child is EXPECTED to be ~N_threads x its wall parent, so no
        # upper bound may be applied here — doing so previously pushed the graph builds
        # out of `workers` and into `escape` even though gb_total/8 ≈ workers_ms
        # (62,023 / 8 ≈ 7,753 vs workers 6,720 ms, measured). Pick the stage that could
        # have run them: the epoch loop if it ran at all, else escape.
        if workers_ms > 0:
            host, host_name = workers_node, "workers"
        elif escape_node is not None:
            host, host_name = escape_node, "escape"
        else:
            host, host_name = None, None

        gb_node = {
            "name": "sparse-graph builds (gb_*)",
            "key": "gb_total",
            "ms": gb_total,
            "kind": "cpu_sum",
            "children": gb_children,
            "attributed_to": host_name,
        }
        if host is not None:
            host["children"].append(gb_node)

    if wall_total <= 0:
        raise SystemExit(
            "flamegraph: no stage timings found. This report predates --time-stages; "
            "re-run the router with --time-stages (or use bench/perf/sample.ps1)."
        )

    root = {
        "name": "engine.run()",
        "key": "engine",
        "ms": wall_total,
        "kind": "total",
        "children": wall_children,
    }
    # Unattributable gb_* still get drawn, so nothing measured is silently hidden.
    if gb_node is not None and gb_node.get("attributed_to") is None:
        root["children"].append(gb_node)

    cli_root = None
    cli_children = []
    cli_total = 0.0
    for key, label in CLI_STAGES:
        ms = num(cli, key)
        if ms is None:
            continue
        cli_children.append({"name": label, "key": key, "ms": ms, "kind": "cli", "children": []})
        cli_total += ms
    if cli_children:
        cli_root = {
            "name": "cli wrapper",
            "key": "cli",
            "ms": cli_total,
            "kind": "total",
            "children": cli_children,
        }

    return {"root": root, "cli_root": cli_root, "stages": stages, "cli": cli, "src": src}


def walk(node: dict, depth: int = 0):
    yield node, depth
    for ch in node.get("children", []):
        yield from walk(ch, depth + 1)


# --------------------------------------------------------------------------------------
# Geometry
# --------------------------------------------------------------------------------------

W = 1180
PAD_L = 24
PAD_R = 24
LABEL_W = 250        # left label column
BAR_X = PAD_L + LABEL_W
BAR_R = 24
NUM_W = 168          # right-hand numeric column; bars may never extend into it
ROW_H = 30           # one row per node => never overlaps
TOP = 108
LEGEND_H = 86
AXIS_H = 30

# How wide a bar may be, as a multiple of the parent, for thread-summed children.
MAX_BAR_SPAN = 1.0


def assign_rows(root: dict) -> tuple[list[dict], int]:
    """Flatten the tree depth-first, giving EVERY node its own row.

    A real flame layout shares a row between siblings, but with 12 wall stages whose
    widths differ by 5 orders of magnitude (escape 147 s vs hash 0.29 ms) sibling
    sharing produces sub-pixel bars and colliding labels. One node per row keeps every
    measurement legible and cannot overlap.
    """
    rows: list[dict] = []

    def visit(node, depth, parent_total):
        rows.append({"node": node, "depth": depth, "parent_total": parent_total})
        kids = sorted(node.get("children", []), key=lambda c: -c["ms"])
        for k in kids:
            if k["ms"] > 0:
                visit(k, depth + 1, node["ms"])

    visit(root, 0, root["ms"])
    return rows, max((r["depth"] for r in rows), default=0)


def svg_doc(model: dict, title: str) -> str:
    root = model["root"]
    cli_root = model["cli_root"]
    rows, max_depth = assign_rows(root)
    cli_rows, _ = assign_rows(cli_root) if cli_root else ([], 0)

    body_h = len(rows) * ROW_H
    cli_h = (28 + len(cli_rows) * ROW_H) if cli_root else 0
    total_h = TOP + body_h + cli_h + LEGEND_H + AXIS_H + 16
    span = W - BAR_X - BAR_R - NUM_W      # reserve the numeric column: no overlap possible

    def esc(s: object) -> str:
        return html.escape(str(s), quote=True)

    out: list[str] = []
    out.append(
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{total_h}" '
        f'viewBox="0 0 {W} {total_h}" font-family="ui-monospace, SFMono-Regular, '
        f'Menlo, Consolas, monospace" role="img" aria-label="{esc(title)}">'
    )
    out.append("<style>"
               ".ttl{font-size:16px;font-weight:700;fill:#0f172a}"
               ".sub{font-size:11px;fill:#475569}"
               ".ax{font-size:10px;fill:#64748b}"
               ".lb{font-size:11px;fill:#0f172a}"
               ".lb2{font-size:11px;fill:#0f172a;font-weight:700}"
               ".lbw{font-size:10.5px;fill:#ffffff;font-weight:700}"
               ".hatch{fill:url(#cpuhatch)}"
               "</style>")
    out.append("<defs>")
    out.append(
        '<pattern id="cpuhatch" width="6" height="6" patternUnits="userSpaceOnUse" '
        'patternTransform="rotate(45)">'
        '<rect width="6" height="6" fill="#64748b" opacity="0.18"/>'
        '<line x1="0" y1="0" x2="0" y2="6" stroke="#334155" stroke-width="1.8" opacity="0.5"/>'
        "</pattern>"
    )
    out.append("</defs>")
    out.append(f'<rect width="{W}" height="{total_h}" fill="#ffffff"/>')

    # ---- header
    out.append(f'<text x="{PAD_L}" y="28" class="ttl">{esc(shorten(title, 96))}</text>')
    out.append(
        f'<text x="{PAD_L}" y="48" class="sub">Stage-level flame view of the router\'s own '
        f'--time-stages clocks. NOT a call-stack CPU profile.</text>'
    )
    origin = model["src"].get("origin", "")
    out.append(f'<text x="{PAD_L}" y="65" class="sub">source: {esc(shorten(origin, 100))}</text>')
    out.append(
        f'<text x="{PAD_L}" y="82" class="sub">engine total {root["ms"]:,.1f} ms across '
        f'{len(root["children"])} wall-clock stages'
        + (f' &#183; cli wrapper {cli_root["ms"]:,.1f} ms (separate timeline)' if cli_root else "")
        + "</text>"
    )
    # column captions
    out.append(f'<text x="{PAD_L}" y="{TOP - 12}" class="ax">stage</text>')
    out.append(
        f'<text x="{BAR_X}" y="{TOP - 12}" class="ax">'
        f'width proportional to its parent; % of parent shown at right of each bar</text>'
    )

    def draw(rows_in, y0, master_label):
        for i, r in enumerate(rows_in):
            node = r["node"]
            y = y0 + i * ROW_H
            depth = r["depth"]
            parent_total = r["parent_total"]
            kind = node["kind"]

            frac = (node["ms"] / parent_total) if parent_total else 0.0
            bar_w = max(2.0, span * min(frac, MAX_BAR_SPAN))
            x = BAR_X + depth * 14
            bar_w = min(bar_w, W - BAR_R - NUM_W - x)

            # ---- left label
            indent = PAD_L + depth * 14
            lbl_cls = "lb2" if kind in ("total",) else "lb"
            out.append(
                f'<text x="{indent}" y="{y + ROW_H - 11}" class="{lbl_cls}">'
                f'{esc(shorten(node["name"], 34))}</text>'
            )

            # ---- bar
            if kind == "cpu_sum":
                fill = GRAPH_COLOR if node["key"].startswith("gb_") else CPU_SUM_COLOR
                out.append(
                    f'<rect x="{x:.1f}" y="{y + 5}" width="{bar_w:.2f}" height="{ROW_H - 12}" '
                    f'fill="{fill}" opacity="0.30" stroke="#334155" stroke-width="0.7" rx="1"/>'
                )
                out.append(
                    f'<rect x="{x:.1f}" y="{y + 5}" width="{bar_w:.2f}" height="{ROW_H - 12}" '
                    f'class="hatch" rx="1"/>'
                )
            else:
                fill = PALETTE.get(node["key"], "#0f766e")
                out.append(
                    f'<rect x="{x:.1f}" y="{y + 5}" width="{bar_w:.2f}" height="{ROW_H - 12}" '
                    f'fill="{fill}" rx="1.5"/>'
                )

            # ---- right-hand numeric column (always outside the bar: no overlap possible)
            pct = f"{frac*100:.1f}%" if kind != "total" else "100%"
            txt = f"{node['ms']:,.1f} ms ({pct})"
            if kind == "cpu_sum":
                txt += "  CPU-sum"
            out.append(
                f'<text x="{W - BAR_R}" y="{y + ROW_H - 11}" class="ax" '
                f'text-anchor="end">{esc(txt)}</text>'
            )
            out.append(
                f'<title>{esc(node["name"])}: {node["ms"]:,.3f} ms'
                + (f" ({pct} of parent)" if kind != "total" else "")
                + ("; thread-summed over workers, not wall time" if kind == "cpu_sum" else "")
                + "</title>"
            )

    draw(rows, TOP, "engine")

    # ---- CLI panel
    y_cli = TOP + body_h + 10
    if cli_root:
        out.append(
            f'<line x1="{PAD_L}" y1="{y_cli - 6}" x2="{W - PAD_R}" y2="{y_cli - 6}" '
            f'stroke="#cbd5e1" stroke-width="1"/>'
        )
        out.append(
            f'<text x="{PAD_L}" y="{y_cli + 12}" class="lb2">cli wrapper '
            f'{cli_root["ms"]:,.1f} ms  (import + serialize; outside engine.run)</text>'
        )
        draw(cli_rows, y_cli + 20, "cli")

    # ---- legend
    ly = total_h - AXIS_H - LEGEND_H + 16
    out.append(f'<text x="{PAD_L}" y="{ly}" class="ax" font-weight="700">legend</text>')
    ly += 18
    items = [
        ("wall-clock stage (sequential, one thread)", PALETTE["escape"], None),
        ("thread-summed sub-phase, CPU-sum over workers (not wall time)",
         CPU_SUM_COLOR, "hatch"),
        ("sparse-graph build section, thread-summed", GRAPH_COLOR, "hatch"),
    ]
    for text, colr, mode in items:
        if mode == "hatch":
            out.append(f'<rect x="{PAD_L}" y="{ly - 10}" width="16" height="11" fill="{colr}" '
                       f'opacity="0.30" stroke="#334155" stroke-width="0.7"/>')
            out.append(f'<rect x="{PAD_L}" y="{ly - 10}" width="16" height="11" class="hatch"/>')
        else:
            out.append(f'<rect x="{PAD_L}" y="{ly - 10}" width="16" height="11" fill="{colr}"/>')
        out.append(f'<text x="{PAD_L + 24}" y="{ly}" class="ax">{esc(text)}</text>')
        ly += 17

    out.append(
        f'<text x="{PAD_L}" y="{total_h - 10}" class="ax">'
        f"Sibling bars are not packed side by side: wall stages differ by 5 orders of "
        f"magnitude here, so each node gets its own row to keep every value readable. "
        f"Hatched rows are summed across 8 worker threads and must never be added to wall time."
        f"</text>"
    )
    out.append("</svg>")
    return "\n".join(out)


def shorten(s: str, n: int) -> str:
    s = str(s)
    return s if len(s) <= n else "…" + s[-(n - 1):]


# --------------------------------------------------------------------------------------
# Stacked-bar summary (companion SVG)
# --------------------------------------------------------------------------------------

def stacked_bar_svg(model: dict, title: str) -> str:
    root = model["root"]
    stages = model["stages"]
    w, row_h = 1180, 30
    top = 78
    total = root["ms"]
    n = len(root["children"])
    h = top + row_h * 2 + 150

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
           f'viewBox="0 0 {w} {h}" font-family="ui-monospace, Menlo, Consolas, monospace" '
           f'role="img" aria-label="stacked stage budget">']
    out.append("<style>.t{font-size:16px;font-weight:700;fill:#0f172a}"
               ".s{font-size:11px;fill:#475569}.a{font-size:10.5px;fill:#64748b}"
               ".k{font-size:11px;fill:#0f172a}</style>")
    out.append(f'<rect width="{w}" height="{h}" fill="#ffffff"/>')
    out.append(f'<text x="24" y="30" class="t">{html.escape(title)} — stacked stage budget</text>')
    out.append(f'<text x="24" y="48" class="s">100% = engine stage total '
               f'{total:,.1f} ms. Sequential wall stages only; thread-summed '
               f'sub-phases excluded (they would double-count).</text>')

    x = 24.0
    span = w - 48.0
    y = top
    for ch in root["children"]:
        frac = ch["ms"] / total if total else 0
        bw = span * frac
        colr = PALETTE.get(ch["key"], "#475569")
        out.append(f'<rect x="{x:.2f}" y="{y}" width="{bw:.2f}" height="{row_h}" '
                   f'fill="{colr}"><title>{html.escape(ch["name"])}: {ch["ms"]:,.1f} ms '
                   f'({frac*100:.2f}%)</title></rect>')
        if bw > 46:
            out.append(f'<text x="{x + 5:.2f}" y="{y + 19}" font-size="10.5" '
                       f'fill="#ffffff" font-weight="700">{frac*100:.1f}%</text>')
        x += bw

    # legend rows: top stages with absolute ms
    ly = y + row_h + 26
    out.append(f'<text x="24" y="{ly}" class="a" font-weight="700">stage budget '
               f'(descending)</text>')
    ly += 16
    for ch in sorted(root["children"], key=lambda c: -c["ms"]):
        colr = PALETTE.get(ch["key"], "#475569")
        out.append(f'<rect x="24" y="{ly - 10}" width="11" height="11" fill="{colr}"/>')
        out.append(f'<text x="43" y="{ly}" class="k">{html.escape(ch["name"])}</text>')
        out.append(f'<text x="190" y="{ly}" class="a">{ch["ms"]:,.1f} ms</text>')
        out.append(f'<text x="320" y="{ly}" class="a">{100*ch["ms"]/total:.2f}% of engine</text>')
        ly += 15
    out.append("</svg>")
    return "\n".join(out)


# --------------------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------------------

def main(argv: list[str]) -> int:
    here = Path(__file__).resolve().parent
    ap = argparse.ArgumentParser(
        description="Render router stage timings as a flame-style SVG + stacked bar (stdlib only).",
        epilog="This is a stage-level view, not a call-stack profile — the router emits no "
               "stack samples (see bench/perf/sample.ps1 for why ETW is unavailable here).",
    )
    ap.add_argument("source", nargs="?", help="report/summary/.err path (default: newest on disk)")
    ap.add_argument("--outdir", default=str(here / "out"), help="output directory")
    ap.add_argument("--tag", default="", help="filename tag (default: derived from source)")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args(argv)

    root = repo_root(here)
    src_path = Path(args.source).expanduser() if args.source else find_newest_source(root)
    model = build_tree(load_source(src_path))

    outdir = Path(args.outdir).expanduser().resolve()
    outdir.mkdir(parents=True, exist_ok=True)
    tag = args.tag or src_path.parent.name + "-" + src_path.stem
    tag = "".join(c if c.isalnum() or c in "-_." else "_" for c in tag)

    title = f"router stages — {src_path.parent.name}/{src_path.name}"
    flame = svg_doc(model, title)
    bar = stacked_bar_svg(model, title)

    f1 = outdir / f"flame-{tag}.svg"
    f2 = outdir / f"stack-{tag}.svg"
    f1.write_text(flame, encoding="utf-8")
    f2.write_text(bar, encoding="utf-8")

    if not args.quiet:
        r = model["root"]
        print(f"source : {src_path}")
        print(f"engine : {r['ms']:,.1f} ms over {len(r['children'])} wall stages")
        for ch in sorted(r["children"], key=lambda c: -c["ms"])[:5]:
            print(f"   {ch['name']:<14} {ch['ms']:>12,.1f} ms  {100*ch['ms']/r['ms']:6.2f}%")
        if model["cli_root"]:
            print(f"cli    : {model['cli_root']['ms']:,.1f} ms")
        print(f"wrote  : {f1}")
        print(f"wrote  : {f2}")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except SystemExit:
        raise
    except BrokenPipeError:
        sys.exit(0)