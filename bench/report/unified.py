#!/usr/bin/env python3
"""unified.py — one unified performance report across every router bench run on disk.

Scans
    bench/out/**/            (harness runs: bench/run.ps1)
    bench/out/*.json         (loose reports a sibling may have dropped)
    bench/perf/out/**/       (sampler runs: bench/perf/sample.ps1)
and emits, in ONE pass:
    bench/report/out/UNIFIED.md    ranked markdown table + per-board stage sinks
    bench/report/out/UNIFIED.html  self-contained page (inline CSS/SVG, no CDN)
    bench/report/out/unified.json  the same data, machine-readable

It reads files only. It never launches the router unless you pass --run, and even then
it delegates to bench/perf/sample.ps1 rather than building a command line itself.

Honesty rules (enforced in code, not just in prose):
  * A field missing from a report becomes None and renders as an em dash, never a guess.
  * Stage data appears in two kinds that must never be summed: sequential wall stages
    (escape/workers/verify/...) and thread-summed CPU-sum counters (guide/graph/gb_*).
    Stage shares are computed against wall time only.
  * A run with no stage data reports "no stage data" instead of a zero-filled budget.

Usage (stdlib only, ~1 s on the existing corpus):
    python bench/report/unified.py
    python bench/report/unified.py --dry-run           # scan + print, write nothing
    python bench/report/unified.py --json-only
    python bench/report/unified.py --run drone-arm-main --timeout 120 --tag unified
"""

from __future__ import annotations

import argparse
import html
import json
import os
import subprocess
import sys
from pathlib import Path

# --------------------------------------------------------------------------------------
# Stage taxonomy — shared semantics with bench/perf/flamegraph.py
# --------------------------------------------------------------------------------------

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

CPU_SUM_STAGES = [
    ("graph_ms", "graph"),
    ("guide_ms", "guidance"),
    ("soft_ms", "soft-cost"),
    ("astar_ms", "astar"),
    ("fill_ms", "fill"),
    ("gb_edges_ms", "gb.edges"),
    ("gb_via_ms", "gb.vias"),
    ("gb_nodes_ms", "gb.nodes"),
    ("gb_final_ms", "gb.finalize"),
    ("gb_obstacles_ms", "gb.obstacles"),
    ("gb_bases_ms", "gb.bases"),
]

STAGE_COLORS = {
    "escape": "#c2410c", "taskgen": "#a16207", "batch": "#4d7c0f", "workers": "#0f766e",
    "arbiter": "#7e22ce", "recovery": "#b91c1c", "materialize": "#1d4ed8",
    "tuning": "#0e7490", "attribution": "#9333ea", "verify": "#b45309",
    "optimizer": "#166534", "hash": "#475569",
}

DASH = "—"


# --------------------------------------------------------------------------------------
# Discovery
# --------------------------------------------------------------------------------------

def repo_root(start: Path) -> Path:
    p = start.resolve()
    for cand in [p] + list(p.parents):
        if (cand / "bench" / "corpus.json").exists():
            return cand
    return start.resolve()


def load_corpus(root: Path) -> dict:
    path = root / "bench" / "corpus.json"
    if not path.exists():
        return {"boards": []}
    try:
        c = json.loads(path.read_text(encoding="utf-8", errors="replace"))
        return c if isinstance(c, dict) else {"boards": []}
    except json.JSONDecodeError:
        return {"boards": []}


def num(v):
    """Return a float if v is a real number, else None. Never coerce strings/nulls."""
    if isinstance(v, bool) or v is None:
        return None
    if isinstance(v, (int, float)):
        return float(v)
    return None


def read_events_log(path: Path) -> dict:
    stages = cli = None
    if not path.exists():
        return {"stages": None, "cli": None}
    try:
        with path.open("r", encoding="utf-8", errors="replace") as fh:
            for line in fh:
                s = line.strip()
                if not s.startswith("{"):
                    continue
                try:
                    o = json.loads(s)
                except json.JSONDecodeError:
                    continue
                ev = o.get("event")
                if ev == "stage_timings":
                    stages = o
                elif ev == "cli_timings":
                    cli = o
    except OSError:
        pass
    return {"stages": stages, "cli": cli}


def stage_rows(stages: dict | None) -> dict:
    """Split stage timings into wall vs cpu-sum, with shares of wall time."""
    if not stages:
        return {"wall": [], "cpu_sum": [], "wall_total_ms": None, "has_data": False}

    wall, cpu = [], []
    for key, label in WALL_STAGES:
        ms = num(stages.get(key))
        if ms is not None:
            wall.append({"key": key, "name": label, "ms": ms, "kind": "wall"})
    for key, label in CPU_SUM_STAGES:
        ms = num(stages.get(key))
        if ms is not None and ms > 0:
            cpu.append({"key": key, "name": label, "ms": ms, "kind": "cpu_sum"})

    wall_total = sum(r["ms"] for r in wall) if wall else None
    if wall_total:
        for r in wall + cpu:
            r["share_pct"] = 100.0 * r["ms"] / wall_total
    return {
        "wall": wall,
        "cpu_sum": cpu,
        "wall_total_ms": wall_total,
        "has_data": bool(wall) or bool(cpu),
    }


_JSON_CACHE: dict[str, object] = {}


def load_json(path: Path | None):
    """Parse a report once. rss2.json alone is 643 KB, so this matters for runtime."""
    if path is None or not path.exists():
        return None
    key = str(path)
    if key in _JSON_CACHE:
        return _JSON_CACHE[key]
    try:
        d = json.loads(path.read_text(encoding="utf-8", errors="replace"))
    except (OSError, json.JSONDecodeError):
        d = None
    _JSON_CACHE[key] = d
    return d


def classify_json(path: Path) -> str | None:
    """Return the report's `schema` string, or None if it is not parseable JSON.

    Full parse on purpose: `schema` sorts near the end of these reports, so peeking at
    the first few KB silently missed real route reports (bench/out/stages-main.json and
    bench/out/perf1/main.json both carry schema at byte ~123k of ~138k).
    """
    d = load_json(path)
    return d.get("schema") if isinstance(d, dict) else None


def blank_run(name: str, root: Path) -> dict:
    return {
        "dir": "",
        "dir_name": name,
        "kind": "unknown",
        "source": "",
        "id": None,
        "group": None,
        "wall_s": None,
        "peak_rss_mb": None,
        "exit": None,
        "tasks_routed": None,
        "tasks_total": None,
        "terminals_connected": None,
        "terminals_total": None,
        "via_count": None,
        "length_mm": None,
        "verifier_ok": None,
        "status": None,
        "epochs": None,
        "engine_time_ms": None,
        "wall_basis": None,
        "stage": {"wall": [], "cpu_sum": [], "wall_total_ms": None, "has_data": False},
        "cli": None,
        "methods": [],
        "notes": [],
    }


def fill_from_route_report(rec: dict, report_path: Path, root: Path) -> bool:
    """Copy every field a route report can supply. Returns True when it was one."""
    rep = load_json(report_path)
    if not isinstance(rep, dict) or rep.get("schema") != "copperline/route-report/1":
        return False
    st = rep.get("stats") or {}
    for key, src in (
        ("tasks_routed", st.get("tasks_routed")),
        ("tasks_total", st.get("tasks_total")),
        ("terminals_connected", rep.get("connected_terminals")),
        ("terminals_total", rep.get("total_terminals")),
        ("via_count", st.get("via_count")),
        ("length_mm", num(st.get("length_mm"))),
        ("verifier_ok", rep.get("verifier_ok")),
        ("status", rep.get("status")),
        ("epochs", st.get("epochs")),
        ("engine_time_ms", num(st.get("time_ms"))),
    ):
        if rec[key] is None and src is not None:
            rec[key] = src
    if rec["source"] == "":
        rec["source"] = (str(report_path.relative_to(root))
                         if report_path.is_relative_to(root) else str(report_path))
    if rec["id"] in (None, rec["dir_name"]):
        rec["id"] = report_path.stem
    if rec["kind"] == "unknown":
        rec["kind"] = "report"
    return True


def attach_stage_timings(rec: dict, run_dir: Path, report_path: Path | None) -> None:
    """Stage timings live on stderr; fall back to a sibling stage_timings.json."""
    logs: list[Path] = []
    if report_path is not None:
        err = run_dir / f"{report_path.stem}.err"
        if err.exists():
            logs.append(err)
    logs += [p for p in sorted(run_dir.glob("*.err")) if p not in logs]
    for lg in logs:
        ev = read_events_log(lg)
        if ev["stages"] is not None:
            rec["stage"] = stage_rows(ev["stages"])
            rec["cli"] = ev["cli"]
            rec["methods"].append("stage-level (--time-stages)")
            return
    loose = run_dir / "stage_timings.json"
    if loose.exists():
        rec["stage"] = stage_rows(load_json(loose))
        rec["methods"].append("stage-level (stage_timings.json)")


def extract_run(run_dir: Path, summary_path: Path | None, root: Path) -> dict | None:
    """Read one run directory into a normalised record. Returns None if it is not a run."""
    rec = blank_run(run_dir.name, root)
    rec["dir"] = (str(run_dir.relative_to(root))
                  if run_dir.is_relative_to(root) else str(run_dir))

    summary = load_json(summary_path)

    # ---------- path A: a perf-sampler summary (has sampled counters + stages)
    if isinstance(summary, dict) and summary.get("schema") == "copperline/perf-sampler/1":
        rec["kind"] = "perf" if summary.get("kind") == "route-profile" else str(summary.get("kind"))
        rec["source"] = (str(summary_path.relative_to(root))
                         if summary_path.is_relative_to(root) else str(summary_path))
        rec["id"] = summary.get("board_id") or summary.get("id") or run_dir.name
        rec["group"] = summary.get("group")
        rec["wall_s"] = num(summary.get("wall_s"))
        rec["wall_basis"] = "sampled process lifetime" if rec["wall_s"] is not None else None
        rec["peak_rss_mb"] = num(summary.get("peak_rss_mb"))
        rec["exit"] = summary.get("exit")
        for k in ("tasks_routed", "tasks_total", "terminals_connected", "terminals_total",
                  "via_count", "length_mm", "verifier_ok", "status", "epochs"):
            rec[k] = summary.get(k)
        rec["engine_time_ms"] = num(summary.get("engine_time_ms"))
        rec["stage"] = stage_rows(summary.get("stage_timings"))
        rec["cli"] = summary.get("cli_timings")
        rec["methods"].append(summary.get("method") or "stage-level + sampled counters")
        sampling = summary.get("sampling") or {}
        if sampling:
            rec["notes"].append(
                f"sampled every {sampling.get('mean_interval_ms', '?')} ms "
                f"({sampling.get('samples', '?')} samples, "
                f"{sampling.get('counter_source', '?')})"
            )
        if rec["kind"] == "selftest":
            rec["notes"].append("synthetic self-test; not a router run")
        return rec

    # ---------- path B: a harness run dir (bench/run.ps1 writes summary.json)
    report_path: Path | None = None
    if isinstance(summary, dict) and "wall_s" in summary:
        rec["wall_s"] = num(summary.get("wall_s"))
        rec["wall_basis"] = "harness wall clock" if rec["wall_s"] is not None else None
        rec["peak_rss_mb"] = num(summary.get("peak_rss_mb"))
        rec["id"] = summary.get("id") or run_dir.name
        rec["group"] = summary.get("group")
        rec["exit"] = summary.get("exit")
        rec["tasks_routed"] = summary.get("tasks_routed")
        rec["tasks_total"] = summary.get("tasks_total")
        for k in ("terminals_connected", "terminals_total", "via_count", "length_mm",
                  "verifier_ok", "status", "epochs"):
            rec[k] = summary.get(k)
        rep = summary.get("report")
        if isinstance(rep, str) and Path(rep).exists():
            report_path = Path(rep)
        rec["source"] = (str(summary_path.relative_to(root))
                         if summary_path.is_relative_to(root) else str(summary_path))
        rec["kind"] = "run"

    if report_path is None:
        for c in sorted(run_dir.glob("*.json")):
            if c.name in {"summary.json", "stage_timings.json", "cli_timings.json"}:
                continue
            if classify_json(c) == "copperline/route-report/1":
                report_path = c
                break

    if report_path is not None:
        fill_from_route_report(rec, report_path, root)

    attach_stage_timings(rec, run_dir, report_path)
    if not rec["stage"]["has_data"]:
        rec["notes"].append("no stage timings (run predates --time-stages)")

    if rec["kind"] == "unknown" and rec["status"] is None:
        return None
    return rec


def scan(root: Path) -> tuple[list[dict], list[dict]]:
    """Scan bench/out and bench/perf/out. Returns (runs, skipped) for transparency.

    Three shapes exist on disk and all three are picked up:
      * a run directory with a summary.json        (bench/run.ps1, sample.ps1)
      * a run directory with only a route report   (bench/out/perf1/main.json)
      * loose <id>.json + <id>.err at the base dir (bench/out/stages-main.json)
    """
    runs: list[dict] = []
    skipped: list[dict] = []
    seen_reports: set[Path] = set()

    for base_rel in ("bench/out", "bench/perf/out"):
        base = root / base_rel
        if not base.is_dir():
            continue

        # ---- run directories, plus one extra level for nested dumps
        dirs = [e for e in sorted(base.iterdir()) if e.is_dir()]
        for d in dirs:
            summary_path = d / "summary.json"
            # Only take the summary path when a summary actually exists. Otherwise
            # extract_run() would grab just the first report in the directory and the
            # outer `continue` would hide the rest (capsweep holds two sweep members).
            if summary_path.exists():
                rec = extract_run(d, summary_path, root)
                if rec is not None:
                    runs.append(rec)
                    continue
            # A dir with no summary may still hold reports inside (perf1/main.json,
            # capsweep/cap256_k12.json + cap512_k24.json). Take EVERY one of them.
            inner = [e for e in sorted(d.iterdir()) if e.is_file() and e.suffix == ".json"]
            got = False
            for f in inner:
                if classify_json(f) != "copperline/route-report/1":
                    continue
                # Build the record from this exact file: with several reports in one
                # directory, extracting "whatever report is in here" is ambiguous.
                rec = blank_run(f.stem, root)
                rec["dir"] = str(d.relative_to(root)) if d.is_relative_to(root) else str(d)
                if not fill_from_route_report(rec, f, root):
                    continue
                rec["dir_name"] = f"{d.name}/{f.stem}"
                rec["notes"] = [n for n in rec["notes"] if "no stage timings" not in n]
                attach_stage_timings(rec, d, f)
                if not rec["stage"]["has_data"]:
                    rec["notes"].append("no stage timings (run predates --time-stages)")
                runs.append(rec)
                seen_reports.add(f.resolve())
                got = True
            if not got:
                skipped.append({"path": str(d.relative_to(root)),
                                "reason": "no route report or perf summary inside"})

        # ---- loose files at the base dir root: <id>.json paired with <id>.err
        for f in sorted(base.glob("*.json")):
            if f.name == "summary.json" or f.resolve() in seen_reports:
                continue
            schema = classify_json(f)
            if schema != "copperline/route-report/1":
                skipped.append({
                    "path": str(f.relative_to(root)),
                    "reason": f"not a route report (schema={schema or 'unknown'})",
                })
                continue
            rec = blank_run(f.stem, root)
            rec["dir"] = ""
            rec["dir_name"] = f.stem
            fill_from_route_report(rec, f, root)
            rec["id"] = f.stem
            attach_stage_timings(rec, base, f)
            rec["notes"] = [n for n in rec["notes"] if "no stage timings" not in n]
            if not rec["stage"]["has_data"]:
                rec["notes"].append("no stage timings (run predates --time-stages)")
            seen_reports.add(f.resolve())
            runs.append(rec)

    # A run reached twice (e.g. summary.json + loose report) keeps its richest copy.
    deduped: dict[tuple, dict] = {}
    for r in runs:
        key = ((r["id"] or ""), (r["dir"] or ""), r["source"])
        if key not in deduped:
            deduped[key] = r
    return list(deduped.values()), skipped


# --------------------------------------------------------------------------------------
# Derived facts
# --------------------------------------------------------------------------------------

def pass_fail(rec: dict) -> tuple[str, str]:
    """(state, label). A run is only PASS when the verifier actually said so."""
    if rec.get("verifier_ok") is True:
        return "pass", "PASS"
    if rec.get("verifier_ok") is False:
        return "fail", "FAIL"
    st = (rec.get("status") or "").upper()
    if st in {"COMPLETE"}:
        return "unknown", "OK?"
    if st in {"VIOLATION"}:
        return "fail", "VIOLATION"
    if st in {"TIMEOUT", "BUDGET_EXHAUSTED", "INCOMPLETE"}:
        return "fail", st
    if st:
        return "unknown", st
    return "unknown", "?"


def top_sinks(rec: dict, n: int = 3) -> list[dict]:
    wall = rec["stage"]["wall"]
    total = rec["stage"]["wall_total_ms"]
    if not wall or not total:
        return []
    return sorted(wall, key=lambda r: -r["ms"])[:n]


def fmt(v, digits: int = 1, dash: str = DASH) -> str:
    if v is None:
        return dash
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (int, float)):
        return f"{v:,.{digits}f}"
    return str(v)


def frac(a, b):
    if a is None or b in (None, 0):
        return None
    try:
        return 100.0 * float(a) / float(b)
    except (TypeError, ZeroDivisionError):
        return None


# --------------------------------------------------------------------------------------
# Markdown
# --------------------------------------------------------------------------------------

def missing_stage_why(rec: dict) -> str:
    """Human-correct reason a run has no stage budget. Never invents a number."""
    if rec["kind"] == "selftest":
        return ("Synthetic sampler self-test — it exercises the profiler against a CPU "
                "burner, so there is no router run to break down.")
    if rec["kind"] == "perf":
        return ("This perf summary carried no `stage_timings` block; the router stderr log "
                "with the `stage_timings` event was not kept.")
    if rec["kind"] == "run":
        return ("`bench/run.ps1` does not pass `--time-stages`, so the router emitted no stage "
                f"clocks. Re-run through the sampler to get them: "
                f"`pwsh bench/perf/sample.ps1 -Board {rec['id']}`")
    return ("This bare route report was written without `--time-stages` and its stderr log "
            f"is not on disk. Re-run through the sampler: "
            f"`pwsh bench/perf/sample.ps1 -Board {rec['id']}`")


def build_markdown(runs: list[dict], skipped: list[dict], root: Path, corpus: dict) -> str:
    boards = {b.get("id"): b for b in corpus.get("boards", []) if isinstance(b, dict)}
    L: list[str] = []
    A = L.append

    A("# Unified router performance report")
    A("")
    A("Generated by `bench/report/unified.py` from reports already on disk. "
      "No router process was started to produce this file.")
    A("")
    A(f"- runs discovered: **{len(runs)}**")
    A(f"- files skipped: **{len(skipped)}**")
    A(f"- boards in `bench/corpus.json`: **{len(boards)}**")
    A("")
    A("Method note: stage numbers come from the router's own `--time-stages` clocks. "
      "They are **stage-level** timings, not call-stack samples. Wall stages "
      "(escape … hash) are sequential and sum to the engine timeline; `cpu-sum` stage "
      "rows are summed across worker threads and must never be added to wall time.")
    A("")

    if not runs:
        A("**No runs found.** Generate one first:")
        A("")
        A("```powershell")
        A("pwsh bench/perf/sample.ps1 -Board drone-arm-main -TimeoutS 600")
        A("```")
        return "\n".join(L)

    # ---- main ranked table
    # Profiler self-tests are not router runs; ranking them beside real boards would
    # invent a comparison that does not exist.
    router_runs = [r for r in runs if r["kind"] != "selftest"]
    selftests = [r for r in runs if r["kind"] == "selftest"]
    ranked = sorted(router_runs, key=lambda r: (-(r["wall_s"] or -1), str(r["id"])))
    A("## Ranked runs (slowest first)")
    A("")
    A("`wall s` is blank where the file on disk records no wall time — bare reports carry "
      "only the engine timer, which is shown in its own column and is **not** wall time.")
    A("")
    A("| # | board | run | wall s | engine s | peak RSS MB | exit | tasks | terminals "
      "| verifier | status | epochs | top stage sinks |")
    A("|---:|---|---|---:|---:|---:|---:|---|---|---|---|---|---|")
    for i, r in enumerate(ranked, 1):
        _, lbl = pass_fail(r)
        tasks = f"{fmt(r['tasks_routed'], 0)}/{fmt(r['tasks_total'], 0)}"
        terms = f"{fmt(r['terminals_connected'], 0)}/{fmt(r['terminals_total'], 0)}"
        sinks = top_sinks(r)
        if sinks:
            tot = r["stage"]["wall_total_ms"]
            s = ", ".join(f"{x['name']} {frac(x['ms'], tot):.0f}%" for x in sinks)
        else:
            s = "no stage data"
        eng = (f"{r['engine_time_ms']/1000.0:,.1f}"
               if r["engine_time_ms"] is not None else DASH)
        A(f"| {i} | `{r['id']}` | `{r['dir_name']}` | {fmt(r['wall_s'], 1)} | {eng} | "
          f"{fmt(r['peak_rss_mb'], 1)} | {fmt(r['exit'], 0)} | {tasks} | {terms} | "
          f"{fmt(r['verifier_ok'])} | {fmt(r['status'])} | {fmt(r['epochs'], 0)} | {s} |")
    A("")
    if selftests:
        A("Sampler self-tests (synthetic CPU burner; **not** router runs, excluded from the "
          "ranking and from the scoreboard):")
        A("")
        A("| run | wall s | peak RSS MB | exit |")
        A("|---|---:|---:|---:|")
        for r in sorted(selftests, key=lambda x: -(x["wall_s"] or -1)):
            A(f"| `{r['dir_name']}` | {fmt(r['wall_s'], 1)} | {fmt(r['peak_rss_mb'], 1)} "
              f"| {fmt(r['exit'], 0)} |")
        A("")

    # ---- scoreboard
    n_pass = sum(1 for r in router_runs if pass_fail(r)[0] == "pass")
    n_fail = sum(1 for r in router_runs if pass_fail(r)[0] == "fail")
    n_unk = len(router_runs) - n_pass - n_fail
    A("## Outcome scoreboard")
    A("")
    A(f"- router runs: **{len(router_runs)}**")
    A(f"- pass (verifier_ok = true): **{n_pass}**")
    A(f"- fail (verifier_ok = false or status is a failure): **{n_fail}**")
    A(f"- unknown / not recorded: **{n_unk}**")
    A("")
    failing = [r for r in router_runs if pass_fail(r)[0] == "fail"]
    if failing:
        A("Every failing run, with what the report actually says:")
        A("")
        A("| board | run | status | verifier_ok | tasks routed/total | terminals connected/total |")
        A("|---|---|---|---|---|---|")
        for r in failing:
            A(f"| `{r['id']}` | `{r['dir_name']}` | {fmt(r['status'])} | {fmt(r['verifier_ok'])} | "
              f"{fmt(r['tasks_routed'], 0)}/{fmt(r['tasks_total'], 0)} | "
              f"{fmt(r['terminals_connected'], 0)}/{fmt(r['terminals_total'], 0)} |")
        A("")

    # ---- per-board stage detail
    A("## Stage budget per board")
    A("")
    A("Wall stages only, descending. `% wall` is of the summed wall stages for that run; "
      "this is the number to blame when a run is slow.")
    A("")
    for r in ranked:
        st = r["stage"]
        A(f"### `{r['id']}` — {r['dir_name']}")
        A("")
        bits = [f"wall **{fmt(r['wall_s'], 1)} s**",
                f"peak RSS **{fmt(r['peak_rss_mb'], 0)} MB**",
                f"status **{fmt(r['status'])}**",
                f"epochs **{fmt(r['epochs'], 0)}**"]
        if r["engine_time_ms"] is not None:
            bits.append(f"engine **{fmt(r['engine_time_ms']/1000.0, 1)} s**")
        A(" · ".join(bits))
        A("")
        if not st["has_data"]:
            A("_No stage timings recorded for this run._ " + missing_stage_why(r))
            A("")
            continue
        tot = st["wall_total_ms"] or 0
        A("| stage | ms | % wall |")
        A("|---|---:|---:|")
        for row in st["wall"]:
            A(f"| {row['name']} | {fmt(row['ms'], 1)} | {fmt(frac(row['ms'], tot), 2)} |")
        A(f"| **wall total** | **{fmt(tot, 1)}** | 100.00 |")
        A("")
        if st["cpu_sum"]:
            A("Thread-summed counters (CPU-sum over workers; **not** wall time, "
              "never additive with the table above):")
            A("")
            A("| counter | ms (CPU-sum) | × wall total |")
            A("|---|---:|---:|")
            for row in sorted(st["cpu_sum"], key=lambda x: -x["ms"]):
                ratio = (row["ms"] / tot) if tot else None
                A(f"| {row['name']} | {fmt(row['ms'], 1)} | "
                  f"{fmt(ratio, 2) + '×' if ratio is not None else DASH} |")
            A("")
        if r["cli"]:
            c = r["cli"]
            A("CLI wrapper (separate timeline, outside `engine.run`): " +
              ", ".join(f"{k.replace('_ms','')} {fmt(num(v), 1)} ms"
                        for k, v in c.items() if k.endswith("_ms")) + ".")
            A("")

    # ---- corpus coverage
    A("## Corpus coverage")
    A("")
    A("| board | group | source present | runs on disk |")
    A("|---|---|---|---|")
    for bid, b in boards.items():
        src = b.get("path")
        present = bool(src) and Path(src).exists()
        n = sum(1 for r in runs if r["id"] == bid)
        A(f"| `{bid}` | {fmt(b.get('group'))} | {'yes' if present else '**MISSING**'} | {n} |")
    A("")

    # ---- skipped
    if skipped:
        A("## Skipped inputs")
        A("")
        A("| path | reason |")
        A("|---|---|")
        for s in skipped:
            A(f"| `{s['path']}` | {s['reason']} |")
        A("")

    # ---- provenance
    A("## Provenance")
    A("")
    A("| run | kind | source | method |")
    A("|---|---|---|---|")
    for r in ranked:
        A(f"| `{r['dir_name']}` | {r['kind']} | `{r['source']}` | "
          f"{'; '.join(r['methods']) if r['methods'] else DASH} |")
    A("")
    return "\n".join(L)


# --------------------------------------------------------------------------------------
# HTML
# --------------------------------------------------------------------------------------

def build_html(runs: list[dict], skipped: list[dict], root: Path, corpus: dict,
               md_name: str = "UNIFIED.md") -> str:
    e = lambda s: html.escape(str(s), quote=True)  # noqa: E731

    # Profiler self-tests are not router runs: keep them out of the ranking, the
    # scoreboard and the slowest-wins card, and list them separately.
    router_runs = [r for r in runs if r["kind"] != "selftest"]
    selftests = [r for r in runs if r["kind"] == "selftest"]
    ranked = sorted(router_runs, key=lambda r: (-(r["wall_s"] or -1), str(r["id"])))

    n_pass = sum(1 for r in router_runs if pass_fail(r)[0] == "pass")
    n_fail = sum(1 for r in router_runs if pass_fail(r)[0] == "fail")
    n_unk = len(router_runs) - n_pass - n_fail

    max_wall = max((r["wall_s"] or 0) for r in router_runs) if router_runs else 0.0

    parts: list[str] = []
    A = parts.append
    A("<!DOCTYPE html>")
    A('<html lang="en"><head><meta charset="utf-8">')
    A('<meta name="viewport" content="width=device-width, initial-scale=1">')
    A("<title>Unified router performance report</title>")
    A("<style>")
    A(""":root{
  --bg:#ffffff; --fg:#0f172a; --muted:#475569; --faint:#94a3b8;
  --line:#e2e8f0; --panel:#f8fafc; --pass:#15803d; --fail:#b91c1c; --unk:#a16207;
}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);
  font:14px/1.55 ui-sans-serif,system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
main{max-width:1240px;margin:0 auto;padding:34px 24px 80px}
h1{font-size:26px;margin:0 0 6px;letter-spacing:-.02em}
h2{font-size:17px;margin:38px 0 10px;padding-bottom:6px;border-bottom:1px solid var(--line)}
h3{font-size:14px;margin:26px 0 8px}
p.lede{color:var(--muted);margin:0 0 20px;max-width:80ch}
code,kbd{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:12.5px}
code{background:var(--panel);border:1px solid var(--line);border-radius:4px;padding:1px 5px}
table{border-collapse:collapse;width:100%;margin:10px 0 4px;font-size:13px}
th,td{text-align:left;padding:7px 9px;border-bottom:1px solid var(--line);vertical-align:top}
th{font-size:11.5px;text-transform:uppercase;letter-spacing:.04em;color:var(--muted);
  background:var(--panel);font-weight:600;white-space:nowrap}
td.num,th.num{text-align:right;font-variant-numeric:tabular-nums;
  font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:12.5px}
tr:hover td{background:#fbfdff}
.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:12px;margin:18px 0 22px}
.card{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:13px 15px}
.card .k{font-size:11px;text-transform:uppercase;letter-spacing:.05em;color:var(--muted)}
.card .v{font-size:25px;font-weight:650;margin-top:3px;font-variant-numeric:tabular-nums}
.pass{color:var(--pass)}.fail{color:var(--fail)}.unk{color:var(--unk)}
.pill{display:inline-block;padding:1px 8px;border-radius:999px;font-size:11.5px;
  font-weight:650;border:1px solid currentColor;white-space:nowrap}
.bar{position:relative;height:16px;background:#eef2f7;border-radius:4px;overflow:hidden;
  min-width:180px;display:flex}
.bar span{display:block;height:100%}
.mono{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:12.5px}
.muted{color:var(--muted)}
.small{font-size:12px}
.legend{display:flex;flex-wrap:wrap;gap:12px;margin:8px 0 0;font-size:12px;color:var(--muted)}
.legend i{display:inline-block;width:11px;height:11px;border-radius:2px;margin-right:5px;
  vertical-align:-1px}
.note{background:#fffbeb;border:1px solid #fde68a;border-radius:8px;padding:11px 14px;
  font-size:12.5px;color:#78350f;margin:14px 0}
footer{margin-top:44px;padding-top:14px;border-top:1px solid var(--line);
  color:var(--faint);font-size:12px}
@media (prefers-reduced-motion:no-preference){tr{transition:background .12s ease}}
""")
    A("</style></head><body><main>")

    A("<h1>Unified router performance report</h1>")
    A(f'<p class="lede">Every run the tools could find under <code>bench/out/</code> and '
      f'<code>bench/perf/out/</code>, ranked slowest first. Generated from files already on '
      f'disk — no router process was started for this page. Stage numbers are the router\'s '
      f'own <code>--time-stages</code> clocks (<b>stage-level</b>, not call stacks).</p>')

    A('<div class="cards">')
    A(f'<div class="card"><div class="k">router runs</div><div class="v">{len(router_runs)}</div></div>')
    A(f'<div class="card"><div class="k">pass</div><div class="v pass">{n_pass}</div></div>')
    A(f'<div class="card"><div class="k">fail</div><div class="v fail">{n_fail}</div></div>')
    A(f'<div class="card"><div class="k">unknown</div><div class="v unk">{n_unk}</div></div>')
    A(f'<div class="card"><div class="k">slowest</div><div class="v">'
      f'{fmt(max_wall, 0)}<span class="small muted"> s</span></div></div>')
    A("</div>")

    if not router_runs:
        A('<div class="note"><b>No router runs found.</b> Generate one with '
          '<code>pwsh bench/perf/sample.ps1 -Board drone-arm-main -TimeoutS 600</code>.</div>')
        A("</main></body></html>")
        return "\n".join(parts)

    # ---- ranked table
    A("<h2>Ranked runs</h2>")
    A('<p class="small muted">Wall s is blank where the file on disk records no wall time — '
      'bare reports carry only the engine timer, shown in its own column (not wall time).</p>')
    A("<table><thead><tr>")
    for h in ("#", "board", "run", "wall s", "engine s", "peak RSS MB", "exit", "tasks",
              "terminals", "verifier", "status", "epochs", "outcome", "stage budget"):
        cls = (' class="num"'
               if h in ("#", "wall s", "engine s", "peak RSS MB", "exit", "epochs") else "")
        A(f"<th{cls}>{h}</th>")
    A("</tr></thead><tbody>")

    for i, r in enumerate(ranked, 1):
        state, lbl = pass_fail(r)
        # stacked bar over wall stages
        st = r["stage"]
        tot = st["wall_total_ms"] or 0
        bar = ""
        if tot > 0:
            segs = []
            for row in st["wall"]:
                if row["ms"] <= 0:
                    continue
                pct = 100.0 * row["ms"] / tot
                colr = STAGE_COLORS.get(row["name"], "#64748b")
                segs.append(
                    f'<span style="width:{pct:.3f}%;background:{colr}" '
                    f'title="{e(row["name"])}: {row["ms"]:.1f} ms ({pct:.2f}%)"></span>'
                )
            bar = ('<div class="bar">' + "".join(segs) + "</div>"
                   '<div class="small muted">' + " · ".join(
                       f'{e(x["name"])} {100.0*x["ms"]/tot:.0f}%' for x in top_sinks(r, 3)
                   ) + "</div>")
        else:
            bar = '<span class="muted small">no stage data</span>'

        eng = (f"{r['engine_time_ms']/1000.0:,.1f}"
               if r["engine_time_ms"] is not None else DASH)
        A("<tr>")
        A(f'<td class="num">{i}</td>')
        A(f'<td class="mono">{e(r["id"])}</td>')
        A(f'<td class="mono small">{e(r["dir_name"])}</td>')
        A(f'<td class="num">{fmt(r["wall_s"], 1)}</td>')
        A(f'<td class="num">{eng}</td>')
        A(f'<td class="num">{fmt(r["peak_rss_mb"], 1)}</td>')
        A(f'<td class="num">{fmt(r["exit"], 0)}</td>')
        A(f'<td class="num">{fmt(r["tasks_routed"], 0)}/{fmt(r["tasks_total"], 0)}</td>')
        A(f'<td class="num">{fmt(r["terminals_connected"], 0)}/{fmt(r["terminals_total"], 0)}</td>')
        A(f'<td class="num">{fmt(r["verifier_ok"])}</td>')
        A(f'<td class="mono small">{fmt(r["status"])}</td>')
        A(f'<td class="num">{fmt(r["epochs"], 0)}</td>')
        A(f'<td><span class="pill {state}">{e(lbl)}</span></td>')
        A(f"<td>{bar}</td>")
        A("</tr>")
    A("</tbody></table>")

    if selftests:
        A("<h3>Sampler self-tests</h3>")
        A('<p class="small muted">Synthetic CPU-burner runs used to validate the profiler '
          'itself. They are <b>not</b> router runs, so they are excluded from the ranking '
          'and the scoreboard.</p>')
        A("<table><thead><tr><th>run</th><th class='num'>wall s</th>"
          "<th class='num'>peak RSS MB</th><th class='num'>exit</th></tr></thead><tbody>")
        for r in sorted(selftests, key=lambda x: -(x["wall_s"] or -1)):
            A(f'<tr><td class="mono small">{e(r["dir_name"])}</td>'
              f'<td class="num">{fmt(r["wall_s"], 1)}</td>'
              f'<td class="num">{fmt(r["peak_rss_mb"], 1)}</td>'
              f'<td class="num">{fmt(r["exit"], 0)}</td></tr>')
        A("</tbody></table>")

    # legend
    A('<div class="legend"><span><b>stage colours:</b></span>')
    for key, label in [(n, n) for _, n in WALL_STAGES]:
        A(f'<span><i style="background:{STAGE_COLORS.get(key, "#64748b")}"></i>{e(label)}</span>')
    A("</div>")

    # ---- per-board detail
    A("<h2>Stage budget per board</h2>")
    A('<p class="small muted">Wall stages only. Percentages are of that run\'s summed wall '
      'stages, so they answer “where did the seconds go”. Thread-summed counters are shown '
      'separately and are never added to wall time.</p>')

    for r in ranked:
        st = r["stage"]
        tot = st["wall_total_ms"] or 0
        state, lbl = pass_fail(r)
        A(f'<h3><span class="mono">{e(r["id"])}</span> '
          f'<span class="pill {state}">{e(lbl)}</span> '
          f'<span class="muted small">— {e(r["dir_name"])}</span></h3>')
        A('<p class="small muted">'
          f'wall {fmt(r["wall_s"],1)} s · peak RSS {fmt(r["peak_rss_mb"],0)} MB · '
          f'exit {fmt(r["exit"],0)} · tasks {fmt(r["tasks_routed"],0)}/{fmt(r["tasks_total"],0)} · '
          f'terminals {fmt(r["terminals_connected"],0)}/{fmt(r["terminals_total"],0)} · '
          f'epochs {fmt(r["epochs"],0)} · status {fmt(r["status"])}'
          + (f' · engine {r["engine_time_ms"]/1000.0:,.1f} s'
             if r["engine_time_ms"] is not None else "")
          + "</p>")

        if not st["has_data"]:
            A(f'<div class="note">No stage timings for this run. {e(missing_stage_why(r))}</div>')
            continue

        A("<table><thead><tr><th>stage</th><th class='num'>ms</th>"
          "<th class='num'>% wall</th><th>share</th></tr></thead><tbody>")
        for row in st["wall"]:
            pct = 100.0 * row["ms"] / tot if tot else 0.0
            colr = STAGE_COLORS.get(row["name"], "#64748b")
            A(f'<tr><td class="mono">{e(row["name"])}</td>'
              f'<td class="num">{fmt(row["ms"], 1)}</td>'
              f'<td class="num">{pct:.2f}</td>'
              f'<td><div class="bar" style="min-width:120px">'
              f'<span style="width:{pct:.3f}%;background:{colr}"></span></div></td></tr>')
        A(f'<tr><td><b>wall total</b></td><td class="num"><b>{fmt(tot,1)}</b></td>'
          f'<td class="num">100.00</td><td></td></tr>')
        A("</tbody></table>")

        if st["cpu_sum"]:
            A('<p class="small muted" style="margin-top:12px"><b>Thread-summed counters</b> '
              '— CPU-sum over worker threads; can exceed wall time and is not additive '
              'with it.</p>')
            A("<table><thead><tr><th>counter</th><th class='num'>ms (CPU-sum)</th>"
              "<th class='num'>× wall total</th></tr></thead><tbody>")
            for row in sorted(st["cpu_sum"], key=lambda x: -x["ms"]):
                ratio = (row["ms"] / tot) if tot else None
                A(f'<tr><td class="mono">{e(row["name"])}</td>'
                  f'<td class="num">{fmt(row["ms"],1)}</td>'
                  f'<td class="num">{fmt(ratio,2)+"×" if ratio is not None else DASH}</td></tr>')
            A("</tbody></table>")

        if r["cli"]:
            A('<p class="small muted">CLI wrapper (outside <code>engine.run</code>): '
              + e(", ".join(f'{k.replace("_ms","")} {num(v):,.1f} ms'
                            for k, v in r["cli"].items()
                            if k.endswith("_ms") and num(v) is not None))
              + ".</p>")

    # ---- corpus coverage
    boards = {b.get("id"): b for b in corpus.get("boards", []) if isinstance(b, dict)}
    if boards:
        A("<h2>Corpus coverage</h2>")
        A("<table><thead><tr><th>board</th><th>group</th><th>source present</th>"
          "<th class='num'>runs on disk</th></tr></thead><tbody>")
        for bid, b in boards.items():
            src = b.get("path")
            present = bool(src) and Path(src).exists()
            n = sum(1 for r in runs if r["id"] == bid)
            cell = ('<span class="pass">yes</span>' if present
                    else '<span class="fail"><b>MISSING</b></span>')
            A(f'<tr><td class="mono">{e(bid)}</td><td>{e(b.get("group"))}</td>'
              f'<td>{cell}</td><td class="num">{n}</td></tr>')
        A("</tbody></table>")

    # ---- skipped
    if skipped:
        A("<h2>Skipped inputs</h2>")
        A("<table><thead><tr><th>path</th><th>reason</th></tr></thead><tbody>")
        for s in skipped:
            A(f'<tr><td class="mono small">{e(s["path"])}</td>'
              f'<td class="small muted">{e(s["reason"])}</td></tr>')
        A("</tbody></table>")

    # ---- provenance
    A("<h2>Provenance</h2>")
    A("<table><thead><tr><th>run</th><th>kind</th><th>source</th><th>method</th></tr>"
      "</thead><tbody>")
    for r in ranked:
        A(f'<tr><td class="mono small">{e(r["dir_name"])}</td><td class="small">{e(r["kind"])}</td>'
          f'<td class="mono small">{e(r["source"])}</td>'
          f'<td class="small muted">{e("; ".join(r["methods"]) or DASH)}</td></tr>')
    A("</tbody></table>")

    A(f"<footer>Self-contained page — inline CSS and SVG only, no external assets or CDN. "
      f"Companion markdown: <code>{e(md_name)}</code>. "
      f"Regenerate with <code>python bench/report/unified.py</code>.</footer>")
    A("</main></body></html>")
    return "\n".join(parts)


# --------------------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------------------

def main(argv: list[str]) -> int:
    here = Path(__file__).resolve().parent
    ap = argparse.ArgumentParser(
        description="Unified router performance report from reports already on disk.",
        epilog="Reads files only. Pass --run <board> to actually execute the router "
               "(delegates to bench/perf/sample.ps1).",
    )
    ap.add_argument("--root", default="", help="repo root (default: auto-detect)")
    ap.add_argument("--outdir", default="", help="output dir (default: bench/report/out)")
    ap.add_argument("--dry-run", action="store_true", help="scan and print only; write nothing")
    ap.add_argument("--json-only", action="store_true", help="write unified.json only")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--run", metavar="BOARD",
                    help="ALSO run the router on this corpus board before reporting "
                         "(delegates to bench/perf/sample.ps1)")
    ap.add_argument("--timeout", type=float, default=600.0, help="timeout for --run")
    ap.add_argument("--threads", type=int, default=8, help="threads for --run")
    ap.add_argument("--tag", default="unified", help="tag for the --run output dir")
    args = ap.parse_args(argv)

    root = Path(args.root).resolve() if args.root else repo_root(here)

    if args.run:
        ps1 = root / "bench" / "perf" / "sample.ps1"
        if not ps1.exists():
            raise SystemExit(f"unified: --run needs {ps1}, which does not exist")
        cmd = ["pwsh", "-NoProfile", "-File", str(ps1),
               "-Board", args.run, "-TimeoutS", str(args.timeout),
               "-Threads", str(args.threads), "-Tag", args.tag]
        if not args.quiet:
            print("running:", " ".join(cmd))
        rc = subprocess.call(cmd, cwd=str(root))
        if rc != 0 and not args.quiet:
            print(f"unified: warning — sampler exited {rc}; reporting what exists on disk")

    corpus = load_corpus(root)
    runs, skipped = scan(root)

    outdir = Path(args.outdir).resolve() if args.outdir else (here / "out")
    md = build_markdown(runs, skipped, root, corpus)
    page = build_html(runs, skipped, root, corpus)

    if args.dry_run:
        if not args.quiet:
            print(md)
            print(f"\n[dry-run] would write {outdir/'UNIFIED.md'} ({len(md)} chars), "
                  f"{outdir/'UNIFIED.html'} ({len(page)} chars), "
                  f"{outdir/'unified.json'} ({len(runs)} runs)")
        return 0

    outdir.mkdir(parents=True, exist_ok=True)
    if not args.json_only:
        (outdir / "UNIFIED.md").write_text(md, encoding="utf-8")
        (outdir / "UNIFIED.html").write_text(page, encoding="utf-8")
    payload = {
        "schema": "copperline/unified-report/1",
        "generated_from": "bench/out + bench/perf/out",
        "method": "stage-level timings + sampled counters (no call stacks)",
        "run_count": len(runs),
        "runs": runs,
        "skipped": skipped,
    }
    (outdir / "unified.json").write_text(
        json.dumps(payload, indent=2, sort_keys=False, default=str) + "\n", encoding="utf-8")

    if not args.quiet:
        print(f"runs   : {len(runs)}")
        print(f"skipped: {len(skipped)}")
        for r in sorted(runs, key=lambda x: -(x["wall_s"] or -1.0)):
            _, lbl = pass_fail(r)
            # ASCII dash: the Windows console code page cannot render U+2014.
            wall = f"{r['wall_s']:>8,.1f}" if r["wall_s"] is not None else f"{'-':>8}"
            print(f"  {str(r['id']):<18} {wall} s  {lbl:<10} {r['dir_name']}")
        if not args.json_only:
            print(f"wrote  : {outdir/'UNIFIED.md'}")
            print(f"wrote  : {outdir/'UNIFIED.html'}")
        print(f"wrote  : {outdir/'unified.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))