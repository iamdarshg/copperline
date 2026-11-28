# Router performance tooling — how to measure, and how to read the result

Three tools, all read-only with respect to the router source. They never rebuild
`build/router.exe` and never modify `src/`, `include/`, `tests/` or `build/`.
Everything writes only inside `bench/perf/` and `bench/report/`.

| Tool | What it answers | Writes |
|---|---|---|
| `bench/perf/sample.ps1` | *Where did this one run spend its time, and was it CPU-bound?* | `bench/perf/out/<tag>-<stamp>/` |
| `bench/perf/flamegraph.py` | *Show me that run's stage budget as a picture.* | `bench/perf/out/flame-*.svg`, `stack-*.svg` |
| `bench/report/unified.py` | *How do all runs on disk compare?* | `bench/report/out/UNIFIED.{md,html}`, `unified.json` |

If you have never seen this repo: read [Quick start](#quick-start), then
[How to read the numbers](#how-to-read-the-numbers). The rest is reference.

---

## Quick start

Run from the repository root (`D:\CodeProjects\router`).

```powershell
# 1. Profile one board (writes a self-contained run directory)
pwsh bench/perf/sample.ps1 -Board drone-arm-main -TimeoutS 600

# 2. Draw its stage budget
python bench/perf/flamegraph.py

# 3. Summarise every run on disk
python bench/report/unified.py
```

Then open:

- `bench/report/out/UNIFIED.html` — the comparison page (double-click it; it is one
  self-contained file, no server, no internet).
- `bench/perf/out/flame-<tag>.svg` — the stage chart for a single run.

`python` here means the Python already installed on this machine. Verified working:

```
C:\Program Files\Python312\python.exe   (Python 3.12.2)
```

Both Python tools are **stdlib only** — no `pip install`, no virtualenv, no
third-party package. That is a hard constraint, not a preference: these tools
must run on a stock Windows box and inside CI without network access.

---

## What is actually being measured

This matters more than the tooling, because it is easy to produce a plausible
number that means the wrong thing.

The router emits two lines of JSON on **stderr** when you pass `--time-stages`:

```
{"event":"stage_timings", "escape_ms":…, "taskgen_ms":…, … }
{"event":"cli_timings",   "import_ms":…, "verify_ms":…, … }
```

Those are wall-clock clocks taken at stage boundaries inside `engine.run()`.
They are **not** profiler samples, and this repo has **no call-stack data** —
see [Why there is no CPU flamegraph](#why-there-is-no-cpu-flamegraph-on-this-machine).
Every artefact therefore says *stage-level*, never *flamegraph of CPU time*
(the SVG is flame-*style* in layout only).

Three kinds of number come out of a run, and they must never be added together:

1. **Wall stages** — `escape_ms`, `taskgen_ms`, `batch_ms`, `workers_ms`,
   `arbiter_ms`, `recovery_ms`, `materialize_ms`, `tuning_ms`,
   `attribution_ms`, `verify_ms`, `optimizer_ms`, `hash_ms`.
   Sequential. They tile the engine timeline: their sum ≈ `stats.time_ms`
   in the route report (a fraction of a percent is unaccounted bookkeeping).
2. **Thread-summed counters** — `graph_ms`, `guide_ms`, `soft_ms`, `astar_ms`,
   `fill_ms`, and the `gb_*_ms` sparse-graph build counters.
   These are accumulated by *every worker thread* into a shared atomic, so on an
   8-thread run a value of 40,000 ms can mean 5,000 ms of wall time. They are
   **CPU-sum**, they can exceed the wall stage that contains them, and they are
   process-wide cumulators — not scoped to `workers_ms`. On a run that never
   reached the epoch loop, `workers_ms` can be exactly `0` while `gb_edges_ms`
   is 40 seconds, because `build_multi` also runs inside the portfolio path.
3. **CLI stages** — `import_ms`, `cli_verify_ms`, `report_json_ms`,
   `serialize_write_ms`. These happen *outside* `engine.run()`, on a separate
   timeline: board import, the CLI-side verifier pass, JSON assembly, and writing
   the report. `wall_s` in a summary covers the whole process including them, so
   `wall_s` and the engine stage sum legitimately differ.

A run's `wall_s` (whole process) ≥ engine stage sum + CLI stages. If you compare
`wall_s` against a stage sum and they disagree by a few seconds, that is expected,
not a bug.

---

## Tool 1 — `bench/perf/sample.ps1`

A sampling profiler for the router process. Launches the binary, samples its
counters on a timer, and collects the stage-timing events it prints.

### Basic use

```powershell
# Default board, 10 minute timeout
pwsh bench/perf/sample.ps1 -Board drone-arm-main -TimeoutS 600
```

`-Board` accepts either a corpus id (`drone-arm-main`, `drone-arm-esc`,
`small-board`, `sdr-v2`, `dev-board`) or a direct path to a `.kicad_pcb`.
Corpus ids are resolved through `bench/corpus.json`.

### Common invocations

```powershell
# Fast iteration: short timeout, throwaway tag, so it lands in its own directory
pwsh bench/perf/sample.ps1 -Board drone-arm-main -TimeoutS 60 -Tag scratch

# Match a specific thread count / memory budget / epoch cap
pwsh bench/perf/sample.ps1 -Board sdr-v2 -Threads 4 -MemoryMb 800 -MaxEpochs 5

# Validate the sampler itself (3-second CPU burner; no router involved)
pwsh bench/perf/sample.ps1 -SelfTest

# Show which profiling method this machine supports, and why
pwsh bench/perf/sample.ps1 -Probe

# Pass an extra flag straight through to the router
pwsh bench/perf/sample.ps1 -Board drone-arm-main -ExtraArgs "--progress"
```

### Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `-Board` | `drone-arm-main` | Corpus id or path to a `.kicad_pcb` |
| `-OutDir` | `bench/perf/out` | Where the run directory is created |
| `-IntervalMs` | `20` | Target counter sample period, milliseconds |
| `-ThreadSampleMs` | `250` | Per-thread CPU sample period (slower: it needs a `Refresh()`) |
| `-Threads` | `8` | `--threads` passed to the router |
| `-Seed` | `42` | `--seed` (kept fixed so runs are comparable) |
| `-TimeoutS` | `600` | `--timeout` |
| `-MemoryMb` | `400` | `--memory-budget-mb` |
| `-MaxEpochs` | `0` | `--max-epochs`; `0` means *do not pass the flag* |
| `-Tag` | `perf` | Prefix of the output directory name |
| `-Exe` | `build/router.exe` | Router binary to run |
| `-ExtraArgs` | none | Extra router flags |
| `-NoHighResolution` | off | Skip `timeBeginPeriod(1)`; use if you suspect timer side effects |
| `-SelfTest` | — | Exercise the sampler on a synthetic burner instead of the router |
| `-Probe` | — | Report the profiling method available and exit |
| `-KeepBoardEcho` | off | Do not pass `--no-board-echo` |

### Output

One directory per run, `bench/perf/out/<tag>-<YYYYMMDD>-<HHMMSS>/`:

| File | Contents |
|---|---|
| `summary.json` | The machine-readable result: wall time, peak RSS, sampler stats, parsed stage tables, top stages, top threads |
| `samples.csv` | The counter time series, one row per sample |
| `threads.csv` | Per-thread CPU time samples |
| `thread_summary.csv` | Per-thread total CPU time, sorted descending |
| `stage_timings.json` | The engine stage table for this run |
| `cli_timings.json` | The CLI-phase table for this run |
| `route.json` | The router's own `--report` output |
| `route.stdout`, `route.err` | Raw captured streams |

`summary.json` carries `"schema": "copperline/perf-sampler/1"` and
`"method"` describing how the numbers were obtained. Read `sampling` for the
honesty fields: `samples`, `mean_interval_ms`, `gaps_ms` (mean/p95/max),
`hi_res_timer`, `counter_source`.

### Why the sampler is built this way

The counters come from kernel32 via P/Invoke (`GetProcessTimes`,
`GetProcessIoCounters`, `K32GetProcessMemoryInfo`), not from `Get-Process`.
Reason: measured with `Get-Process`, a single refresh-and-read costs ~24 ms
because `Process.Refresh()` re-enumerates every thread — at a 20 ms target
period that is slower than the thing being measured. The direct calls cost
~0.8 ms per tick, so they can keep up.

Consequences, stated plainly:

- Sampling is **counter-level**, not statistical stack sampling. You get a time
  series of CPU/working-set/thread/IO and a stage budget. You do **not** get
  "which function was hot".
- Per-thread CPU is sampled every `-ThreadSampleMs` (default 250 ms), because
  reading it requires the expensive refresh. Aggregate CPU time is still
  sampled every tick.
- `cores_busy_avg` = total CPU seconds ÷ wall seconds. `1.0` means "one core's
  worth of work"; on a 16-logical-CPU box, `1.0` means the run was effectively
  single-threaded regardless of `--threads 8`.
- The sampler sleeps `IntervalMs` *minus the time collection already took*, so
  the period does not drift. Even so, measured mean interval on this machine is
  ~27–32 ms rather than a clean 20 ms; that gap is recorded rather than hidden.

---

### Why there is no CPU flamegraph on this machine

Option A was ETW via `wpr.exe` (Windows Performance Recorder, built into
Windows 11). It is **not usable here**, for two independent reasons:

1. **No elevation.** `wpr -start CPU -filemode` fails:
   ```
   Failed to enable the policy to profile system performance.
   Profile Id: CPU.Verbose.File
   Error code: 0xc5585011
   ```
   The account is not an administrator (`is_admin: False`).
2. **No extractor.** `.etl` is a binary container; turning it into text needs
   `xperf.exe` or `WPAExporter.exe` from the Windows Performance Toolkit.
   Neither is on `PATH`, there is no `Windows Performance Toolkit` directory
   under `C:\Program Files (x86)\Windows Kits`, and `tracerpt.exe` only dumps
   generic events — it cannot produce a sampled-stack table.

Producing a `.etl` nobody can read would be worse than not producing one, so the
sampler implements **Option B** and `-Probe` re-checks this on every machine
instead of assuming. On a machine where both problems are absent, `-Probe`
reports `wpr_usable: True` and `chosen_option` names ETW — the tooling tells you
what it can and cannot do rather than silently degrading.

---

## Tool 2 — `bench/perf/flamegraph.py`

Turns a run's stage timings into (a) a flame-*style* chart of the stage
hierarchy and (b) a stacked-bar summary of where the wall time went.

```powershell
# Pick the newest usable run on disk
python bench/perf/flamegraph.py

# Point it at a specific run
python bench/perf/flamegraph.py bench/perf/out/scratch-20261128-101500/summary.json

# Use a raw stderr log (e.g. an archived run)
python bench/perf/flamegraph.py bench/out/stages-main.err

# Choose the output directory and filename tag
python bench/perf/flamegraph.py --outdir bench/perf/out --tag mylabel
```

Accepted inputs: a `sample.ps1` `summary.json`, a bare `stage_timings` JSON
event, a route report (it finds the sibling `.err` for the stage clocks), or a
raw `.err` / `.log` / `.stdout`.

Output: `flame-<tag>.svg` and `stack-<tag>.svg` in `--outdir`.

Both files are standalone SVG — open in a browser, embed in a doc, or diff them.
The layout is deliberately **not** width-proportional packing: wall stages in
one run span five orders of magnitude (147,327 ms vs 0.29 ms), so equal-width
rows with a numeric column stay readable where true flame packing would render
the small stages invisible. The chart says so on the canvas.

The hierarchy in the flame chart:

```
engine.run()  (sum of wall stages)
├── escape → taskgen → batch → workers → arbiter → recovery → …
│                                └── (thread-summed sub-phases, CPU-sum)
└── CLI phases (separate timeline, outside engine.run)
```

Thread-summed sub-phases are always drawn nested under the wall stage they
accumulated in and labelled as CPU-sum, so the two classes cannot be mistaken
for each other.

If the input predates `--time-stages`, the tool exits non-zero with an
explanation rather than drawing an empty chart:

```
flamegraph: no stage timings found. This report predates --time-stages;
re-run the router with --time-stages (or use bench/perf/sample.ps1).
```

---

## Tool 3 — `bench/report/unified.py`

Scans every run under `bench/out/` and `bench/perf/out/` and produces one
comparison set.

```powershell
# Report on what is already on disk (default: does NOT run the router)
python bench/report/unified.py

# Check what it would find, without writing anything
python bench/report/unified.py --dry-run

# Also run a board first, then report
python bench/report/unified.py --run drone-arm-main --timeout 600

# Regenerate only the JSON (for scripting)
python bench/report/unified.py --json-only
```

**It reads files; it does not profile anything unless you pass `--run`.** With
`--run` it delegates to `bench/perf/sample.ps1` rather than assembling a router
command line itself, so both tools always exercise the router identically.

Runtime on the current data set (~11 runs, one 643 KB report among them) is
about 1.3 s. Reports are parsed once and memoised.

### Output

| File | Contents |
|---|---|
| `bench/report/out/UNIFIED.md` | Ranked table, scoreboard, per-board stage budget — for diffs and code review |
| `bench/report/out/UNIFIED.html` | The same data, one self-contained page (inline CSS/SVG, no CDN, no JS) — for humans |
| `bench/report/out/unified.json` | Machine-readable equivalent, `schema: copperline/unified-report/1` |

The HTML is verified self-contained: no `http(s)://` reference, no `<script>`,
no `<link>`. Open it offline, mail it, commit it.

### What it scans

Three on-disk shapes, all supported:

- a run directory with `summary.json` (written by `bench/run.ps1` or `sample.ps1`);
- a run directory containing only route report `*.json` files;
- a bare `<id>.json` beside `<id>.err` in the scan root.

Anything it cannot classify is reported as **skipped with a reason**, not
silently dropped — e.g. `not a route report (schema=copperline/analyze-report/1)`.

### Known gaps it reports honestly

- `bench/run.ps1` does **not** pass `--time-stages`. Runs made with it have
  wall time and outcome but no stage budget. The report shows `no stage data`
  and names that exact cause rather than leaving a suspicious blank.
- Bare route reports carry `stats.time_ms` but no whole-process wall time. Those
  rows show a blank `wall s` and a populated `engine s`, and the page states
  that engine time is not wall time.
- Sampler self-tests are listed separately and excluded from the ranking and
  scoreboard — they are a CPU burner, not a router run.

A missing field is always rendered as blank/`null`. No value is inferred.

---

## How to read the numbers

### The one comparison that matters

`beat the previous run on the same board, same timeout, same threads, same seed`.

`--seed` is fixed at 42 by default precisely so two runs differ only by code
change. If you change the timeout, you have changed the workload, not just the
speed — see the regime split below.

### The regime split (read this before quoting a percentage)

The existing data shows two completely different bottlenecks on the *same board*,
selected by the time budget:

- **Short / aggressive timeout** — the run dies inside `escape` (90–99 % of wall),
  typically with `epochs 0–4` and very few tasks routed. Escaping/preprocessing
  dominates; the router never gets to the interesting part.
- **Long budget** — the run reaches the epoch loop and the cost moves to
  `workers` (69–78 % of wall), with `escape` down to a few percent, `epochs 14–26`
  and roughly 35–43 % of tasks routed.

So "escape dominates" and "workers dominates" are both true statements about
this board, under different budgets. Profiling only one budget actively
misleads. State the timeout whenever you quote a stage share.

### Outcome columns

`verifier` is the router's own post-route verification. Per the report schema,
only `verifier_ok = true` counts as a pass; a status of `VIOLATION` is a fail
regardless of how many tasks were routed, and it exits `5`
(`kViolation`). Runs that timed out or exhausted the memory/search budget are
also failures — they did not produce a usable board.

### `--threads N` is a request, not a promise

Compare `cores_busy_avg` (sampler) and total CPU time against `wall_s`. A run
with `--threads 8` and `cores_busy_avg ≈ 1.0` is using one core's worth of CPU;
the parallelism is not being realised in that phase. Per-thread CPU in
`thread_summary.csv` shows whether one worker is carrying the run.

---

## Constraints these tools respect

- **Never rebuild the router.** `build/router.exe` is used as-is.
- **Never modify** `src/`, `include/`, `tests/`, `build/`. Writes are confined to
  `bench/perf/` and `bench/report/`.
- **No installs.** No `pip`, no Windows Performance Toolkit, no extra binaries.
  Pure stdlib Python and built-in PowerShell with P/Invoke to `kernel32`/`winmm`.
- **No fabricated numbers.** A field absent from a report is blank. If a stage
  table was not emitted, the report says so and explains why.
- **No hidden router runs.** `unified.py` and `flamegraph.py` only read. The
  router runs only when you ask for it with `sample.ps1` or `unified.py --run`.

---

## Troubleshooting

**`router: error: unknown flag: --help`** — the router has no `--help`. Run it
bare to print the command list.

**`flamegraph: no stage timings found`** — that report was produced without
`--time-stages`. Re-run through `sample.ps1` (which always passes it) or add the
flag yourself.

**Stage bars look empty / all zero** — check `workers_ms`, `batch_ms`,
`arbiter_ms`. If they are exactly `0` and `epochs` is `0`, the run never entered
the epoch loop; only `escape` and `verify` did work. That is a real result, not a
parsing failure.

**`gb_edges_ms` exceeds the whole run's wall time** — expected. It is a
thread-summed counter accumulated across workers and across every sparse-graph
build, including the portfolio path. It is CPU-sum, not wall time.

**Sampler says `counter_source: get-process`** — the P/Invoke fell back, which
means the richer counters are unavailable and the reported interval will be
coarser (~24 ms floor). Investigate why `Add-Type` failed before trusting the
time series.

**`sample.ps1` cannot find the board** — `dev-board` in `corpus.json` points at a
path outside this repo and is not present on every machine. Use a board id that
exists, or pass an explicit `.kicad_pcb` path.

**Which Python?** If `python` on `PATH` is the Windows Store stub, call
`C:\Program Files\Python312\python.exe` explicitly, or KiCad's bundled
`C:\Program Files\KiCad\9.0\bin\python.exe`. Both tools are stdlib-only and run
on either.

---

## One-page reference

```powershell
# probe the machine's profiling capability
pwsh bench/perf/sample.ps1 -Probe

# validate the sampler itself
pwsh bench/perf/sample.ps1 -SelfTest

# profile a board
pwsh bench/perf/sample.ps1 -Board drone-arm-main -TimeoutS 600 -Tag myrun

# draw one run
python bench/perf/flamegraph.py bench/perf/out/myrun-*/summary.json

# summarise everything
python bench/report/unified.py
```