"""Re-run the unfinished boards with a large cap and record how long each
actually takes (or where it stalls).

Reads a corpus.json from corpus_harness.py, picks every row that is not
COMPLETE+legal, and routes its already-stripped board with --timeout N.
Writes results incrementally to <out>/long_run.json.
"""

import argparse
import json
import os
import subprocess
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROUTER = os.path.join(ROOT, "build", "router.exe" if os.name == "nt" else "router")

# Peak-RSS model from src/parallel.h (measured, least squares over
# --memory-budget-mb sweeps): peak ~= 130 MB fixed + 88 MB per concurrent
# candidate. The router refuses to start a worker it cannot fund, so a budget
# below 130 + 88*n CONCURRENCY-CAPS the run at n-1 workers regardless of
# --threads. This driver used to pin 512 MB / 4 threads, i.e. 4 workers on a
# 16-core box.
_PROCESS_FIXED_MB = 130
_PER_CANDIDATE_MB = 88
# Leave this much headroom so the run does not push the host into swap; a
# routing run that thrashes is slower than one that runs narrower.
_HEADROOM_FRACTION = 0.35


def resolve_threads_budget(threads, budget_mb):
    """Size worker count and memory budget to this machine.

    Explicit values win. Either may be 0 = auto. The budget is derived from the
    resolved thread count, never the other way round, so a caller that asks for
    fewer threads never gets a larger budget.

    Measured on the 8-layer microarch board (--timeout 30/60, 16 cores):
      budget  600 MB ->  5 workers -> 27/709 tasks, 945/1683 terminals
      budget 2048 MB -> 16 workers -> 51/705 tasks, 957/1683 terminals
    i.e. more concurrency routed MORE tasks here. The Issue #40 quality collapse
    recorded in src/parallel.h was measured on an older tree with a different
    last_resort() shape, so it is not evidence against this sizing.
    """
    if threads <= 0:
        threads = os.cpu_count() or 4
    if budget_mb > 0:
        return threads, budget_mb

    # Fund every requested worker, capped by what the host can actually spare.
    try:
        import ctypes

        class _MemStatus(ctypes.Structure):
            _fields_ = [("dwLength", ctypes.c_ulong),
                        ("dwMemoryLoad", ctypes.c_ulong),
                        ("ullTotalPhys", ctypes.c_ulonglong),
                        ("ullAvailPhys", ctypes.c_ulonglong),
                        ("ullTotalPageFile", ctypes.c_ulonglong),
                        ("ullAvailPageFile", ctypes.c_ulonglong),
                        ("ullTotalVirtual", ctypes.c_ulonglong),
                        ("ullAvailVirtual", ctypes.c_ulonglong),
                        ("ullAvailExtendedVirtual", ctypes.c_ulonglong)]

        st = _MemStatus()
        st.dwLength = ctypes.sizeof(_MemStatus)
        if ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(st)):
            spare_mb = int(st.ullAvailPhys / (1024 * 1024) * (1.0 - _HEADROOM_FRACTION))
            affordable = max(1, (spare_mb - _PROCESS_FIXED_MB) // _PER_CANDIDATE_MB)
            threads = max(1, min(threads, affordable))
    except Exception:
        pass  # Windows-only probe; fall back to the requested count

    budget_mb = _PROCESS_FIXED_MB + _PER_CANDIDATE_MB * threads
    return threads, budget_mb


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--corpus", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--timeout", type=int, default=900)
    # 0 = size to this machine (see resolve_threads_budget). A fixed 4/512 pin
    # meant the driver used 4 of 16 cores even when 12 GB was free, and both
    # concurrency and quality suffered.
    ap.add_argument("--threads", type=int, default=0)
    ap.add_argument("--budget-mb", type=int, default=0)
    args = ap.parse_args()
    args.threads, args.budget_mb = resolve_threads_budget(args.threads,
                                                         args.budget_mb)
    os.makedirs(args.out, exist_ok=True)

    rows = json.load(open(args.corpus))
    run_dir = os.path.dirname(args.corpus)
    todo = [r for r in rows
            if not (r.get("status") == "COMPLETE" and r.get("legal"))]
    # Easiest first: highest connected/total, so early results are informative.
    def progress(r):
        t = r.get("total") or 0
        return (r.get("connected") or 0) / t if t else -1.0
    todo.sort(key=progress, reverse=True)
    print(f"{len(todo)} unfinished boards, cap {args.timeout}s", flush=True)

    results_path = os.path.join(args.out, "long_run.json")
    results = []
    for r in todo:
        board = r.get("board", "?")
        idx = None
        for f in os.listdir(run_dir):
            if f.endswith("_stripped.json"):
                continue
        # The harness names stripped boards bNNN_stripped.json; map by order.
        # Fall back to re-importing the original path.
        stripped = None
        stem = r.get("path")
        if stem:
            # Issue #44: name the artifacts by the harness's UNIQUE index, not by
            # the source basename. corpus_harness.py writes `bNNN_stripped.json`
            # / `bNNN_report.json` precisely because two distinct sources can
            # share a basename (A/foo.kicad_pcb and B/foo.kicad_pcb); using
            # `foo.kicad_pcb` here made both boards share one file, so the second
            # board's report overwrote the first and the persisted long_run.json
            # mixed them up. `row_index` is the harness's own bNNN number.
            tag = (f"b{int(r['row_index']):03d}"
                   if r.get("row_index") is not None else board)
            cand = os.path.join(args.out, f"{tag}.stripped.json")
            raw = os.path.join(args.out, f"{tag}.raw.json")
            p = subprocess.run([ROUTER, "import", stem, "--output", raw,
                                "--json"], capture_output=True, text=True,
                               timeout=900)
            if os.path.exists(raw):
                b = json.load(open(raw))
                b["traces"] = []
                b["vias"] = []
                b["planes"] = []
                json.dump(b, open(cand, "w"))
                stripped = cand
        if not stripped:
            print(f"{board}: no stripped board", flush=True)
            continue
        rep = os.path.join(args.out, f"{tag}.rep.json")
        t0 = time.time()
        timed_out = False
        try:
            subprocess.run([ROUTER, "route", stripped, "--json",
                            "--no-board-echo", "--seed", "42",
                            "--threads", str(args.threads),
                            "--memory-budget-mb", str(args.budget_mb),
                            "--timeout", str(args.timeout),
                            "--report", rep],
                           capture_output=True, text=True,
                           timeout=args.timeout + 60)
        except subprocess.TimeoutExpired:
            timed_out = True
        dt = time.time() - t0
        status, conn, total, viol = "NO_REPORT", None, None, None
        if os.path.exists(rep):
            try:
                d = json.load(open(rep))
                status = d.get("status")
                conn = d.get("connected_terminals")
                total = d.get("total_terminals")
                viol = len((d.get("verification") or {}).get("violations", []))
            except Exception:
                pass
        print(f"{board[:34]:34s} {status:10s} {conn}/{total} viol={viol} "
              f"{dt:7.1f}s{' (killed)' if timed_out else ''}", flush=True)
        results.append(dict(board=board, status=status, connected=conn,
                            total=total, violations=viol,
                            wall_s=round(dt, 1), killed=timed_out,
                            cap_s=args.timeout))
        json.dump(results, open(results_path, "w"), indent=1)


if __name__ == "__main__":
    main()
