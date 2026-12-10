"""Gate: every board Copperline exports must actually OPEN in KiCad.

Why this exists
---------------
For fourteen rounds of routing work, microarch was reported as "untouched, 499
unconnected". The truth was worse: its export could not be opened at all. The
writer emitted a dense layer index, so an 8-layer board put B.Cu on id 7, and
kicad-cli answered with a bare "Failed to load board" -- no position, no clue.
Nothing in the test suite noticed, because the tests only ever checked the
INPUT board's numbers. A board that cannot be opened is not gradeable, so every
downstream metric about it was meaningless.

This gate closes that hole. For each board it:
  1. imports and routes (short time budget -- we are testing the writer, not the
     router),
  2. asks kicad-cli to load the export and run DRC,
  3. fails loudly if the file will not load,
  4. reports opens and violation counts as information, not as a pass condition,
     because the point is loadability.

Exit code is non-zero if ANY export fails to load.

Usage:
  python tools/export_gate.py                 # the built-in corpus
  python tools/export_gate.py <board> [...]   # specific boards
"""
import argparse
import glob
import json
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROUTER = os.path.join(ROOT, "build", "router")
if not os.path.exists(ROUTER):
    ROUTER = os.path.join(ROOT, "build", "router.exe")

KICAD_CLI_CANDIDATES = [
    r"C:\Program Files\KiCad\9.0\bin\kicad-cli.exe",
    r"C:\Program Files\KiCad\8.0\bin\kicad-cli.exe",
    "/usr/bin/kicad-cli",
    "/usr/local/bin/kicad-cli",
]

WORK = os.path.join(ROOT, "build", "export_gate")


def find_kicad_cli():
    env = os.environ.get("KICAD_CLI")
    if env and os.path.exists(env):
        return env
    for c in KICAD_CLI_CANDIDATES:
        if os.path.exists(c):
            return c
    return None


def loadable(kicad_cli, board_path, report_path):
    """True if kicad-cli can open the board and write a DRC report."""
    r = subprocess.run(
        [kicad_cli, "pcb", "drc", "--format", "json", "--output", report_path,
         board_path],
        capture_output=True, text=True)
    blob = (r.stdout or "") + (r.stderr or "")
    if "Failed to load" in blob:
        return False, "kicad-cli could not load the board"
    if not os.path.exists(report_path):
        return False, "kicad-cli produced no report"
    return True, ""


def gate_one(kicad_cli, src, timeout, threads):
    name = os.path.splitext(os.path.basename(src))[0]
    out = os.path.join(WORK, "%s_routed.kicad_pcb" % name)
    rep = os.path.join(WORK, "%s_route.json" % name)
    drc = os.path.join(WORK, "%s_drc.json" % name)

    route = subprocess.run(
        [ROUTER, "route", src, "--output", out, "--report", rep,
         "--timeout", str(timeout), "--threads", str(threads)],
        capture_output=True, text=True)
    if not os.path.exists(out):
        return {"board": name, "loaded": False,
                "reason": "router produced no output (exit %d)" % route.returncode}

    ok, why = loadable(kicad_cli, out, drc)
    info = {"board": name, "loaded": ok, "reason": why,
            "export": os.path.relpath(out, ROOT)}
    if ok:
        try:
            j = json.load(open(drc, encoding="utf-8"))
            info["violations"] = len(j.get("violations") or [])
            info["errors"] = sum(1 for v in (j.get("violations") or [])
                                 if v.get("severity") == "error")
            info["unconnected"] = len(j.get("unconnected_items") or [])
        except Exception as exc:               # noqa: BLE001
            info["drc_parse_error"] = str(exc)
    return info


def default_boards():
    """The repository's own fixtures plus any board directory provided by the
    caller through COPPERLINE_BOARD_DIRS (colon/semicolon separated)."""
    boards = sorted(glob.glob(os.path.join(ROOT, "fixtures", "*.kicad_pcb")))
    # Split on the OS path separator, NOT on ":". A Windows path contains a
    # colon after the drive letter (E:\\...), so treating ":" as the separator
    # silently shreds every entry and the gate ends up checking only the
    # fixtures while reporting a clean pass -- which is exactly the kind of
    # false green this tool exists to prevent.
    dirs = os.environ.get("COPPERLINE_BOARD_DIRS", "")
    sep = ";" if ";" in dirs else os.pathsep
    for d in [x for x in dirs.split(sep) if x.strip()]:
        found = sorted(glob.glob(os.path.join(d.strip(), "*.kicad_pcb")))
        if not found:
            print("warn: no boards under %s" % d.strip())
        boards.extend(found)
    return boards


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("boards", nargs="*", help="board files; default = fixtures")
    ap.add_argument("--timeout", type=int, default=30)
    ap.add_argument("--threads", type=int, default=2)
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()

    kicad_cli = find_kicad_cli()
    if not kicad_cli:
        print("SKIP: no kicad-cli found; set KICAD_CLI to enable this gate")
        return 0                     # a missing external tool is not a failure

    if not os.path.exists(ROUTER):
        print("FAIL: router binary not found at %s" % ROUTER)
        return 2

    os.makedirs(WORK, exist_ok=True)
    boards = args.boards or default_boards()
    if not boards:
        print("FAIL: no boards to check")
        return 2

    results = []
    for b in boards:
        results.append(gate_one(kicad_cli, b, args.timeout, args.threads))

    if args.json:
        print(json.dumps(results, indent=2))
    else:
        for r in results:
            mark = "ok  " if r["loaded"] else "FAIL"
            if r["loaded"]:
                print("%s  %-28s viol=%-5s err=%-4s unconn=%-5s"
                      % (mark, r["board"], r.get("violations", "?"),
                         r.get("errors", "?"), r.get("unconnected", "?")))
            else:
                print("%s  %-28s %s" % (mark, r["board"], r["reason"]))

    bad = [r for r in results if not r["loaded"]]
    print("\n%d/%d exports load" % (len(results) - len(bad), len(results)))
    if bad:
        print("UNLOADABLE EXPORTS:", ", ".join(r["board"] for r in bad))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())