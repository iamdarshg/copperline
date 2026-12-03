"""smoke_route.py -- short route smoke test on every corpus board.

Confirms the router starts cleanly on each board (no crash, no import error)
without attempting a real routing run.  Bounded: 1 epoch, 30 s, 400 MB.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
OUT = os.path.join(ROOT, "bench", "torture")
ROUTER = os.path.join(ROOT, "build", "router.exe" if os.name == "nt" else "router")

BOARDS = ["torture-2l-narrow", "torture-4l-bga", "torture-6l-mixed",
          "torture-8l-dense", "torture-12l-grand"]


def main():
    only = [a for a in sys.argv[1:] if not a.startswith("-")]
    for name in BOARDS:
        if only and name not in only:
            continue
        d = os.path.join(OUT, name)
        bpath = os.path.join(d, "board.json")
        raw = os.path.join(d, "route-1epoch.raw")
        err = os.path.join(d, "route-1epoch.err")
        cmd = [ROUTER, "route", bpath, "--json", "--max-epochs", "1",
               "--timeout", "30", "--memory-budget-mb", "400", "--seed", "1",
               "--no-board-echo"]
        print("=" * 70)
        print(name)
        with open(raw, "w", encoding="utf-8") as fo, open(err, "w", encoding="utf-8") as fe:
            p = subprocess.run(cmd, stdout=fo, stderr=fe, timeout=900)
        print("  rc=%d" % p.returncode)
        txt = open(raw, encoding="utf-8").read()
        try:
            rj = json.loads(txt)
        except Exception as e:
            print("  NON-JSON stdout (%s): %s" % (e, txt[:300]))
            continue
        with open(os.path.join(d, "route-1epoch.json"), "w", encoding="utf-8") as f:
            rj["_rc"] = p.returncode
            json.dump(rj, f, indent=2, sort_keys=True)
        keys = ["status", "schema", "nets_routed", "nets_total", "routed",
                "total", "nets_complete", "nets", "epochs", "elapsed_ms"]
        for k in keys:
            if k in rj:
                v = rj[k]
                if isinstance(v, (list, dict)):
                    v = "<%s len=%d>" % (type(v).__name__, len(v))
                print("  %-14s %s" % (k, v))
        if "summary" in rj and isinstance(rj["summary"], dict):
            for k, v in list(rj["summary"].items())[:10]:
                print("  summary.%-6s %s" % (k, v))
        e = open(err, encoding="utf-8", errors="replace").read()
        lines = [l for l in e.splitlines() if l.strip()]
        print("  stderr lines: %d" % len(lines))
        for l in lines[:6]:
            print("    | " + l[:160])


if __name__ == "__main__":
    main()