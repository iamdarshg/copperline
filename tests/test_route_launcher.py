#!/usr/bin/env python3
"""Regression test for Issue #61: route.ps1 must preserve argument boundaries.

`Start-Process -ArgumentList` joins its array into ONE command-line string, so a
board at `C:\\Users\\Example User\\board.kicad_pcb` was split into several
arguments by the child's parser and the router received nonsense paths. The fix
drives the child through `ProcessStartInfo.ArgumentList` where the runtime has
it, and falls back to an explicit CommandLineToArgvW-style quoter on Windows
PowerShell 5.1, which has no ArgumentList.

The test needs a real PE executable to stand in for build\\router.exe (Windows
`CreateProcess` cannot start a .cmd when UseShellExecute is false), so it
compiles a 20-line stub with the same compiler that built the project. When no
compiler can be found the test SKIPs rather than pretending to pass.

What it pins:
  * a board path containing a space arrives as exactly ONE argument;
  * --output and --report paths containing spaces do too;
  * the recorded argv equals the expected vector element for element;
  * the launcher still writes its stdout/stderr log files (the fix replaced
    Start-Process redirection with async pumps, and losing those would be a
    silent regression of the launcher's logging).
"""

import ctypes
import ctypes.wintypes as wintypes
import json
import os
import shutil
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# COPPERLINE_ROUTE_PS1 lets the harness point this test at another launcher, so
# the gate can be shown to FAIL on the pre-fix script. It is not part of normal
# use: default is the launcher in this repository.
ROUTE_PS1 = os.environ.get("COPPERLINE_ROUTE_PS1") or os.path.join(REPO, "route.ps1")

STUB_SOURCE = r"""
#include <cstdio>
#include <cstdlib>
#include <cstring>
extern "C" char* __stdcall GetCommandLineA(void);
int main(int argc, char** argv) {
  const char* out = std::getenv("COPPERLINE_STUB_ARGV_OUT");
  if (!out) return 3;
  std::FILE* f = std::fopen(out, "wb");
  if (!f) return 4;
  // One record per line, length-prefixed so a pathological argv entry cannot
  // be confused with a separator.
  // Skip argv[0] (the stub's own path) so the dump is exactly the arguments
  // the launcher built; its presence is checked separately via `raw`.
  for (int i = 1; i < argc; ++i) {
    const unsigned long n = (unsigned long)std::strlen(argv[i]);
    std::fprintf(f, "%lu:", n);
    std::fwrite(argv[i], 1, n, f);
    std::fputc('\n', f);
  }
  std::fprintf(f, "raw:%s\n", GetCommandLineA());
  std::fclose(f);
  std::fputs("stub-stdout\n", stdout);
  std::fputs("stub-stderr\n", stderr);
  return 0;
}
"""


def find_shell():
    for name in ("pwsh", "powershell"):
        exe = shutil.which(name)
        if exe:
            return exe
    return None


def find_compiler():
    for cand in (os.environ.get("COPPERLINE_CXX"),
                 shutil.which("g++"),
                 shutil.which("c++"),
                 r"C:\Users\Darsh Gupta\gcc\bin\c++.exe"):
        if cand and os.path.exists(cand):
            return cand
    return None


_kernel32 = ctypes.WinDLL("kernel32", use_last_error=True) if os.name == "nt" else None


def short_path(path):
    """8.3 form of `path`, or `path` unchanged.

    PowerShell's Resolve-Path can hand back the short form when an ancestor
    directory already has a short name (this machine's profile is
    `C:\\Users\\Darsh Gupta`, so temp paths came back as `DARSHG~1`). Comparing
    the two forms directly would fail for a reason that has nothing to do with
    argument quoting, so normalize both sides.
    """
    if _kernel32 is None:
        return path
    need = _kernel32.GetShortPathNameW(path, None, 0)
    if not need:
        return path
    buf = ctypes.create_unicode_buffer(need + 1)
    if not _kernel32.GetShortPathNameW(path, buf, need + 1):
        return path
    return buf.value


def norm(path):
    return os.path.normcase(short_path(os.path.abspath(path)))


def read_records(path):
    """Parse the stub's length-prefixed records; return (argv, raw)."""
    argv, raw = [], None
    with open(path, "rb") as fh:
        data = fh.read().decode("utf-8", errors="replace")
    for line in data.splitlines():
        if not line:
            continue
        if line.startswith("raw:"):
            raw = line[4:]
            continue
        n, _, body = line.partition(":")
        if len(body.encode("utf-8", errors="replace")) != int(n):
            raise ValueError(f"malformed stub record {line!r}")
        argv.append(body)
    return argv, raw


def main():
    if os.name != "nt":
        print("SKIP: route.ps1 launcher quoting is a Windows-only defect.")
        return 0
    shell = find_shell()
    if shell is None:
        print("SKIP: no pwsh/powershell on PATH.")
        return 0
    cxx = find_compiler()
    if cxx is None:
        print("SKIP: no C++ compiler to build the argv-recording stub.")
        return 0
    if not os.path.exists(ROUTE_PS1):
        print(f"FAIL: {ROUTE_PS1} is missing.")
        return 1

    failures = []
    with tempfile.TemporaryDirectory() as tmp:
        # Repo-shaped sandbox: route.ps1 beside build\router.exe.
        sandbox = os.path.join(tmp, "copper line repo")
        build_dir = os.path.join(sandbox, "build")
        os.makedirs(build_dir)
        shutil.copyfile(ROUTE_PS1, os.path.join(sandbox, "route.ps1"))

        src = os.path.join(tmp, "stub.cpp")
        with open(src, "w", encoding="utf-8") as fh:
            fh.write(STUB_SOURCE)
        stub_exe = os.path.join(build_dir, "router.exe")
        cc = subprocess.run([cxx, "-O1", "-std=c++20", src, "-o", stub_exe],
                            capture_output=True, text=True)
        if cc.returncode != 0:
            print("SKIP: the stub did not compile with "
                  f"{cxx}\n{cc.stdout}{cc.stderr}")
            return 0

        # Paths with spaces in every position the issue names.
        board_dir = os.path.join(tmp, "Some User Boards")
        os.makedirs(board_dir)
        board = os.path.join(board_dir, "my board rev b.kicad_pcb")
        with open(board, "w", encoding="utf-8") as fh:
            fh.write("(kicad_pcb)\n")
        out_dir = os.path.join(tmp, "Routed Outputs")
        os.makedirs(out_dir)
        out = os.path.join(out_dir, "my board routed.kicad_pcb")
        rep = os.path.join(out_dir, "my board report.json")
        argv_dump = os.path.join(tmp, "argv.txt")

        env = dict(os.environ)
        env["COPPERLINE_STUB_ARGV_OUT"] = argv_dump
        cmd = [shell, "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
               os.path.join(sandbox, "route.ps1"),
               "-Board", board, "-Output", out, "-Report", rep,
               "-Threads", "2", "-MemoryMb", "256", "-Timeout", "5", "-Seed", "42"]
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=300,
                              env=env, cwd=REPO)

        if not os.path.exists(argv_dump):
            failures.append(
                f"route.ps1 exited {proc.returncode} without starting the stub\n"
                f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}")
        else:
            argv, raw = read_records(argv_dump)
            expected = ["route", board, "--json", "--no-board-echo",
                        "--threads", "2", "--seed", "42", "--timeout", "5",
                        "--memory-budget-mb", "256", "--time-stages",
                        "--report", rep, "--output", out]
            got_n = [norm(a) for a in argv]
            want_n = [norm(e) for e in expected]
            if got_n != want_n:
                detail = []
                for i in range(max(len(argv), len(expected))):
                    a = argv[i] if i < len(argv) else "<missing>"
                    e = expected[i] if i < len(expected) else "<extra>"
                    same = (i < len(argv) and i < len(expected)
                            and norm(a) == norm(e))
                    if not same:
                        detail.append(f"  argv[{i}]: got {a!r} expected {e!r}")
                failures.append(
                    "argv boundaries were not preserved:\n" + "\n".join(detail) +
                    f"\n  full argv: {argv}\n  raw command line: {raw}")
            # The whole point: the spaced path is ONE element, not several.
            if norm(board) not in got_n:
                failures.append(
                    "board path with spaces is not a single argv element: "
                    f"{argv}\n  raw command line: {raw}")
            if norm(rep) not in got_n or norm(out) not in got_n:
                failures.append(
                    "--report/--output paths were split: "
                    f"{argv}\n  raw command line: {raw}")
            if raw is not None:
                # A raw command line that lost the quoting shows the field as
                # several space-separated pieces; assert the quoted form exists.
                quoted = '"' + board + '"'
                if quoted not in raw and '"' + short_path(board) + '"' not in raw:
                    failures.append(
                        "the child command line does not quote the spaced board "
                        f"path: {raw}")

        stem = os.path.splitext(out)[0]
        for path, expect in ((stem + ".stdout.txt", "stub-stdout"),
                             (stem + ".stderr.txt", "stub-stderr")):
            if not os.path.exists(path):
                failures.append(f"redirected log missing: {path}")
            else:
                with open(path, encoding="utf-8", errors="replace") as fh:
                    body = fh.read()
                if expect not in body:
                    failures.append(
                        f"redirected log {os.path.basename(path)} lacks "
                        f"{expect!r}: {body!r}")

    if failures:
        print("FAIL: route.ps1 argument quoting (Issue #61)")
        for f in failures:
            print(" - " + f)
        return 1
    print("ok - route.ps1 preserves argument boundaries for paths with spaces")
    return 0


if __name__ == "__main__":
    sys.exit(main())