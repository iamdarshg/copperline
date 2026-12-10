# Contributing to Copperline

## Build

Copperline is C++20 and needs only CMake, a C++20 compiler and pthreads. There
are no third-party libraries, no submodules and no vendored code — worth knowing
if you are checking licence compatibility.

```sh
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

On Windows with MinGW-w64:

```powershell
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release `
  -DCMAKE_CXX_COMPILER="C:/path/to/g++/bin/c++.exe"
cmake --build build -j 3
```

Always build **all** targets (`cmake --build build`, not
`cmake --build build --target router`). Building a single target relinks only
`router.exe` and leaves the test binaries stale, so a gate run can report a pass
against a library that does not contain your change.

## Test

The suite is one binary per subsystem, and each ends with a single
`PASS: n/n passed` / `FAIL: n/n passed` / `SKIP: ...` line:

```sh
for t in build/test_*.exe; do "$t"; done
```

Classify each binary by its **last line**, not by exit code. `test_board_scale`
is an opt-in heavy test: it exits 0 while printing `SKIP`, and setting
`COPPERLINE_BOARD_SCALE` to any value — including an empty string — enables it.

## What a change needs

1. **Red first.** Add or adjust a test that fails for the reason you claim, and
   confirm it fails for that reason. A mutation that does not actually change
   the bytes it claims to change produces a confident false green; assert the
   file text changed before trusting the red.
2. **A measured before/after.** "Fixes the bug" is not evidence. Quote the
   number on both sides, from a real board where one exists.
3. **Check the population is non-empty.** This project has repeatedly produced
   confident zeroes from a parser that matched nothing: a regex missing a token,
   a block walker breaking on parentheses inside quoted strings, a rule key that
   does not exist. Before believing any zero, confirm the thing you counted
   could have been counted.

## Reporting a routing regression

A useful report is reproducible and bounded:

- The board file, or the smallest fixture that reproduces it (a synthetic
  two-pad board is much more useful than a 9 MB production board).
- The exact command, including `--seed`, `--threads` and `--timeout`.
- The route report JSON (`--report report.json`), which carries
  `state_hash`, per-task expansions and per-failure diagnosis.
- For DRC questions, the `.kicad_pro` **beside** the board. `kicad-cli` grades
  against the project file it finds next to the input; a board moved without its
  project is graded against defaults and the numbers change.
- Ideally, the independent oracle: `kicad-cli pcb drc --format json`. The
  router's own `verify` is not a substitute — it can report 0 clearance
  violations where `kicad-cli` reports dozens.

## Style

- Match the surrounding code. Several files carry long comments explaining *why*
  a non-obvious decision exists and what was measured; please keep that habit.
  A comment that records a measurement is worth ten that restate the code.
- When a fix depends on a field being preserved, model the field rather than
  reconstructing it at write time.
- Prefer failing closed: if a capability is unsupported, say so in the output
  rather than silently assuming a default.

## Licensing

Copperline is MIT (see `LICENSE`). By contributing you agree your work is
provided under the same terms.
