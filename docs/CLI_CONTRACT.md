# Copperline CLI/JSON compatibility contract

Copperline is consumed by agents, scripts and CI. This document is the frozen
surface those consumers may depend on. Everything here is a **versioned API**:
additive changes are allowed in a minor release, breaking changes require a
major one.

## Version reporting

```
router --version        # prints "0.1.0" (COPPERLINE_VERSION from CMake)
router --help           # usage; lists commands and exit codes
router capabilities     # machine-readable feature/support matrix
```

## Commands

Every command accepts `--json` for machine-readable output on stdout. Human
output goes to stdout too; diagnostics and warnings go to **stderr**, so a
`--json` consumer can parse stdout without stripping noise.

| command | purpose |
|---|---|
| `route <board>` | route a board and optionally write it out |
| `verify <board>` | independent check of committed copper |
| `analyze <board>` | board statistics and density without routing |
| `escape <board>` | per-footprint pad escape stage only |
| `benchmark <board>` | route with timing/benchmark evidence |
| `explain-failure <board>` | per-task failure attribution |
| `optimizer <board>` | cleanup optimizer only |
| `capabilities` | what is implemented vs unsupported |

## Exit codes (stable)

| code | meaning |
|---|---|
| 0 | success |
| 2 | invalid input (unreadable/malformed board or config) |
| 3 | malformed rules |
| 4 | incomplete — routing finished but items remain unconnected |
| 5 | rule violation — committed copper violates a rule |
| 6 | internal failure |
| 7 | budget exhausted (time or memory) |

**Agents must treat 4 and 7 as "ran correctly, work remains"**, not as crashes.
`2`, `3` and `6` are the failure classes worth retrying with different input.

`std::bad_alloc` surfaces as exit **6** with
`{"code":"internal_failure","message":"std::bad_alloc"}` — an environment
failure, not a board defect. It has been observed on long-timeout runs when the
host is short of memory; re-run with a shorter `--timeout` rather than assuming
the board is bad.

## Schema fields

Every machine-readable document carries a `schema` string:

- `copperline/error/1`
- `copperline/report/1`
- `copperline/verify-report/1`
- `copperline/em-report/1`

A consumer keys on the prefix and the major version. New keys may appear; keys
are not removed within a major version.

## Result categories (`status`)

`COMPLETE`, `INCOMPLETE`, `TIMEOUT`, `BUDGET_EXHAUSTED`, `VIOLATION`.
`verifier_ok` is the only field that asserts the board is both connected and
legal; `status == "COMPLETE"` alone does not.

## Report fields an agent loop should use

- `verifier_ok` — connected **and** legal. The single acceptance flag.
- `verifier_legal`, `verification.violations[]` — rule violations.
- `verification.unconnected[]` and `total_terminals` — what is left.
- `stats.tasks_routed` / `stats.tasks_total` — routing-task progress.
- `escape.*` — pad escape stage health (`pads_escaped`, `pads_infeasible`,
  `unresolved_reasons`, `timed_out`).
- `recovery.*` — meta-search behaviour (`generations`, `ripups`,
  `branches_evaluated`, `modes_attempted`).
- `maturity.*` — phase and stall state.
- `epoch_log[]` — per-epoch `accepted`, `batch_size`, `effective_batch_width`,
  `workers`, `candidates`, `rejected`, `time_ms`, `budget{}`.

### Traps this contract records explicitly

1. **A killed run writes no report.** Always `test -f report.json` and check the
   process table before retrying; an absent report is not "zero violations".
2. **`connected_terminals` is all-or-nothing per net.** A net contributes its
   whole terminal count only when *every* non-superseded task on it is done. Use
   `verification.unconnected` for progress.
3. **`stage_timings` is not in the report.** With `--time-stages` it is emitted
   on stderr as one `{"event":"stage_timings",...}` line.
4. **`task_calls` counts candidate materializations**, not tasks.
5. **`failures[i].frontier.closest_goal_dist_mm`** is the search's best remaining
   distance; `0` on an early-return path historically meant "never searched", so
   filter on `frontier.expansions > 0`.
6. **`--memory-budget-mb` bounds peak RSS by bounding concurrency.** At 400 MB on
   an 8-core host it admits exactly one worker, which is measured to be the
   quality-optimal setting; raising it trades memory for throughput.
7. **An exported board carries a pre-routing `filled_polygon`.** `Fill All Zones`
   in KiCad is mandatory before fabrication.

## Compatibility rules

- **Additive**: new commands, new JSON keys, new exit-code-free options.
- **Breaking** (major version): removing a command or key, changing an exit
  code's meaning, changing the meaning of an existing key.
- `todo.md` and `README.md` describe intent; **this document is the contract**.
