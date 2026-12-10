# Security policy

Copperline is a headless command-line tool. It runs locally, opens files you
give it, and writes files you ask for. It has no network listener, no network
client, no credentials, no telemetry and no update mechanism.

## Supported versions

Only the tip of `main` is supported. There are no maintained release branches
yet; the version string is `0.1.0` and no release has been cut.

## Reporting a vulnerability

Report privately through GitHub's security advisory flow on
`iamdarshg/copperline` ("Report a vulnerability" on the Security tab) rather
than in a public issue.

Please include the input file, the exact command, and what you observed. **Do not
attach a proprietary board file**; reduce it to the smallest fixture that
reproduces the problem. If the issue is a crash on malformed input, the input
itself is usually the interesting artefact and can be synthesised.

## What counts as a vulnerability here

The tool's threat model is a **malicious or corrupted input file**, and the
interesting failures are:

- Memory-safety bugs reachable from a parsed board, DSN, Gerber or IPC-2581
  file (out-of-bounds read/write, use-after-free, unbounded allocation from an
  attacker-controlled size field).
- Path traversal, or writing outside the path named by `--output`.
- Non-termination or unbounded memory growth from a crafted file.

Because the parser is the attack surface, parser hardening is a normal
engineering concern rather than a special project; see #33 for the fuzzing work.

## Not vulnerabilities

- A router that cannot route a particular board, or produces DRC violations on
  it. That is a correctness bug — please open a normal issue with the
  reproduction described in `CONTRIBUTING.md`.
- `kicad-cli` disagreeing with `route`/`verify` on a real board. That is
  reported and tracked as a correctness issue.
- Anything requiring you to already control the machine Copperline runs on.

## Scope note

Copperline emits KiCad boards; it does not fabricate them. A board it produces
is not a manufacturable design until it has been reviewed and its DRC is clean
in a real EDA tool. Do not treat "the router finished" as a safety or
correctness statement about the copper.