"""test_report.py -- acceptance tests for report.py.

report.py writes the deliverable table, so its output must be checked like
any other artifact: every board present, every number traceable to a file on
disk, and no silent zero/placeholder where a real measurement exists.

Run: python bench\\gen\\test_report.py
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
TORTURE = os.path.join(ROOT, "bench", "torture")
REPORT = os.path.join(HERE, "CORPUS_REPORT.md")

BOARDS = ["torture-2l-narrow", "torture-4l-bga", "torture-6l-mixed",
          "torture-8l-dense", "torture-12l-grand"]


def run_report():
    p = subprocess.run([sys.executable, os.path.join(HERE, "report.py")],
                       capture_output=True, text=True, timeout=600)
    assert p.returncode == 0, "report.py failed rc=%d\n%s\n%s" % (
        p.returncode, p.stdout[-2000:], p.stderr[-2000:])
    assert os.path.exists(REPORT), "report.py produced no report"
    with open(REPORT, encoding="utf-8") as f:
        return f.read()


def row_for(text, board):
    """The main results table row for one board."""
    pat = re.compile(r"^\|\s*`" + re.escape(board) + r"`\s*\|.*$", re.M)
    m = pat.search(text)
    assert m, "no results row for %s" % board
    return [c.strip() for c in m.group(0).strip().strip("|").split("|")]


def load(board, name):
    with open(os.path.join(TORTURE, board, name), encoding="utf-8") as f:
        return json.load(f)


def test_every_board_has_a_row():
    text = run_report()
    for b in BOARDS:
        row = row_for(text, b)
        assert len(row) >= 11, "row too short for %s: %r" % (b, row)
    print("  OK all %d boards have a results row" % len(BOARDS))


def test_numbers_come_from_the_certificate_not_the_board():
    """REGRESSION: the hidden-trace/via columns once read board.json, which
    is (correctly) empty of routing, so they printed 0 for every board.
    They must equal the certificate's own stats."""
    text = run_report()
    for b in BOARDS:
        row = row_for(text, b)
        sol = load(b, "board.solution.json")
        st = sol["stats"]
        traces, vias, longest = int(row[6]), int(row[7]), float(row[8])
        assert traces == st["traces"], (
            "%s hidden traces %d != certificate %d" % (b, traces, st["traces"]))
        assert vias == st["vias"], (
            "%s hidden vias %d != certificate %d" % (b, vias, st["vias"]))
        assert abs(longest - st["longest_net_mm"]) < 0.06, (
            "%s longest %.2f != certificate %.2f"
            % (b, longest, st["longest_net_mm"]))
        assert traces > 0 and vias > 0, "%s reported no hidden copper" % b
    print("  OK hidden trace/via/path columns match the certificates")


def test_terminal_and_layer_counts_match_the_board():
    text = run_report()
    for b in BOARDS:
        row = row_for(text, b)
        board = load(b, "board.json")
        n_layers = int(row[1])
        n_nets = int(row[2])
        n_terms = int(row[3])
        n_pads = int(row[4])
        assert n_layers == len(board["layers"]), "%s layers" % b
        assert n_nets == len(board["nets"]), "%s nets" % b
        real = sum(len(n.get("terminals", [])) for n in board["nets"])
        assert n_terms == real, "%s terminals %d != %d" % (b, n_terms, real)
        assert n_pads == real, "%s pads %d != %d" % (b, n_pads, real)
    print("  OK layer/net/terminal/pad columns match board.json")


def test_verify_column_agrees_with_verify_json():
    """The 'router verify ok' column must be derived from verify.json, so it
    cannot claim success the verifier did not report."""
    text = run_report()
    for b in BOARDS:
        row = row_for(text, b)
        ver = load(b, "verify.json")
        claimed = row[10].lower()
        assert claimed == ("yes" if ver.get("ok") else "no"), (
            "%s verify column %r but verify.json ok=%r"
            % (b, claimed, ver.get("ok")))
        assert ver.get("ok") is True, "%s did not pass verify" % b
        assert not ver.get("violations"), "%s has violations" % b
    print("  OK verify column matches verify.json, all boards ok=true")


def test_min_gap_clears_the_design_clearance():
    """A certification claim, re-read from the checker output, and asserted
    against the clearance in the certificate."""
    text = run_report()
    for b in BOARDS:
        row = row_for(text, b)
        chk = load(b, "check.json")
        sol = load(b, "board.solution.json")
        need = sol["clearance_mm"]
        reported = float(row[9])
        assert abs(reported - chk["min_inter_net_gap_mm"]) < 1e-3, (
            "%s report gap %.4f != checker %.4f"
            % (b, reported, chk["min_inter_net_gap_mm"]))
        assert reported >= need, (
            "%s min gap %.4f below required clearance %.4f"
            % (b, reported, need))
        assert chk["problems"] == [], "%s checker problems: %r" % (
            b, chk["problems"][:3])
        assert chk["unconnected"] == [], "%s unconnected: %r" % (
            b, chk["unconnected"][:3])
    print("  OK reported min gaps match the checker and clear clearance")


def test_no_placeholder_values_survive():
    """Guards the failure mode where a missing artifact silently renders as
    'n/a' inside a row that claims to be measured."""
    text = run_report()
    for b in BOARDS:
        row = row_for(text, b)
        joined = " ".join(row)
        assert "MISSING" not in joined, "%s row says MISSING" % b
        assert "n/a" not in joined.lower(), "%s row has n/a in %r" % (b, row)
        assert "FAILED" not in joined, "%s row says FAILED" % b
    print("  OK no placeholder values in any results row")


def test_smoke_section_reports_legal_input():
    """The smoke table is what proves the router accepted the boards; it must
    be present and must not claim a board was illegal input."""
    text = run_report()
    assert "Route smoke test" in text, "no smoke section"
    for b in BOARDS:
        pat = re.compile(r"^\|\s*`" + re.escape(b) + r"`\s*\|.*(True|False)\s*\|.*$",
                         re.M)
        m = pat.search(text.split("Route smoke test")[1])
        assert m, "%s missing from smoke table" % b
        assert "True" in m.group(0), "%s smoke row missing input_legal" % b
        assert " 0 |" in m.group(0), "%s smoke row has input violations" % b
    print("  OK smoke section present, every board input_legal with 0 violations")


def test_hardness_counts_are_structural_not_net_counts():
    """REGRESSION: the box/fanout columns once counted NETS and printed 110
    'boxes' for a board that has exactly one.  They must count structures."""
    text = run_report()
    for b in BOARDS:
        board = load(b, "board.json")
        pat = re.compile(r"^\|\s*`" + re.escape(b) + r"`\s*\|"
                         r"\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\((\d+) nets\)\s*\|",
                         re.M)
        m = pat.search(text)
        assert m, "%s hardness row malformed or missing" % b
        boxes, teeth, fields, fan_nets = (int(m.group(i)) for i in (1, 2, 3, 4))
        # boxes are few; a net count would be hundreds
        assert boxes <= 12, "%s reports %d boxes -- looks like a net count" % (
            b, boxes)
        assert fields <= 12, "%s reports %d fanout fields" % (b, fields)
        real_fan = sum(1 for n in board["nets"] if n["name"].startswith("FAN_"))
        assert fan_nets == real_fan, "%s fanout nets %d != %d" % (
            b, fan_nets, real_fan)
        real_teeth = sum(1 for k in board.get("keepouts", [])
                         if str(k.get("reason", "")).startswith("comb_"))
        assert teeth == real_teeth, "%s comb teeth %d != %d" % (
            b, teeth, real_teeth)
    print("  OK hardness columns count structures, not nets")


def main():
    tests = [
        test_every_board_has_a_row,
        test_numbers_come_from_the_certificate_not_the_board,
        test_terminal_and_layer_counts_match_the_board,
        test_verify_column_agrees_with_verify_json,
        test_min_gap_clears_the_design_clearance,
        test_no_placeholder_values_survive,
        test_smoke_section_reports_legal_input,
        test_hardness_counts_are_structural_not_net_counts,
    ]
    for t in tests:
        print(t.__name__)
        t()
    print("ALL REPORT TESTS PASSED (%d)" % len(tests))


if __name__ == "__main__":
    main()