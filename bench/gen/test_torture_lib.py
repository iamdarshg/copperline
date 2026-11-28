"""Self-tests for torture_lib.  Run:  python bench/gen/test_torture_lib.py

Each test is a red/green gate on the generator's core promise: a reservation
must REFUSE illegal copper, and check_artifacts must be able to tell a legal
solution from an illegal one (i.e. it is not a rubber stamp).
"""

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import torture_lib as T


def expect_conflict(fn, what):
    try:
        fn()
    except T.Conflict:
        print("  OK refuse: %s" % what)
        return
    raise AssertionError("reservation ACCEPTED illegal placement: %s" % what)


def test_geometry():
    a = T.rnorm(0, 0, 1, 1)
    b = T.rnorm(2, 0, 3, 1)
    assert abs(T.rgap(a, b) - 1.0) < 1e-12
    c = T.rnorm(0, 2, 1, 3)
    assert abs(T.rgap(a, c) - 1.0) < 1e-12
    d = T.rnorm(2, 2, 3, 3)
    assert abs(T.rgap(a, d) - 2 ** 0.5) < 1e-12
    assert T.rgap(a, T.rnorm(0.5, 0.5, 0.6, 0.6)) == 0.0
    print("  OK rect gap")


def test_refuses_foreign():
    b = T.Board("t", 20, 10, 2, clearance=0.15, trace_w=0.2)
    b.net("A")
    b.net("B")
    b.pad("A", 2, 5, 0)
    b.pad("A", 18, 5, 0)
    b.h("A", 5, 2, 18, 0)
    # B's pad too close to A's trace (trace half-width .1 + clearance .15
    # + pad half-height .225 = .475 minimum centre distance from y=5)
    expect_conflict(lambda: b.pad("B", 10, 5.30, 0), "foreign pad 0.30 from trace centre")
    expect_conflict(lambda: b.pad("B", 10, 5.47, 0), "foreign pad 0.47 from trace centre")
    b.pad("B", 10, 5.48, 0)          # 0.48 -> legal, 5 um slack
    # B's trace crossing A's trace
    expect_conflict(lambda: b.v("B", 10, 4, 6, 0), "foreign trace crossing")
    # same-net overlap is fine
    b.h("A", 5.0, 5, 15, 0)
    print("  OK foreign-net refusal")


def test_via_spans_all_layers():
    b = T.Board("t", 20, 20, 4, clearance=0.15, trace_w=0.2)
    b.net("A")
    b.net("B")
    b.pad("B", 10, 10, 3, w=0.4)      # obstacle on an inner layer only
    expect_conflict(lambda: b.via("A", 10, 10, 0, 3), "via hitting inner-layer pad")
    b.via("A", 14, 14, 0, 3)
    print("  OK via layer span")


def test_keepout_refuses_copper():
    b = T.Board("t", 20, 10, 2, clearance=0.15, trace_w=0.2)
    b.net("A")
    b.pad("A", 2, 5, 0)
    b.pad("A", 18, 5, 0)
    b.h("A", 5, 2, 18, 0)
    expect_conflict(lambda: b.keepout(8, 4.5, 12, 5.5), "keepout over a trace")
    b.keepout(8, 7, 12, 9)            # well clear (2 mm above)
    print("  OK keepout refusal")


def test_checker_is_not_a_rubber_stamp(tmpdir):
    """Build a good board, confirm it checks out, then perturb the solution
    file and confirm the checker catches it."""
    b = T.Board("good", 30, 20, 2, clearance=0.15, trace_w=0.2)
    for i, name in enumerate(["A", "B", "C"]):
        b.net(name)
        y = 4 + i * 3
        b.pad(name, 3, y, 0)
        b.pad(name, 27, y, 0)
        b.h(name, y, 3, 27, 0)
    bd = os.path.join(tmpdir, "good.json")
    sp = os.path.join(tmpdir, "good.solution.json")
    T.write_json(bd, b.board_dict())
    T.write_json(sp, b.solution_dict(bd, "x"))

    rep = T.check_artifacts(bd, sp, verbose=False)
    assert rep["ok"], "good board rejected: %r" % (rep["problems"][:3],)
    assert rep["min_inter_net_gap_mm"] >= 0.15 - 1e-9, rep["min_inter_net_gap_mm"]
    print("  OK clean board accepted, gap=%.4f" % rep["min_inter_net_gap_mm"])

    # perturb: move B's trace into A's
    with open(sp) as f:
        bad = json.load(f)
    for n in bad["nets"]:
        if n["net"] == "B":
            for t in n["traces"]:
                t["y1_mm"] = t["y2_mm"] = 4.0
    badp = os.path.join(tmpdir, "bad.solution.json")
    T.write_json(badp, bad)
    rep2 = T.check_artifacts(bd, badp, verbose=False)
    assert not rep2["ok"], "checker rubber-stamped a colliding solution"
    assert rep2["problem_count"] > 0
    print("  OK colliding solution rejected (%d problems)" % rep2["problem_count"])

    # perturb: break connectivity by deleting a trace
    with open(sp) as f:
        cut = json.load(f)
    for n in cut["nets"]:
        if n["net"] == "C":
            n["traces"] = [t for t in n["traces"] if t["x2_mm"] < 20]
    cutp = os.path.join(tmpdir, "cut.solution.json")
    T.write_json(cutp, cut)
    rep3 = T.check_artifacts(bd, cutp, verbose=False)
    assert not rep3["ok"], "checker missed a dangling net"
    assert rep3["unconnected_count"] > 0
    print("  OK dangling net rejected")


def test_fill_obstacles_preserves_solution(tmpdir):
    b = T.Board("obs", 40, 30, 4, clearance=0.15, trace_w=0.2)
    for i in range(6):
        name = "N%d" % i
        b.net(name)
        y = 4 + i * 4
        b.pad(name, 3, y, 0)
        b.pad(name, 37, y, 3)
        b.path(name, [(3, y, 0), (37, y, 0), (37, y, 3)])
    n = T.fill_obstacles(b, cover=0.5, cell=0.25)
    assert n > 0, "no obstacles placed"
    bd = os.path.join(tmpdir, "obs.json")
    sp = os.path.join(tmpdir, "obs.solution.json")
    T.write_json(bd, b.board_dict())
    T.write_json(sp, b.solution_dict(bd, "x"))
    rep = T.check_artifacts(bd, sp, verbose=False)
    assert rep["ok"], "obstacles cut the solution: %r" % (rep["problems"][:3],)
    print("  OK %d obstacles placed, solution intact, gap=%.4f"
          % (n, rep["min_inter_net_gap_mm"]))


def test_terminal_ids_are_globally_unique():
    """src/board.cpp:315 throws "duplicate terminal id" when two terminals in
    the WHOLE board share an id.  Emitting per-net ids (0,1,0,1,...) is the
    bug that broke `router analyze` on the first real board."""
    b = T.Board("ids", 40, 30, 2, clearance=0.15, trace_w=0.2)
    for i in range(5):
        name = "N%d" % i
        b.net(name)
        y = 4 + i * 4
        b.pad(name, 3, y, 0)
        b.pad(name, 37, y, 0)
        b.path(name, [(3, y, 0), (37, y, 0)])
    bd = b.board_dict()
    ids = []
    for n in bd["nets"]:
        for t in n["terminals"]:
            ids.append(t["id"])
    assert len(ids) == 10, ids
    assert len(set(ids)) == len(ids), "terminal ids not globally unique: %r" % (sorted(ids),)
    print("  OK %d globally unique terminal ids" % len(ids))


def main():
    import tempfile

    tmpdir = tempfile.mkdtemp(prefix="torture-test-")
    print("scratch:", tmpdir)
    test_geometry()
    test_refuses_foreign()
    test_via_spans_all_layers()
    test_keepout_refuses_copper()
    test_checker_is_not_a_rubber_stamp(tmpdir)
    test_fill_obstacles_preserves_solution(tmpdir)
    test_terminal_ids_are_globally_unique()
    print("ALL LIB TESTS PASSED")


if __name__ == "__main__":
    main()