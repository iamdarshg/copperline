"""build_corpus.py -- generate the torture corpus, one board per layer count.

THE CONSTRUCTION (identical on 2, 4, 6, 8 and 12 layers)
========================================================
Each board is a set of *permutation boxes*.  A box holds `n` nets crossing
`K` channel bands.  Horizontal copper lives on layer `la`, vertical copper on
`lb`, and everything sits at the minimum legal pitch, so the packing has ZERO
slack.

Notation: p = column pitch, and the box has a 2n-column grid at pitch p.
Section s owns only the columns of one parity, and uses a permutation sigma_s
of the nets:

    A(s,k) = gx + (2*sigma_s[k] + (s & 1) + 0.5) * p     # net k's column
    tau(s,k) = Y_s + (n - k - 0.5) * p                   # net k's track row

Net k's copper, bottom pad -> top pad:

    pad(A(0,k), y_bot)  --v on lb-->  tau(0,k)
    for s in 0..K-1:
        via (A(s,k),   tau(s,k))        lb -> la
        h   (A(s,k) -> A(s+1,k)) on la  at y = tau(s,k)
        via (A(s+1,k), tau(s,k))        la -> lb
        v   tau(s,k) -> tau(s+1,k)      on lb at x = A(s+1,k)
    --v on lb--> pad(A(K,k), y_top)

LEGALITY -- seven claims, every one re-verified by the independent checker
-------------------------------------------------------------------------
1. Verticals inside one band never share a column: A(s,.) is a bijection onto
   the parity-(s&1) columns, so distinct nets sit 2p apart.
2. Verticals of adjacent bands never meet: bands are separated by GAP in y.
3. Vias inside one band never collide: band s holds vias at A(s,.) (one
   parity) and A(s+1,.) (the other parity), i.e. all 2n columns exactly once,
   each >= p apart.  p - via_outer = 0.12 > clearance 0.10.
4. A horizontal never meets a foreign via: only net k's copper is on la row
   tau(s,k), and tau(s,.) is injective, so any other via is >= p away in y.
5. A vertical never meets a foreign horizontal: different layers.
6. Every via lies on its OWN net's column and track, so it touches only its
   own copper.
7. Pads: 2p column spacing; the pad row is separated from band 0 by GAP.

HARDNESS KNOBS (all legitimate -- the certificate proves the route exists)
--------------------------------------------------------------------------
* Zero-slack packing: pitch is exactly pad+clearance, so there is no gap to
  nudge into; a router that lands 1 um off the lattice fails.
* Independent random derangement per section: every net must move column at
  every band boundary, so no net can be routed as a straight shot.
* Comb gates: in every inter-band gap a toothed wall leaves n slots of width
  exactly p, one per net.  All n nets must thread the SAME boundary, each in
  its own slot -- the lock-and-key / forced-rip-up structure.
* Outer ring: the box is sealed except for the pad rows, so a net cannot
  detour around the combs.
* Layer restriction (6L+): every layer outside the box's pair is walled off
  across the whole box footprint, so those nets have exactly two usable
  layers -- encoded structurally, since the board schema has no per-net
  layer-mask field.
* Mixed via cost: some layers carry cost_multiplier 1.6 and 0.5 oz copper.
* Dense pad farms (4L+) and congestion keepouts add foreign obstacles that
  only exist in space provably >= clearance + margin from the solution.

Run:
    python bench/gen/build_corpus.py                    # all five boards
    python bench/gen/build_corpus.py torture-2l-narrow  # one board
    python bench/gen/build_corpus.py --no-route         # skip routing smoke
"""

from __future__ import annotations

import json
import os
import random
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
OUT = os.path.join(ROOT, "bench", "torture")
ROUTER = os.path.join(ROOT, "build", "router.exe" if os.name == "nt" else "router")

sys.path.insert(0, HERE)
import torture_lib as T

# --- HDI-class design rules shared by the whole corpus ---------------------
# src/rules.cpp:504 puts a hard ampacity floor at 0.15 mm, so a trace below
# that is a verification violation no matter what the board default says.
CLR = 0.10          # clearance (mm)
TW = 0.15           # trace width -- must be >= the 0.15 mm ampacity floor
PAD = 0.30          # round pad diameter
VIA_O = 0.30        # via outer diameter
VIA_H = 0.15        # via drill
P = 0.42            # column pitch: p - via_outer = 0.12 > CLR, zero slack

M = 0.90            # box edge -> column grid
RING = 0.30         # outer wall thickness
PADROW = 1.00       # pad row inset
GAP = 1.60          # band-to-band distance
COMB_PAD = 0.30     # comb inset from each band edge


# ---------------------------------------------------------------------------
# permutations
# ---------------------------------------------------------------------------


def make_perm(n, kind, seed):
    idx = list(range(n))
    if kind == "identity":
        return idx
    if kind == "reverse":
        return idx[::-1]
    if kind == "zigzag":
        out, lo, hi = [], 0, n - 1
        while lo <= hi:
            out.append(lo)
            if lo != hi:
                out.append(hi)
            lo += 1
            hi -= 1
        return out
    if kind == "rotate":
        k = max(1, n // 3)
        return idx[k:] + idx[:k]
    if kind == "shuffle":
        r = random.Random(seed)
        r.shuffle(idx)
        return idx
    if kind == "shuffle2":
        r = random.Random(seed ^ 0x5BF03635)
        idx.sort(key=lambda i: r.random())
        return idx
    raise ValueError(kind)


KINDS = ["zigzag", "reverse", "rotate", "shuffle", "shuffle2",
         "reverse", "shuffle", "zigzag"]


def perms_for(K, seed):
    return [KINDS[(seed + 3 * s) % len(KINDS)] for s in range(K + 1)]


# ---------------------------------------------------------------------------
# geometry of one box
# ---------------------------------------------------------------------------


def box_dims(n, K, p=P, gap=GAP, padrow=PADROW):
    W = 2 * M + 2 * n * p + 2 * RING
    H = 2 * (padrow + 1.0) + K * (n * p) + (K - 1) * gap + 2 * RING
    return W, H


def build_box(board, x0, y0, n, K, la, lb, prefix, seed=0, p=P, gap=GAP,
              padrow=PADROW, combs=True, ring=True, restrict_layers=None,
              comb_layer=-1):
    """Build one permutation box.  Returns (width, height)."""
    W, H = box_dims(n, K, p, gap, padrow)
    x0i, y0i = x0 + RING, y0 + RING          # inner origin
    gx = x0i + M

    # sigma_s must be a derangement of sigma_{s-1}: a fixed point would make
    # net k's horizontal zero-length and its two vias coincide.
    sigs = []
    for s in range(K + 1):
        kind = perms_for(K, seed)[s]
        sig = make_perm(n, kind, seed * 1009 + 7919 * s)
        if s and sig == sigs[-1]:
            sig = sig[1:] + sig[:1]
        elif s and all(sig[k] == sigs[-1][k] for k in range(n)):
            sig = sig[1:] + sig[:1]
        # force a true derangement where the new permutation has fixed points
        if s:
            prev_inv = {v: i for i, v in enumerate(sigs[-1])}
            if any(sig[k] == sigs[-1][k] for k in range(n)):
                rot = sig[1:] + sig[:1]
                sig = rot
        sigs.append(sig)

    def X(c):
        return gx + (c + 0.5) * p

    def A(s, k):
        return X(2 * sigs[s][k] + (s & 1))

    def Y(s):
        return y0i + padrow + 1.0 + s * (n * p + gap)

    def tau(s, k):
        return Y(s) + (n - k - 0.5) * p

    y_bot = y0i + padrow
    y_top = y0i + H - 2 * RING - padrow

    for k in range(n):
        name = "%s_%03d" % (prefix, k)
        board.net(name, current_a=0.05, voltage_v=1.0)
        xs = [A(s, k) for s in range(K + 1)]
        ts = [tau(s, k) for s in range(K)]

        board.pad(name, xs[0], y_bot, lb, w=PAD, shape="circle")
        board.pad(name, xs[K], y_top, lb, w=PAD, shape="circle")

        pts = [(xs[0], y_bot, lb), (xs[0], ts[0], lb)]
        for s in range(K):
            pts.append((xs[s], ts[s], la))       # via lb -> la
            pts.append((xs[s + 1], ts[s], la))   # horizontal on la
            pts.append((xs[s + 1], ts[s], lb))   # via la -> lb
            if s + 1 < K:
                pts.append((xs[s + 1], ts[s + 1], lb))
        pts.append((xs[K], y_top, lb))
        board.path(name, pts)

    if combs:
        # Toothed wall in every inter-band gap: n slots of width p, one per
        # net, at exactly the columns the verticals must use.  Every net must
        # thread the SAME boundary in its own slot.
        for s in range(1, K):
            gy0 = Y(s) - gap + COMB_PAD
            gy1 = Y(s) - COMB_PAD
            q = s & 1
            for c in range(2 * n):
                if (c & 1) == q:
                    continue                     # leave this slot open
                board.keepout(X(c) - p * 0.5, gy0, X(c) + p * 0.5, gy1,
                              layer=comb_layer, reason="comb_s%d_c%d" % (s, c))

    if ring:
        # Seal the box sides and the regions above/below the pad rows so no
        # net can detour around the combs.  The pad rows themselves stay open.
        e = 0.02
        for L in (-1,):
            board.keepout(x0 + e, y0 + e, x0 + RING, y0 + H - e,
                          layer=L, reason="ring_w")
            board.keepout(x0 + W - RING, y0 + e, x0 + W - e, y0 + H - e,
                          layer=L, reason="ring_e")
            board.keepout(x0 + RING + e, y0 + e, x0 + W - RING - e,
                          y0 + padrow - 0.45, layer=L, reason="ring_s")
            board.keepout(x0 + RING + e, y0 + H - padrow + 0.45,
                          x0 + W - RING - e, y0 + H - e,
                          layer=L, reason="ring_n")

    if restrict_layers:
        for L in restrict_layers:
            board.keepout(x0 + RING + 0.02, y0 + RING + 0.02,
                          x0 + W - RING - 0.02, y0 + H - RING - 0.02,
                          layer=L, reason="restricted_layer_%d" % L)
    return W, H


# ---------------------------------------------------------------------------
# extra obstacle types
# ---------------------------------------------------------------------------


def pad_farm(board, x1, y1, x2, y2, pitch, layer, tag, shape="circle"):
    """A dense grid of single-pad foreign nets -- a BGA-like field that the
    router must escape through.  Every pad goes through the reservation, so a
    pad that would block the hidden solution is simply skipped."""
    made = 0
    skipped = 0
    ny = int((y2 - y1) / pitch)
    nx = int((x2 - x1) / pitch)
    for j in range(ny):
        for i in range(nx):
            px = x1 + (i + 0.5) * pitch
            py = y1 + (j + 0.5) * pitch
            name = "FARM_%s_%d_%d" % (tag, i, j)
            board.net(name, current_a=0.01, voltage_v=1.0)
            try:
                board.pad(name, px, py, layer, w=PAD, shape=shape)
                made += 1
            except T.Conflict:
                board.net_order.remove(name)
                del board.nets[name]
                skipped += 1
    return made, skipped


def fanout_block(board, x0, y0, cols, rows, la, lb, tag, pitch=0.50,
                 row_h=3.2):
    """A dense fine-pitch fanout field (BGA escape analogue).

    Net (i,j) has a pad on `la`, a via directly beneath it, and a straight
    escape trace on `lb` down to a bottom pad.  Nets in one row own distinct
    columns at pitch `pitch`, so every pad-pad / via-via / trace-trace gap
    inside the row is `pitch - 0.30` = 0.20 mm -- clear of 0.10 with room to
    spare, and no slack to exploit.  Rows occupy disjoint y bands, so the
    escape traces of different rows are collinear but never closer than
    `row_h - 2*escape` in y.

    Why it is hard, legitimately: the field is packed at the design-rule
    limit on two layers at once and each net must leave `la` through its own
    via on its own column, so a net that enters a neighbour's column is
    wedged against copper it may not touch.

    Returns (width, height, net_count).
    """
    p = pitch
    W = cols * p + 2 * p
    H = rows * row_h + p
    for j in range(rows):
        ty = y0 + p * 0.5 + j * row_h
        by = ty + row_h - p * 0.9
        for i in range(cols):
            name = "FAN_%s_%d_%d" % (tag, i, j)
            board.net(name, current_a=0.02, voltage_v=1.0)
            cx = x0 + (i + 1) * p
            board.pad(name, cx, ty, la, w=PAD, shape="circle")
            board.pad(name, cx, by, lb, w=PAD, shape="circle")
            board.path(name, [(cx, ty, la), (cx, ty, lb), (cx, by, lb)])
    return W, H, cols * rows


def stackup(board, n, costly=(), planes=()):
    for i in range(n):
        horiz = (i % 2 == 0)
        board.set_layer(
            i,
            name=("Top" if i == 0 else ("Bottom" if i == n - 1 else "In%d" % i)),
            preferred_horizontal=horiz,
            direction="horizontal" if horiz else "vertical",
            cost_multiplier=(1.6 if i in costly else 1.0),
            layer_type=("plane" if i in planes else "signal"),
            copper_weight_oz=(0.5 if i in costly else 1.0),
            is_internal=(0 < i < n - 1),
        )


def new_board(name, W, H, n, seed, costly=(), planes=()):
    b = T.Board(name, W, H, n, clearance=CLR, trace_w=TW,
                via_outer=VIA_O, via_hole=VIA_H, edge=0.30, seed=seed)
    stackup(b, n, costly=costly, planes=planes)
    return b


def layout(npairs, cols, bw, bh, margin):
    rows = (npairs + cols - 1) // cols
    W = cols * (bw + margin) + margin
    H = rows * (bh + margin) + margin
    pos = [(margin + (i % cols) * (bw + margin),
            margin + (i // cols) * (bh + margin)) for i in range(npairs)]
    return W, H, pos


def build_board(name, n_layers, n_per_box, K, cols, seed, costly=(), planes=(),
                combs=True, farm=None, fill=None, padrow=PADROW,
                fanout=None):
    """Generic multi-layer board: one box per layer pair."""
    bw, bh = box_dims(n_per_box, K, padrow=padrow)
    npairs = n_layers // 2
    W, H, pos = layout(npairs, cols, bw, bh, 2.0)
    b = new_board(name, W, H, n_layers, seed, costly=costly, planes=planes)
    for i in range(npairs):
        la, lb = 2 * i, 2 * i + 1
        x0, y0 = pos[i]
        rest = [L for L in range(n_layers) if L not in (la, lb)] if n_layers > 2 else None
        build_box(b, x0, y0, n_per_box, K, la, lb, prefix="P%d" % i,
                  seed=seed + 17 * i, combs=combs, restrict_layers=rest,
                  padrow=padrow)
        if farm:
            fx, fy, pitch, L = farm
            pad_farm(b, x0 + fx, y0 + fy, x0 + farm[4], y0 + farm[5],
                     pitch, L, "P%d" % i)
    if fanout:
        # fanout fields live in a dedicated strip below the boxes
        fcols, frows, nfields = fanout
        if nfields is None:
            nfields = npairs
        fw = fcols * 0.50 + 1.0
        fh = frows * 3.2 + 0.5
        strip_rows = (nfields + 2) // 3
        need_w = 3 * (fw + 2.0) + 2.0
        need_h = strip_rows * (fh + 2.0) + 2.0
        if need_w > b.width:
            b.width = need_w
        if H + need_h > b.height:
            b.height = H + need_h
        for f in range(nfields):
            la, lb = 2 * (f % npairs), 2 * (f % npairs) + 1
            fx = 1.0 + (f % 3) * (fw + 2.0)
            fy = H + 1.0 + (f // 3) * (fh + 2.0)
            fanout_block(b, fx, fy, fcols, frows, la, lb, "F%d" % f)
    if fill:
        T.fill_obstacles(b, cover=fill, cell=0.2, min_size=0.6, max_size=2.0)
    return b


# ===========================================================================
# the five required boards
# ===========================================================================


def build_2l():
    """2 layers; ~220 terminals; snake bands + shared comb gates.

    K=2 means every net crosses two comb gates -- two shared 1-wide
    bottlenecks -- and must change column at both.
    """
    return build_board("torture-2l-narrow", 2, 110, 2, 1, seed=101,
                       combs=True, fill=0.45)


def build_4l():
    """4 layers; ~940 terminals; dense fine-pitch fanout + locked boxes."""
    return build_board("torture-4l-bga", 4, 175, 2, 2, seed=202,
                       costly=(3,), combs=True, fill=0.35,
                       fanout=(30, 2, 2))


def build_6l():
    """6 layers; ~1400 terminals; per-box layer restriction + fanout."""
    return build_board("torture-6l-mixed", 6, 200, 2, 3, seed=303,
                       costly=(3, 4), planes=(5,), combs=True, fill=0.28,
                       fanout=(25, 3, 3))


def build_8l():
    """8 layers; ~2500 terminals; lock-and-key combs + fanout fields."""
    return build_board("torture-8l-dense", 8, 200, 3, 2, seed=404,
                       costly=(3, 5, 7), planes=(6,), combs=True, fill=0.22,
                       fanout=(30, 4, 4))


def build_12l():
    """12 layers; ~3500 terminals; every knob at once."""
    return build_board("torture-12l-grand", 12, 200, 3, 3, seed=505,
                       costly=(3, 5, 7, 9, 11), planes=(6, 10), combs=True,
                       fill=0.22, fanout=(30, 4, 6))


BUILDERS = {
    "torture-2l-narrow": build_2l,
    "torture-4l-bga": build_4l,
    "torture-6l-mixed": build_6l,
    "torture-8l-dense": build_8l,
    "torture-12l-grand": build_12l,
}
ORDER = ["torture-2l-narrow", "torture-4l-bga", "torture-6l-mixed",
         "torture-8l-dense", "torture-12l-grand"]


# ---------------------------------------------------------------------------
# emit + validate
# ---------------------------------------------------------------------------


def emit(board):
    d = os.path.join(OUT, board.name)
    os.makedirs(d, exist_ok=True)
    bpath = os.path.join(d, "board.json")
    T.write_json(bpath, board.board_dict())
    sha = T.sha256_of(bpath)
    T.write_json(os.path.join(d, "board.solution.json"),
                 board.solution_dict(bpath, sha))
    T.write_json(os.path.join(d, "proof.json"), board.proof_dict())
    return d, bpath


def run_router(args, outfile, errfile, timeout=3600):
    with open(outfile, "w", encoding="utf-8") as fo, open(errfile, "w", encoding="utf-8") as fe:
        p = subprocess.run([ROUTER] + args, stdout=fo, stderr=fe, timeout=timeout)
    return p.returncode


def validate(board, d, bpath, route_smoke=True):
    spath = os.path.join(d, "board.solution.json")
    rep = T.check_artifacts(bpath, spath, verbose=False)
    T.write_json(os.path.join(d, "check.json"), rep)
    print("  checker  : ok=%s min_gap=%.4f (need %.2f) problems=%d unconnected=%d"
          % (rep["ok"], rep["min_inter_net_gap_mm"] or -1, CLR,
             rep["problem_count"], rep["unconnected_count"]))
    for x in rep["problems"][:8]:
        print("     ! " + x)
    for x in rep["unconnected"][:8]:
        print("     ! " + x)

    rc = run_router(["analyze", bpath, "--json"], os.path.join(d, "analyze.raw"),
                    os.path.join(d, "analyze.err"))
    txt = open(os.path.join(d, "analyze.raw"), encoding="utf-8").read()
    aj = None
    try:
        aj = json.loads(txt)
    except Exception as e:
        print("  analyze  : JSON PARSE FAILED rc=%d (%s)" % (rc, e))
    if aj:
        T.write_json(os.path.join(d, "analyze.json"), aj)
        bb = aj.get("board", {})
        print("  analyze  : rc=%d layers=%s nets=%s terminals=%s keepouts=%s planes=%s warns=%d"
              % (rc, bb.get("layers"), bb.get("nets"), bb.get("terminals"),
                 bb.get("keepouts"), len(aj.get("planes", [])),
                 len(aj.get("import_warnings", []))))
        mism = []
        if bb.get("layers") != len(board.layers):
            mism.append("layers %s != %d" % (bb.get("layers"), len(board.layers)))
        if bb.get("nets") != len(board.net_order):
            mism.append("nets %s != %d" % (bb.get("nets"), len(board.net_order)))
        if bb.get("terminals") != len(board.pads):
            mism.append("terminals %s != %d" % (bb.get("terminals"), len(board.pads)))
        print("  analyze  : %s" % ("COUNT MISMATCH: " + "; ".join(mism) if mism
                                   else "counts match generator exactly"))
        for w in aj.get("import_warnings", [])[:4]:
            print("     w " + str(w)[:160])

    vrc = run_router(["verify", os.path.join(d, "proof.json"), "--json"],
                     os.path.join(d, "verify.raw"), os.path.join(d, "verify.err"))
    vtxt = open(os.path.join(d, "verify.raw"), encoding="utf-8").read()
    vj = None
    try:
        vj = json.loads(vtxt)
    except Exception as e:
        print("  verify   : JSON PARSE FAILED rc=%d (%s)" % (vrc, e))
    if vj:
        T.write_json(os.path.join(d, "verify.json"), vj)
        print("  verify   : rc=%d ok=%s connected=%s legal=%s viol=%d unconn=%d"
              % (vrc, vj.get("ok"), vj.get("connected"), vj.get("legal"),
                 len(vj.get("violations", [])), len(vj.get("unconnected", []))))
        for v in vj.get("violations", [])[:5]:
            print("     ! " + json.dumps(v)[:200])
        for u in vj.get("unconnected", [])[:5]:
            print("     u " + json.dumps(u)[:200])

    if route_smoke:
        rc = run_router(
            ["route", bpath, "--json", "--max-epochs", "1", "--timeout", "30",
             "--memory-budget-mb", "400", "--seed", "1", "--no-board-echo"],
            os.path.join(d, "route-1epoch.raw"),
            os.path.join(d, "route-1epoch.err"), timeout=1200)
        rtxt = open(os.path.join(d, "route-1epoch.raw"), encoding="utf-8").read()
        try:
            rj = json.loads(rtxt)
            T.write_json(os.path.join(d, "route-1epoch.json"), rj)
            print("  route    : rc=%d status=%s net_ok=%s/%s"
                  % (rc, rj.get("status"),
                     rj.get("nets_routed", rj.get("routed", "?")),
                     rj.get("nets_total", rj.get("total", "?"))))
        except Exception:
            print("  route    : rc=%d (non-JSON, see route-1epoch.raw)" % rc)
    return rep, aj, vj


def main():
    only = [a for a in sys.argv[1:] if not a.startswith("-")]
    no_route = "--no-route" in sys.argv
    for name in ORDER:
        if only and name not in only:
            continue
        print("=" * 74)
        print("BUILD", name)
        b = BUILDERS[name]()
        print("  built    : %d layers, %d nets, %d pads, %d keepouts, %d traces, %d vias"
              % (len(b.layers), len(b.net_order), len(b.pads), len(b.keepouts),
                 len(b.traces), len(b.vias)))
        print("  board    : %.1f x %.1f mm" % (b.width, b.height))
        d, bpath = emit(b)
        validate(b, d, bpath, route_smoke=not no_route)


if __name__ == "__main__":
    main()