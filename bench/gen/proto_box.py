"""Prototype + proof harness for the permutation-box construction.

Builds ONE box and immediately runs the independent checker on it.  Iterate
here (fast) before scaling to the five corpus boards.
"""

from __future__ import annotations

import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import torture_lib as T

CLR = 0.10
TW = 0.10
PAD = 0.30
VIA_O = 0.30
VIA_H = 0.15
P = 0.42          # column pitch.  p - via_outer = 0.12 > clearance 0.10

M = 0.90          # box edge -> column grid
RING = 0.30       # outer wall thickness
PADROW = 1.00     # pad row inset from band 0
GAP = 1.60        # band-to-band distance
COMB_PAD = 0.38   # inset of comb from the band edges


def box_dims(n, K, p=P, gap=GAP, padrow=PADROW):
    W = 2 * M + 2 * n * p
    H = 2 * (padrow + 1.0) + K * (n * p) + (K - 1) * gap
    return W, H


def build_box(board, x0, y0, n, K, la, lb, prefix, seed=0, p=P,
              gap=GAP, padrow=PADROW, ring=True, combs=True):
    W, H = box_dims(n, K, p, gap, padrow)
    gx = x0 + M
    Gw = 2 * n * p

    # ---- permutations: sigma_s must be a DERRANGEMENT of sigma_{s-1} so that
    # every net actually has to move column between sections (a fixed point
    # would make its horizontal zero-length and its two vias coincide).
    import build_corpus as BC
    sigs = []
    for s in range(K + 1):
        kind = BC.KINDS[(seed + 3 * s) % len(BC.KINDS)]
        sig = BC.make_perm(n, kind, seed * 1009 + 7919 * s)
        if s and any(sig[k] == sigs[-1][k] for k in range(n)):
            # force a derangement: rotate by 1 wherever it fixed a point
            nxt = sig[1:] + sig[:1]
            sig = nxt
        sigs.append(sig)

    def X(c):
        return gx + (c + 0.5) * p

    def A(s, k):
        # band s uses columns of parity (s % 2) only -> a via of band s can
        # never sit on a column used by band s+1's verticals
        return X(2 * sigs[s][k] + (s % 2))

    def Y(s):
        return y0 + padrow + 1.0 + s * (n * p + gap)

    def tau(s, k):
        return Y(s) + (n - k - 0.5) * p

    y_bot = y0 + padrow
    y_top = y0 + H - padrow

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
        # A comb (toothed wall) in every band-to-band gap: n slots of width p
        # at exactly the columns the verticals must use, teeth p wide between
        # them.  All n nets must thread the same boundary, each in its slot.
        for s in range(1, K):
            gy0 = Y(s) - gap + COMB_PAD
            gy1 = Y(s) - COMB_PAD
            q = s % 2
            for c in range(2 * n):
                if (c % 2) == q:
                    continue
                board.keepout(X(c) - p * 0.5, gy0, X(c) + p * 0.5, gy1,
                              layer=-1, reason="comb_s%d_c%d" % (s, c))

    if ring:
        # Outer wall so the combs cannot be bypassed by routing around the box.
        e = 0.02
        for L in (-1,):
            board.keepout(x0 + e, y0 + e, x0 + RING, y0 + H - e,
                          layer=L, reason="ring_w")
            board.keepout(x0 + W - RING, y0 + e, x0 + W - e, y0 + H - e,
                          layer=L, reason="ring_e")
            board.keepout(x0 + RING + e, y0 + e, x0 + W - RING - e,
                          y0 + padrow - 0.42, layer=L, reason="ring_s")
            board.keepout(x0 + RING + e, y0 + H - padrow + 0.42,
                          x0 + W - RING - e, y0 + H - e,
                          layer=L, reason="ring_n")
    return W, H


def main():
    n, K = 12, 2
    W, H = box_dims(n, K)
    b = T.Board("proto", W + 2.0, H + 2.0, 2, clearance=CLR, trace_w=TW,
                via_outer=VIA_O, via_hole=VIA_H, edge=0.2, seed=1)
    for i in range(2):
        horiz = i == 0
        b.set_layer(i, name="L%d" % i, preferred_horizontal=horiz,
                    direction="horizontal" if horiz else "vertical")
    build_box(b, 1.0, 1.0, n, K, la=0, lb=1, prefix="P", seed=7)
    print("box %d nets x %d sections -> %.1f x %.1f mm"
          % (n, K, W, H))
    print("nets=%d pads=%d traces=%d vias=%d keepouts=%d"
          % (len(b.net_order), len(b.pads), len(b.traces), len(b.vias),
             len(b.keepouts)))
    d = tempfile.mkdtemp(prefix="proto-")
    bp = os.path.join(d, "board.json")
    sp = os.path.join(d, "board.solution.json")
    T.write_json(bp, b.board_dict())
    T.write_json(sp, b.solution_dict(bp, "x"))
    rep = T.check_artifacts(bp, sp, verbose=False)
    print("ok=%s min_gap=%.4f problems=%d unconnected=%d"
          % (rep["ok"], rep["min_inter_net_gap_mm"] or -1,
             rep["problem_count"], rep["unconnected_count"]))
    for x in rep["problems"][:8]:
        print("  ! " + x)
    for x in rep["unconnected"][:8]:
        print("  ! " + x)
    return 0 if rep["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())