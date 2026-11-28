"""torture_lib.py -- constructive hard-but-routable PCB corpus primitives.

DESIGN CONTRACT
---------------
Every piece of copper in the hidden solution is axis-aligned:

  * a trace is an axis-aligned rectangle (length x width),
  * a via is a square of side `via_outer` (a circle's bounding square --
    conservative, never optimistic),
  * a pad is a rectangle (circular pads use their bounding square -- again
    conservative).

Therefore a clearance test reduces to an exact rectangle-to-rectangle
distance, and a solution that passes THIS test also passes a checker that
models circles exactly.

Routability is guaranteed by construction, not by hope:

  * paths are laid down one primitive at a time (``h`` / ``v`` / ``via``)
    through a ``Reservation`` that refuses any placement that violates
    clearance against a foreign net, a keepout, a pad, a plane or the board
    edge;
  * obstacles are placed afterwards, only inside space that is already known
    to be at least ``clearance + margin`` away from every solution item, so an
    obstacle can never cut the hidden solution;
  * the emitted artifacts are re-checked from scratch by ``check_artifacts``
    (a second, independent code path that parses the JSON files back), and are
    additionally submitted to the router's own ``verify`` command.

Coordinates are millimetres in plain math orientation (y grows up).
"""

from __future__ import annotations

import json
import math
import os
import random
from collections import defaultdict

EPS = 1e-9

# ---------------------------------------------------------------------------
# rectangle primitives
# ---------------------------------------------------------------------------


def rnorm(x1, y1, x2, y2):
    return (min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2))


def rgap(a, b):
    """Euclidean distance between two axis-aligned rects (0 if they touch)."""
    dx = max(a[0] - b[2], b[0] - a[2], 0.0)
    dy = max(a[1] - b[3], b[1] - a[3], 0.0)
    if dx <= 0.0 and dy <= 0.0:
        return 0.0
    if dx <= 0.0:
        return dy
    if dy <= 0.0:
        return dx
    return math.hypot(dx, dy)


def rinflate(r, d):
    return (r[0] - d, r[1] - d, r[2] + d, r[3] + d)


def rcenter(r):
    return ((r[0] + r[2]) * 0.5, (r[1] + r[3]) * 0.5)


def rintersects(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


# ---------------------------------------------------------------------------
# spatial index
# ---------------------------------------------------------------------------


class Index:
    def __init__(self, cell=2.0):
        self.cell = cell
        self.buckets = defaultdict(list)

    def _cells(self, r, pad=0.0):
        c = self.cell
        i0 = int(math.floor((r[0] - pad) / c))
        i1 = int(math.floor((r[2] + pad) / c))
        j0 = int(math.floor((r[1] - pad) / c))
        j1 = int(math.floor((r[3] + pad) / c))
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                yield (i, j)

    def insert(self, layer, rect, tag, pad=0.0):
        for k in self._cells(rect, pad):
            self.buckets[(layer,) + k].append(tag)

    def query(self, layer, rect, pad=0.0):
        seen = set()
        out = []
        for k in self._cells(rect, pad):
            for tag in self.buckets.get((layer,) + k, ()):
                if tag not in seen:
                    seen.add(tag)
                    out.append(tag)
        return out


# ---------------------------------------------------------------------------
# board model
# ---------------------------------------------------------------------------

LAYER_DEFAULTS = dict(
    preferred_horizontal=None,
    cost_multiplier=1.0,
    layer_type="signal",
    copper_weight_oz=1.0,
)


class Conflict(Exception):
    pass


class Board:
    """A board under construction, with solution geometry and obstacles."""

    def __init__(
        self,
        name,
        width,
        height,
        n_layers=2,
        clearance=0.15,
        trace_w=0.2,
        via_outer=0.5,
        via_hole=0.25,
        edge=0.4,
        seed=1,
        note="",
    ):
        self.name = name
        self.width = float(width)
        self.height = float(height)
        self.clearance = float(clearance)
        self.trace_w = float(trace_w)
        self.via_outer = float(via_outer)
        self.via_hole = float(via_hole)
        self.edge = float(edge)
        self.rng = random.Random(seed)
        self.note = note

        self.layers = []
        for i in range(n_layers):
            horiz = (i % 2 == 0)
            self.layers.append(
                dict(
                    id=i,
                    name="Top" if i == 0 else ("Bottom" if i == n_layers - 1 else "In%d" % i),
                    preferred_horizontal=horiz,
                    direction="horizontal" if horiz else "vertical",
                    cost_multiplier=1.0,
                    layer_type="signal",
                    copper_weight_oz=1.0,
                    is_internal=(i != 0 and i != n_layers - 1),
                    dielectric_thickness_mm=0.11,
                    dielectric_er=4.2,
                    impedance_model="stripline" if 0 < i < n_layers - 1 else "microstrip",
                )
            )

        self.nets = {}          # name -> dict
        self.net_order = []
        self.pads = []          # dicts
        self.keepouts = []
        self.planes = []
        self.traces = []
        self.vias = []
        self.notes = []

        self._items = []        # (net, layer, rect, kind, obj)
        self._index = Index(cell=2.0)

    # -- layers ------------------------------------------------------------
    def set_layer(self, lid, **kw):
        for k, v in kw.items():
            if k not in self.layers[lid]:
                raise KeyError("unknown layer key %r" % k)
            self.layers[lid][k] = v
        return self.layers[lid]

    def h_layers(self):
        return [l["id"] for l in self.layers if l["preferred_horizontal"]]

    def v_layers(self):
        return [l["id"] for l in self.layers if not l["preferred_horizontal"]]

    # -- nets --------------------------------------------------------------
    def net(self, name, **kw):
        if name in self.nets:
            return self.nets[name]
        n = dict(id=len(self.net_order), name=name, terminals=[])
        n.update(kw)
        self.nets[name] = n
        self.net_order.append(name)
        return n

    def _netname(self, net):
        return net if isinstance(net, str) else net["name"]

    # -- primitive registration with clearance enforcement ------------------
    def _register(self, net, layers, rect, kind, obj):
        self._items.append((net, layers, rect, kind, obj))
        for L in layers:
            self._index.insert(L, rect, len(self._items) - 1, pad=self.clearance + 0.5)

    def _conflicts(self, net, layers, rect, kind="copper"):
        bad = []
        seen = set()
        for L in layers:
            for idx in self._index.query(L, rect, pad=self.clearance + 0.5):
                if idx in seen:
                    continue
                seen.add(idx)
                onet, olayers, orect, okind, _o = self._items[idx]
                if L not in olayers:
                    continue
                g = rgap(rect, orect)
                # A keepout blocks everything, whatever its net.  Copper only
                # has to clear copper that belongs to a DIFFERENT net.
                if okind == "keepout":
                    need = self.clearance
                elif onet != net:
                    need = self.clearance
                else:
                    need = 0.0
                if g < need - EPS:
                    bad.append((okind, onet, L, round(g, 4), orect))
        return bad

    def _require_inside(self, rect, what):
        if (
            rect[0] < self.edge - EPS
            or rect[1] < self.edge - EPS
            or rect[2] > self.width - self.edge + EPS
            or rect[3] > self.height - self.edge + EPS
        ):
            raise Conflict("%s outside usable area: %r" % (what, rect))

    # -- copper ------------------------------------------------------------
    def pad(self, net, x, y, layer=0, w=0.45, h=None, shape="circle", rot=0.0, pin=None):
        name = self._netname(net)
        if name not in self.nets:
            raise Conflict("pad on unknown net %r" % name)
        if h is None:
            h = w
        rect = rnorm(x - w / 2.0, y - h / 2.0, x + w / 2.0, y + h / 2.0)
        self._require_inside(rect, "pad %s" % name)
        bad = self._conflicts(name, [layer], rect)
        if bad:
            raise Conflict("pad %s conflicts: %r" % (name, bad[:3]))
        p = dict(net=name, x=float(x), y=float(y), w=float(w), h=float(h),
                 layer=int(layer), shape=shape, rot=float(rot), pin=pin)
        self.pads.append(p)
        self.nets[name]["terminals"].append(p)
        self._register(name, [layer], rect, "pad", p)
        return p

    def h(self, net, y, x0, x1, layer, w=None):
        name = self._netname(net)
        w = self.trace_w if w is None else w
        if abs(x1 - x0) < EPS:
            raise Conflict("zero-length h run on %s" % name)
        rect = rnorm(min(x0, x1), y - w / 2.0, max(x0, x1), y + w / 2.0)
        self._require_inside(rect, "h %s" % name)
        bad = self._conflicts(name, [layer], rect)
        if bad:
            raise Conflict("h %s L%d y=%.3f x=[%.3f,%.3f] conflicts: %r"
                           % (name, layer, y, x0, x1, bad[:3]))
        t = dict(net=name, layer=int(layer), x1=float(x0), y1=float(y),
                 x2=float(x1), y2=float(y), width_mm=float(w))
        self.traces.append(t)
        self._register(name, [layer], rect, "trace", t)
        return t

    def v(self, net, x, y0, y1, layer, w=None):
        name = self._netname(net)
        w = self.trace_w if w is None else w
        if abs(y1 - y0) < EPS:
            raise Conflict("zero-length v run on %s" % name)
        rect = rnorm(x - w / 2.0, min(y0, y1), x + w / 2.0, max(y0, y1))
        self._require_inside(rect, "v %s" % name)
        bad = self._conflicts(name, [layer], rect)
        if bad:
            raise Conflict("v %s L%d x=%.3f y=[%.3f,%.3f] conflicts: %r"
                           % (name, layer, x, y0, y1, bad[:3]))
        t = dict(net=name, layer=int(layer), x1=float(x), y1=float(y0),
                 x2=float(x), y2=float(y1), width_mm=float(w))
        self.traces.append(t)
        self._register(name, [layer], rect, "trace", t)
        return t

    def via(self, net, x, y, top=None, bottom=None, outer=None, hole=None):
        name = self._netname(net)
        if top is None:
            top = 0
        if bottom is None:
            bottom = len(self.layers) - 1
        if top > bottom:
            top, bottom = bottom, top
        outer = self.via_outer if outer is None else outer
        hole = self.via_hole if hole is None else hole
        if not (0.0 < hole < outer):
            raise Conflict("bad via %f/%f" % (hole, outer))
        rect = rnorm(x - outer / 2.0, y - outer / 2.0, x + outer / 2.0, y + outer / 2.0)
        self._require_inside(rect, "via %s" % name)
        span = list(range(top, bottom + 1))
        bad = self._conflicts(name, span, rect)
        if bad:
            raise Conflict("via %s (%.3f,%.3f) L%d-%d conflicts: %r"
                           % (name, x, y, top, bottom, bad[:3]))
        v = dict(net=name, x=float(x), y=float(y), top_layer=int(top),
                 bottom_layer=int(bottom), outer_mm=float(outer), hole_mm=float(hole))
        self.vias.append(v)
        self._register(name, span, rect, "via", v)
        return v

    def keepout(self, x1, y1, x2, y2, layer=-1, reason=""):
        rect = rnorm(x1, y1, x2, y2)
        if rect[2] - rect[0] < 1e-6 or rect[3] - rect[1] < 1e-6:
            raise Conflict("degenerate keepout %r" % (rect,))
        layers = [l["id"] for l in self.layers] if layer is None or layer < 0 else [layer]
        # keepouts may abut each other; they must stay clear of copper already placed
        bad = []
        for L in layers:
            for idx in self._index.query(L, rect, pad=self.clearance + 0.5):
                onet, olayers, orect, okind, _o = self._items[idx]
                if okind == "keepout":
                    continue
                if L not in olayers:
                    continue
                if rgap(rect, orect) < self.clearance - EPS:
                    bad.append((okind, onet, L, round(rgap(rect, orect), 4)))
        if bad:
            raise Conflict("keepout %r conflicts: %r" % (rect, bad[:3]))
        k = dict(x1=rect[0], y1=rect[1], x2=rect[2], y2=rect[3],
                 layer=(layer if layer is not None and layer >= 0 else -1), reason=reason)
        self.keepouts.append(k)
        self._register(None, layers, rect, "keepout", k)
        return k

    def plane(self, net, x1, y1, x2, y2, layer):
        name = self._netname(net)
        rect = rnorm(x1, y1, x2, y2)
        bad = []
        for idx in self._index.query(layer, rect, pad=self.clearance + 0.5):
            onet, olayers, orect, okind, _o = self._items[idx]
            if layer not in olayers or okind == "keepout":
                continue
            if onet != name and rgap(rect, orect) < self.clearance - EPS:
                bad.append((okind, onet, round(rgap(rect, orect), 4)))
        if bad:
            raise Conflict("plane %s conflicts: %r" % (name, bad[:3]))
        p = dict(net=name, layer=int(layer), x1=rect[0], y1=rect[1], x2=rect[2], y2=rect[3])
        self.planes.append(p)
        self._register(name, [layer], rect, "plane", p)
        return p

    # -- composite helpers -------------------------------------------------
    def path(self, net, waypoints, w=None):
        """waypoints: [(x, y, layer), ...]; consecutive points must be axis
        aligned, and a layer change must happen at a stationary point."""
        prev = None
        for (x, y, L) in waypoints:
            if prev is not None:
                px, py, pL = prev
                if pL != L:
                    if abs(px - x) > EPS or abs(py - y) > EPS:
                        raise Conflict("layer change must be stationary: %r -> %r"
                                       % (prev, (x, y, L)))
                    self.via(net, x, y, min(pL, L), max(pL, L))
                else:
                    if abs(py - y) < EPS and abs(px - x) > EPS:
                        self.h(net, y, px, x, L, w=w)
                    elif abs(px - x) < EPS and abs(py - y) > EPS:
                        self.v(net, x, py, y, L, w=w)
                    elif abs(px - x) < EPS and abs(py - y) < EPS:
                        pass
                    else:
                        raise Conflict("diagonal segment %r -> %r" % (prev, (x, y, L)))
            prev = (x, y, L)

    def net_length(self):
        L = defaultdict(float)
        for t in self.traces:
            L[t["net"]] += abs(t["x2"] - t["x1"]) + abs(t["y2"] - t["y1"])
        return L

    # -- emit --------------------------------------------------------------
    def board_dict(self):
        nets = []
        # Terminal ids are GLOBAL across the board (src/board.cpp:315 throws
        # "duplicate terminal id"), not per net.
        next_tid = 0
        for name in self.net_order:
            n = self.nets[name]
            entry = {"id": n["id"], "name": n["name"], "terminals": []}
            for k, v in n.items():
                if k in ("id", "name", "terminals"):
                    continue
                entry[k] = v
            for p in n["terminals"]:
                t = {
                    "id": next_tid,
                    "x_mm": round(p["x"], 6),
                    "y_mm": round(p["y"], 6),
                    "layer": p["layer"],
                    "pad_w_mm": round(p["w"], 6),
                    "pad_h_mm": round(p["h"], 6),
                    "shape": p["shape"],
                }
                next_tid += 1
                if p.get("rot"):
                    t["rotation_deg"] = p["rot"]
                if p.get("pin") is not None:
                    t["pin"] = p["pin"]
                entry["terminals"].append(t)
            nets.append(entry)

        d = {
            "schema": "copperline/board/1",
            "board": {"width_mm": self.width, "height_mm": self.height},
            "layers": [
                {"id": l["id"], "name": l["name"],
                 "preferred_horizontal": bool(l["preferred_horizontal"]),
                 "direction": l["direction"],
                 "cost_multiplier": l["cost_multiplier"],
                 "layer_type": l["layer_type"],
                 "copper_weight_oz": l["copper_weight_oz"],
                 "is_internal": bool(l["is_internal"]),
                 "dielectric_thickness_mm": l["dielectric_thickness_mm"],
                 "dielectric_er": l["dielectric_er"],
                 "impedance_model": l["impedance_model"]}
                for l in self.layers
            ],
            "defaults": {
                "trace_width_mm": self.trace_w,
                "clearance_mm": self.clearance,
                "via_outer_mm": self.via_outer,
                "via_hole_mm": self.via_hole,
                "default_current_a": 0.2,
                "copper_weight_oz": 1.0,
            },
            "nets": nets,
        }
        if self.keepouts:
            d["keepouts"] = [
                {"x1_mm": round(k["x1"], 6), "y1_mm": round(k["y1"], 6),
                 "x2_mm": round(k["x2"], 6), "y2_mm": round(k["y2"], 6),
                 "layer": k["layer"], "reason": k["reason"]}
                for k in self.keepouts
            ]
        if self.planes:
            d["planes"] = [
                {"id": i, "net": p["net"], "layer": p["layer"],
                 "x1_mm": round(p["x1"], 6), "y1_mm": round(p["y1"], 6),
                 "x2_mm": round(p["x2"], 6), "y2_mm": round(p["y2"], 6)}
                for i, p in enumerate(self.planes)
            ]
        return d

    def proof_dict(self):
        d = self.board_dict()
        d["traces"] = [
            {"net": t["net"], "layer": t["layer"],
             "x1_mm": round(t["x1"], 6), "y1_mm": round(t["y1"], 6),
             "x2_mm": round(t["x2"], 6), "y2_mm": round(t["y2"], 6),
             "width_mm": round(t["width_mm"], 6)}
            for t in self.traces
        ]
        d["vias"] = [
            {"net": v["net"], "x_mm": round(v["x"], 6), "y_mm": round(v["y"], 6),
             "top_layer": v["top_layer"], "bottom_layer": v["bottom_layer"],
             "outer_mm": round(v["outer_mm"], 6), "hole_mm": round(v["hole_mm"], 6)}
            for v in self.vias
        ]
        return d

    def solution_dict(self, board_file, board_sha):
        lens = self.net_length()
        paths = defaultdict(lambda: {"traces": [], "vias": []})
        for t in self.traces:
            paths[t["net"]]["traces"].append(
                {"layer": t["layer"],
                 "x1_mm": round(t["x1"], 6), "y1_mm": round(t["y1"], 6),
                 "x2_mm": round(t["x2"], 6), "y2_mm": round(t["y2"], 6),
                 "width_mm": round(t["width_mm"], 6)})
        for v in self.vias:
            paths[v["net"]]["vias"].append(
                {"x_mm": round(v["x"], 6), "y_mm": round(v["y"], 6),
                 "top_layer": v["top_layer"], "bottom_layer": v["bottom_layer"],
                 "outer_mm": round(v["outer_mm"], 6),
                 "hole_mm": round(v["hole_mm"], 6)})
        nets = []
        for name in self.net_order:
            if name not in paths:
                continue
            p = paths[name]
            nets.append({
                "net": name,
                "length_mm": round(lens[name], 4),
                "traces": p["traces"],
                "vias": p["vias"],
            })
        lens_sorted = sorted(lens.values())
        return {
            "schema": "copperline/torture-solution/1",
            "board": os.path.basename(board_file),
            "board_sha256": board_sha,
            "generator": "bench/gen/torture_lib.py",
            "units": "mm",
            "clearance_mm": self.clearance,
            "trace_width_mm": self.trace_w,
            "via_outer_mm": self.via_outer,
            "via_hole_mm": self.via_hole,
            "note": (
                "Hidden solution: a complete, pairwise-disjoint Manhattan routing "
                "of every net. It is the routability certificate for this board. "
                "It is NOT part of the challenge board; replay it with "
                "`router verify proof/<board>` where the proof board is the "
                "challenge board plus these traces and vias."
            ),
            "stats": {
                "nets": len(nets),
                "traces": len(self.traces),
                "vias": len(self.vias),
                "total_length_mm": round(sum(lens.values()), 3),
                "longest_net_mm": round(max(lens.values()), 4) if lens else 0.0,
                "median_net_mm": round(lens_sorted[len(lens_sorted) // 2], 4) if lens else 0.0,
            },
            "nets": nets,
        }


# ---------------------------------------------------------------------------
# obstacle filling
# ---------------------------------------------------------------------------


def fill_obstacles(board, cover=0.55, cell=0.25, min_size=0.9, max_size=5.0,
                   gap_to_copper=None, obstacles_gap=0.45, layers=None,
                   rng=None, keep_free_quads=(), passes=None):
    """Tile free space with keepout rectangles ("congestion" obstacles).

    Constructive, not rejection-sampling: a multi-resolution lattice pass
    places a tile only after an O(1) integral-image test that the WHOLE tile
    is at least ``gap_to_copper`` away from existing copper, and tiles are
    anchored on a lattice whose stride is ``size + obstacles_gap`` so tiles
    never touch each other.  An obstacle therefore cannot come closer than
    ``gap_to_copper`` (> clearance) to any hidden-solution copper, which is
    what makes it legitimate rather than a solution-killer.

    ``keep_free_quads`` are regions left empty (used to preserve access
    corridors that the hardness knobs depend on).
    """
    import numpy as _np

    gap_to_copper = board.clearance + 0.02 if gap_to_copper is None else gap_to_copper
    rng = rng or board.rng
    layers = layers if layers is not None else [l["id"] for l in board.layers]

    nx = int(math.ceil(board.width / cell))
    ny = int(math.ceil(board.height / cell))
    if nx < 4 or ny < 4:
        return 0
    if passes is None:
        passes = [
            (max_size, obstacles_gap),
            (max(min_size, max_size * 0.55), obstacles_gap),
            (min_size, max(min_size * 0.9, obstacles_gap * 0.8)),
        ]

    placed = 0
    for L in layers:
        blocked = _np.zeros((ny, nx), dtype=bool)

        def _mark(rect, pad):
            r = rinflate(rect, pad)
            i0 = max(0, int(math.floor(r[0] / cell)))
            i1 = min(nx, int(math.ceil(r[2] / cell)))
            j0 = max(0, int(math.floor(r[1] / cell)))
            j1 = min(ny, int(math.ceil(r[3] / cell)))
            if i0 < i1 and j0 < j1:
                blocked[j0:j1, i0:i1] = True

        for (net, lls, rect, kind, _o) in board._items:
            if L not in lls:
                continue
            if kind == "keepout":
                _mark(rect, board.clearance)
            else:
                _mark(rect, gap_to_copper)

        # board edge band is not usable for obstacles either
        e = board.edge + board.clearance
        if e > 0:
            k = int(math.floor(e / cell))
            blocked[:k, :] = True
            blocked[ny - k:, :] = True
            blocked[:, :k] = True
            blocked[:, nx - k:] = True
        for (qx1, qy1, qx2, qy2) in keep_free_quads:
            _mark((qx1, qy1, qx2, qy2), -board.edge)   # grow the protected area

        free_cells = int((~blocked).sum())
        if free_cells == 0:
            continue
        target = int(free_cells * cover)
        got = 0

        # integral image of blocked, rebuilt once per pass
        for (size, gap) in passes:
            if got >= target:
                break
            size = max(cell * 2, size)
            gap = max(cell, gap)
            S = _np.zeros((ny + 1, nx + 1), dtype=_np.int32)
            S[1:, 1:] = _np.cumsum(_np.cumsum(blocked.astype(_np.int32), 0), 1)

            def _is_free(x0, y0, x1, y1):
                return (S[y1, x1] - S[y0, x1] - S[y1, x0] + S[y0, x0]) == 0

            stride = size + gap
            y = 0.0
            while y + size <= board.height and got < target:
                h = min(size, board.height - y)
                h = max(cell * 2, h * rng.uniform(0.75, 1.0))
                x = 0.0
                while x + size <= board.width and got < target:
                    w = max(cell * 3, stride - gap - cell) if rng.random() < 0.5 else size
                    w = min(w, stride - gap)
                    w = max(w, cell * 3)
                    w *= rng.uniform(0.8, 1.0)
                    x0 = int(round(x / cell))
                    y0 = int(round(y / cell))
                    x1 = min(nx, int(round((x + w) / cell)))
                    y1 = min(ny, int(round((y + h) / cell)))
                    if x1 - x0 >= 2 and y1 - y0 >= 2 and _is_free(x0, y0, x1, y1):
                        blocked[y0:y1, x0:x1] = True
                        board.keepouts.append(
                            dict(x1=x0 * cell, y1=y0 * cell,
                                 x2=x1 * cell, y2=y1 * cell,
                                 layer=L, reason="congestion"))
                        placed += 1
                        got += (x1 - x0) * (y1 - y0)
                    x += stride
                y += stride
    return placed


# ---------------------------------------------------------------------------
# independent artifact checker
# ---------------------------------------------------------------------------


def _pad_rect(p):
    w = p.get("pad_w_mm", 0.5)
    h = p.get("pad_h_mm", 0.5)
    return rnorm(p["x_mm"] - w / 2.0, p["y_mm"] - h / 2.0,
                 p["x_mm"] + w / 2.0, p["y_mm"] + h / 2.0)


def _seg_rect(t):
    w = t.get("width_mm", 0.2)
    x1, y1, x2, y2 = t["x1_mm"], t["y1_mm"], t["x2_mm"], t["y2_mm"]
    return rnorm(min(x1, x2) - w / 2.0, min(y1, y2) - w / 2.0,
                 max(x1, x2) + w / 2.0, max(y1, y2) + w / 2.0)


def check_artifacts(board_path, solution_path, verbose=True):
    """Re-derive every claim from the emitted artifacts (independent path)."""
    with open(board_path) as f:
        bd = json.load(f)
    with open(solution_path) as f:
        sol = json.load(f)

    W = bd["board"]["width_mm"]
    H = bd["board"]["height_mm"]
    layers = {l["id"] for l in bd["layers"]}
    clear = bd.get("defaults", {}).get("clearance_mm", 0.15)
    nlayers = len(layers)

    nets = {}
    problems = []
    pads = []
    for n in bd["nets"]:
        nets[n["name"]] = n
        for t in n.get("terminals", []):
            pads.append((n["name"], t))
            if t["layer"] not in layers:
                problems.append("pad layer %r not in board layers" % t["layer"])

    # copper items per layer: (net, layer, rect, label)
    copper = defaultdict(list)
    for name, t in pads:
        copper[t["layer"]].append((name, _pad_rect(t), "pad"))
    for p in bd.get("planes", []):
        r = rnorm(p["x1_mm"], p["y1_mm"], p["x2_mm"], p["y2_mm"])
        copper[p["layer"]].append((p["net"], r, "plane"))

    n_tr = 0
    for t in sol["nets"]:
        for s in t["traces"]:
            n_tr += 1
            if t["net"] not in nets:
                problems.append("trace on unknown net %r" % t["net"])
            if s["layer"] not in layers:
                problems.append("trace layer %r invalid" % s["layer"])
            r = _seg_rect(s)
            if not (r[0] >= -EPS and r[1] >= -EPS and r[2] <= W + EPS and r[3] <= H + EPS):
                problems.append("trace outside board: %r" % (r,))
            copper[s["layer"]].append((t["net"], r, "trace"))
    n_vi = 0
    for t in sol["nets"]:
        for v in t["vias"]:
            n_vi += 1
            o = v.get("outer_mm", 0.5)
            r = rnorm(v["x_mm"] - o / 2, v["y_mm"] - o / 2,
                      v["x_mm"] + o / 2, v["y_mm"] + o / 2)
            for L in range(min(v["top_layer"], v["bottom_layer"]),
                           max(v["top_layer"], v["bottom_layer"]) + 1):
                copper[L].append((t["net"], r, "via"))
            if not (r[0] >= -EPS and r[1] >= -EPS and r[2] <= W + EPS and r[3] <= H + EPS):
                problems.append("via outside board: %r" % (r,))

    # ---- clearance sweep (exact x-sweep: reports the TRUE min gap) --------
    def _sweep_gap(items, threshold, seed=8):
        """Exact minimum rect gap over all pairs, plus every violating pair.

        Sweep-and-prune over x, pruned by the running best gap, so the result
        is exact and the cost stays near-linear for sparse layouts.
        Returns (best_any, best_cross_net, pair, violations).
        """
        n = len(items)
        if n < 2:
            return None, None, None, []
        order = sorted(range(n), key=lambda i: items[i][1][0])
        best = float("inf")
        best_cross = float("inf")
        bp = None
        bcp = None
        for a in range(n):
            for b in range(a + 1, min(n, a + 1 + seed)):
                i, j = order[a], order[b]
                g = rgap(items[i][1], items[j][1])
                if g < best:
                    best, bp = g, (i, j)
                if items[i][0] != items[j][0] and g < best_cross:
                    best_cross, bcp = g, (i, j)
        active = []
        viol = []
        # Prune by the LARGER of the running best gap and the violation
        # threshold: pruning by `best` alone would silently drop pairs whose
        # x-gap sits between best and threshold, and those are exactly the
        # pairs that violate.
        reach = max(best, threshold)
        for idx in order:
            net, r, kind = items[idx]
            keep = []
            lim = r[0] - reach
            for j in active:
                rr = items[j][1]
                if rr[2] < lim:
                    continue
                keep.append(j)
                g = rgap(r, rr)
                onet = items[j][0]
                if g < best:
                    best, bp = g, (j, idx)
                    reach = max(best, threshold)
                if onet != net:
                    if g < best_cross:
                        best_cross, bcp = g, (j, idx)
                    if g < threshold - 1e-6:
                        viol.append((net, kind, onet, items[j][2], g, r, rr))
            active = keep
            active.append(idx)
        return best, best_cross, bcp, viol

    min_gap = [float("inf"), None, None, None]
    for L, items in copper.items():
        best, best_cross, bcp, viol = _sweep_gap(items, clear)
        if best_cross is not None and bcp is not None and best_cross < min_gap[0]:
            min_gap = [best_cross, items[bcp[0]][0], items[bcp[1]][0], L]
        for (net, kind, onet, okind, g, r, orect) in viol:
            problems.append(
                "clearance %.4f < %.4f on L%d between %s(%s) and %s(%s) near %r"
                % (g, clear, L, net, kind, onet, okind, rcenter(r)))

    # ---- keepout sweep (indexed, so it scales to thousands) --------------
    kidx = defaultdict(lambda: Index(cell=1.0))
    for L, items in copper.items():
        for i, (net, r, kind) in enumerate(items):
            kidx[L].insert(L, r, i, pad=1e-6)
    for k in bd.get("keepouts", []):
        kr = rnorm(k["x1_mm"], k["y1_mm"], k["x2_mm"], k["y2_mm"])
        kls = [k["layer"]] if k.get("layer", -1) >= 0 else list(layers)
        for L in kls:
            items = copper.get(L)
            if not items:
                continue
            for i in kidx[L].query(L, kr, pad=clear):
                net, r, kind = items[i]
                g = rgap(kr, r)
                if g < clear - 1e-6:
                    problems.append(
                        "solution %s %s intrudes into keepout on L%d (gap %.4f)"
                        % (net, kind, L, g))

    # ---- connectivity ----------------------------------------------------
    per_net = defaultdict(list)
    for L, items in copper.items():
        for (net, r, kind) in items:
            per_net[net].append((L, r, kind))
    # vias bridge layers: rebuild with via identity
    via_nodes = defaultdict(list)
    for t in sol["nets"]:
        for vi, v in enumerate(t["vias"]):
            o = v.get("outer_mm", 0.5)
            r = rnorm(v["x_mm"] - o / 2, v["y_mm"] - o / 2,
                      v["x_mm"] + o / 2, v["y_mm"] + o / 2)
            via_nodes[t["net"]].append((v, r))

    unconnected = []
    TOL = 1e-6
    for name, items in per_net.items():
        n = len(items)
        vlist = via_nodes.get(name, [])
        parent = list(range(n + len(vlist)))

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        def union(a, b):
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[ra] = rb

        # Index every node of this net (conductors on their own layer, vias
        # on every layer they span) and union exact overlaps within a layer.
        idx = defaultdict(lambda: Index(cell=1.0))
        nodes = []            # (layer, rect, node_id)
        for i, (li, ri, ki) in enumerate(items):
            idx[li].insert(li, ri, i, pad=TOL)
            nodes.append((li, ri, i))
        for vi, (v, vr) in enumerate(vlist):
            vid = n + vi
            span = range(min(v["top_layer"], v["bottom_layer"]),
                         max(v["top_layer"], v["bottom_layer"]) + 1)
            for L in span:
                idx[L].insert(L, vr, vid, pad=TOL)
                nodes.append((L, vr, vid))

        done = set()
        for (L, r, nid) in nodes:
            for other in idx[L].query(L, r, pad=TOL):
                if other == nid:
                    continue
                key = (min(nid, other), max(nid, other))
                if key in done:
                    continue
                done.add(key)
                # fetch the other node's rect
                if other < n:
                    orc = items[other][1]
                    ol = items[other][0]
                else:
                    orc = vlist[other - n][1]
                    ol = L
                if ol != L:
                    continue
                if rgap(r, orc) <= TOL:
                    union(nid, other)

        roots = {find(i) for i in range(n + len(vlist))}
        pad_idx = [i for i, it in enumerate(items) if it[2] == "pad"]
        if len(pad_idx) >= 2:
            rs = {find(i) for i in pad_idx}
            if len(rs) != 1:
                unconnected.append("%s: pads split into %d islands" % (name, len(rs)))
        if len(roots) > 1:
            ref = find(pad_idx[0]) if pad_idx else find(0)
            stray = sum(1 for i in range(n + len(vlist)) if find(i) != ref)
            if stray:
                unconnected.append("%s: %d dangling items" % (name, stray))

    ok = not problems and not unconnected
    summary = {
        "ok": ok,
        "board": os.path.basename(board_path),
        "nets": len(nets),
        "terminals": len(pads),
        "traces": n_tr,
        "vias": n_vi,
        "keepouts": len(bd.get("keepouts", [])),
        "planes": len(bd.get("planes", [])),
        "clearance_required_mm": clear,
        "min_inter_net_gap_mm": round(min_gap[0], 6) if min_gap[1] else None,
        "min_gap_pair": (min_gap[1], min_gap[2], min_gap[3]),
        "problems": problems[:40],
        "unconnected": unconnected[:20],
        "problem_count": len(problems),
        "unconnected_count": len(unconnected),
    }
    if verbose:
        print(json.dumps({k: summary[k] for k in
                          ("ok", "board", "nets", "terminals", "traces", "vias",
                           "keepouts", "planes", "min_inter_net_gap_mm",
                           "problem_count", "unconnected_count")}, indent=1))
    return summary


def write_json(path, obj):
    d = os.path.dirname(os.path.abspath(path))
    os.makedirs(d, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(obj, f, indent=1, sort_keys=False)
        f.write("\n")


def sha256_of(path):
    import hashlib

    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()