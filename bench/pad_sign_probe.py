"""Determine the SIGN of the pad rotation, not just its magnitude.

pad_rect() uses |cos|,|sin| so both signs give the same box, but pad_gap_nm()
builds corner points with a signed angle. Pick the sign by comparing the actual
absolute bbox corner coordinates against pcbnew's, for a pad at a non-orthogonal
angle where the two signs differ.

Note: KiCad's Y axis points down, so a KiCad "+angle" is a clockwise screen
rotation. The geometry code consumes file coordinates directly, so the sign that
reproduces pcbnew's absolute corners in the same Y-down coordinate system is the
one the importer must store.
"""
import json
import math
import pcbnew

PCB = """(kicad_pcb (version 20241229) (generator pcbnew)
  (general)
  (paper "A4")
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (setup)
  (net 0 "")
  (net 1 "A")
  (gr_line (start 0 0) (end 60 0) (layer "Edge.Cuts") (width 0.05))
  (gr_line (start 60 0) (end 60 60) (layer "Edge.Cuts") (width 0.05))
  (gr_line (start 60 60) (end 0 60) (layer "Edge.Cuts") (width 0.05))
  (gr_line (start 0 60) (end 0 0) (layer "Edge.Cuts") (width 0.05))
  (footprint "T:A" (layer "F.Cu") (at 20 20 0)
    (property "Reference" "P30" (at 0 0 0))
    (pad "1" smd rect (at 0 0 30) (size 4 1) (layers "F.Cu") (net 1 "A"))
  )
  (footprint "T:B" (layer "F.Cu") (at 45 45 180)
    (property "Reference" "P30R180" (at 0 0 0))
    (pad "1" smd rect (at 0 0 30) (size 4 1) (layers "F.Cu") (net 1 "A"))
  )
)
"""

open("bench/_sign.kicad_pcb", "w", encoding="utf-8").write(PCB)
b = pcbnew.LoadBoard("bench/_sign.kicad_pcb")

rows = []
for fp in b.GetFootprints():
    for p in fp.Pads():
        pos = p.GetPosition()
        bb = p.GetBoundingBox()
        cx = pcbnew.ToMM(pos.x)
        cy = pcbnew.ToMM(pos.y)
        w = pcbnew.ToMM(p.GetSize().x)
        h = pcbnew.ToMM(p.GetSize().y)
        # pcbnew bbox in the same Y-down frame.
        kminx = pcbnew.ToMM(bb.GetLeft())
        kmaxx = pcbnew.ToMM(bb.GetRight())
        kminy = pcbnew.ToMM(bb.GetTop())
        kmaxy = pcbnew.ToMM(bb.GetBottom())

        def corners(rot_deg):
            th = math.radians(rot_deg)
            c, s = math.cos(th), math.sin(th)
            pts = []
            for dx, dy in ((w / 2, h / 2), (-w / 2, h / 2),
                           (-w / 2, -h / 2), (w / 2, -h / 2)):
                # Same formula as pad_geometry.h core_points()/pad_rect().
                pts.append((cx + dx * c - dy * s, cy + dx * s + dy * c))
            xs = [q[0] for q in pts]
            ys = [q[1] for q in pts]
            return round(min(xs), 3), round(max(xs), 3), round(min(ys), 3), round(max(ys), 3)

        rows.append({
            "ref": fp.GetReference(),
            "fp_rot": fp.GetOrientationDegrees(),
            "pad_abs": p.GetOrientationDegrees(),
            "pos": [round(cx, 3), round(cy, 3)],
            "kicad_bbox_abs": [round(kminx, 3), round(kmaxx, 3),
                               round(kminy, 3), round(kmaxy, 3)],
            "corners_plus": list(corners(p.GetOrientationDegrees())),
            "corners_minus": list(corners(-p.GetOrientationDegrees())),
        })

for r in rows:
    k = r["kicad_bbox_abs"]
    r["plus_matches"] = all(abs(a - b) < 0.02 for a, b in zip(r["corners_plus"], k))
    r["minus_matches"] = all(abs(a - b) < 0.02 for a, b in zip(r["corners_minus"], k))

print("JSON " + json.dumps(rows, indent=1))