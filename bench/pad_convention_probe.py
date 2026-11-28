"""Derive the pad-orientation convention empirically from pcbnew's own geometry.

`Terminal::pad_rect()` turns (pad_w, pad_h, rotation_deg) into an axis-aligned
box, and `pad_gap_nm()` uses rotation_deg to orient the shape core. Both only
produce correct clearance results if rotation_deg orients the pad's long axis
correctly in the same absolute frame the terminal positions live in.

So: take pcbnew's own bounding box for a rotated pad, then check which candidate
rotation convention reproduces it. Candidates:
  A  rot =  file_angle                 (absolute, as pcbnew reports it)
  B  rot = -(file_angle)               (absolute, negated into a Y-up frame)
  C  rot = -(fp_rot + file_angle)      (what the importer does today)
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
  (gr_line (start 0 0) (end 90 0) (layer "Edge.Cuts") (width 0.05))
  (gr_line (start 90 0) (end 90 60) (layer "Edge.Cuts") (width 0.05))
  (gr_line (start 90 60) (end 0 60) (layer "Edge.Cuts") (width 0.05))
  (gr_line (start 0 60) (end 0 0) (layer "Edge.Cuts") (width 0.05))

  (footprint "T:C1" (layer "F.Cu") (at 15 10 90)
    (property "Reference" "Q1" (at 0 0 0))
    (pad "1" smd rect (at 0 0 90) (size 4 1) (layers "F.Cu") (net 1 "A"))
  )
  (footprint "T:C2" (layer "F.Cu") (at 45 10 90)
    (property "Reference" "Q2" (at 0 0 0))
    (pad "1" smd rect (at 0 0 0) (size 4 1) (layers "F.Cu") (net 1 "A"))
  )
  (footprint "T:C3" (layer "F.Cu") (at 75 10 0)
    (property "Reference" "Q3" (at 0 0 0))
    (pad "1" smd rect (at 0 0 45) (size 4 1) (layers "F.Cu") (net 1 "A"))
  )
  (footprint "T:C4" (layer "F.Cu") (at 15 40 180)
    (property "Reference" "Q4" (at 0 0 0))
    (pad "1" smd rect (at 0 0 45) (size 4 1) (layers "F.Cu") (net 1 "A"))
  )
)
"""

open("bench/_convention.kicad_pcb", "w", encoding="utf-8").write(PCB)
b = pcbnew.LoadBoard("bench/_convention.kicad_pcb")

rows = []
for fp in b.GetFootprints():
    for p in fp.Pads():
        bb = p.GetBoundingBox()
        w = pcbnew.ToMM(p.GetSize().x)
        h = pcbnew.ToMM(p.GetSize().y)
        bb_w = pcbnew.ToMM(bb.GetWidth())
        bb_h = pcbnew.ToMM(bb.GetHeight())
        rows.append({
            "ref": fp.GetReference(),
            "fp_rot": fp.GetOrientationDegrees(),
            "pad_abs": p.GetOrientationDegrees(),
            "size": [round(w, 4), round(h, 4)],
            "kicad_bbox": [round(bb_w, 4), round(bb_h, 4)],
        })

# Reproduce pad_rect()'s AABB for each candidate convention.
def aabb(w, h, rot_deg):
    th = math.radians(rot_deg)
    c, s = abs(math.cos(th)), abs(math.sin(th))
    return [round(w * c + h * s, 4), round(w * s + h * c, 4)]

for r in rows:
    w, h = r["size"]
    r["cand_A_file"] = aabb(w, h, r["pad_abs"])
    r["cand_B_neg_file"] = aabb(w, h, -r["pad_abs"])
    r["cand_C_importer"] = aabb(w, h, -(r["fp_rot"] + r["pad_abs"]))
    # pad_rect takes |cos|,|sin| so a sign flip cannot change the box; the
    # discriminating comparison is therefore the magnitude of the angle.
    r["match"] = {
        "A": r["cand_A_file"] == r["kicad_bbox"],
        "B": abs(r["cand_B_neg_file"][0] - r["kicad_bbox"][0]) < 0.01
             and abs(r["cand_B_neg_file"][1] - r["kicad_bbox"][1]) < 0.01,
        "C": abs(r["cand_C_importer"][0] - r["kicad_bbox"][0]) < 0.01
             and abs(r["cand_C_importer"][1] - r["kicad_bbox"][1]) < 0.01,
    }

print("JSON " + json.dumps(rows, indent=1))