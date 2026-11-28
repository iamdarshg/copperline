"""Isolate the angle-omitted pad rule.

The first synthetic probe wrote `(at 2 0)` (no angle) inside a footprint
rotated 90 deg and pcbnew reported the pad's absolute orientation as 0 deg,
i.e. NOT inherited. Re-test with several shapes and rotations so the rule is
unambiguous, and also check what pcbnew does for a pad whose relative angle is
explicitly 0 within a rotated footprint.
"""
import json
import pcbnew

PCB = """(kicad_pcb (version 20241229) (generator pcbnew)
  (general)
  (paper "A4")
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (setup)
  (net 0 "")
  (net 1 "A")
  (gr_line (start 0 0) (end 80 0) (layer "Edge.Cuts") (width 0.05))
  (gr_line (start 80 0) (end 80 80) (layer "Edge.Cuts") (width 0.05))
  (gr_line (start 80 80) (end 0 80) (layer "Edge.Cuts") (width 0.05))
  (gr_line (start 0 80) (end 0 0) (layer "Edge.Cuts") (width 0.05))

  (footprint "T:NE0" (layer "F.Cu") (at 10 10 0)
    (property "Reference" "A0" (at 0 0 0))
    (pad "1" smd rect (at 2 0) (size 2 1) (layers "F.Cu") (net 1 "A"))
  )
  (footprint "T:NE90" (layer "F.Cu") (at 30 10 90)
    (property "Reference" "A90" (at 0 0 0))
    (pad "1" smd rect (at 2 0) (size 2 1) (layers "F.Cu") (net 1 "A"))
  )
  (footprint "T:EX0R90" (layer "F.Cu") (at 50 10 90)
    (property "Reference" "B90" (at 0 0 0))
    (pad "1" smd rect (at 2 0 0) (size 2 1) (layers "F.Cu") (net 1 "A"))
  )
  (footprint "T:EX90R90" (layer "F.Cu") (at 70 10 90)
    (property "Reference" "C90" (at 0 0 0))
    (pad "1" smd rect (at 2 0 90) (size 2 1) (layers "F.Cu") (net 1 "A"))
  )
  (footprint "T:EX270R90" (layer "F.Cu") (at 10 40 90)
    (property "Reference" "D90" (at 0 0 0))
    (pad "1" smd rect (at 2 0 270) (size 2 1) (layers "F.Cu") (net 1 "A"))
  )
)
"""

open("bench/_synthetic_pad_angle2.kicad_pcb", "w", encoding="utf-8").write(PCB)
b = pcbnew.LoadBoard("bench/_synthetic_pad_angle2.kicad_pcb")
out = []
for fp in b.GetFootprints():
    for p in fp.Pads():
        out.append({
            "ref": fp.GetReference(),
            "fp_rot": round(fp.GetOrientationDegrees(), 3),
            "pad_abs_rot": round(p.GetOrientationDegrees(), 3),
        })
print("JSON " + json.dumps(out, indent=0))