"""Authoritative probe of KiCad pad angle semantics on a synthetic board.

Question: on a `(pad ... (at DX DY ANGLE))` line inside a footprint rotated by
FROT, is ANGLE the pad's absolute orientation or one relative to the footprint?

Two pads share the same file angle but sit in footprints with different
rotations. If ANGLE is absolute, both pads report the same absolute orientation
in pcbnew; if relative, they differ by FROT.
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
  (gr_line (start 0 0) (end 60 0) (layer "Edge.Cuts") (width 0.05))
  (gr_line (start 60 0) (end 60 60) (layer "Edge.Cuts") (width 0.05))
  (gr_line (start 60 60) (end 0 60) (layer "Edge.Cuts") (width 0.05))
  (gr_line (start 0 60) (end 0 0) (layer "Edge.Cuts") (width 0.05))
  (footprint "Test:R0" (layer "F.Cu") (at 10 10 0)
    (property "Reference" "U0" (at 0 0 0))
    (pad "1" smd rect (at 2 0 90) (size 2 1) (layers "F.Cu") (net 1 "A"))
  )
  (footprint "Test:R90" (layer "F.Cu") (at 30 10 90)
    (property "Reference" "U90" (at 0 0 0))
    (pad "1" smd rect (at 2 0 90) (size 2 1) (layers "F.Cu") (net 1 "A"))
  )
  (footprint "Test:R180" (layer "F.Cu") (at 50 10 180)
    (property "Reference" "U180" (at 0 0 0))
    (pad "1" smd rect (at 2 0 90) (size 2 1) (layers "F.Cu") (net 1 "A"))
  )
  (footprint "Test:R90NOANG" (layer "F.Cu") (at 10 40 90)
    (property "Reference" "U90N" (at 0 0 0))
    (pad "1" smd rect (at 2 0) (size 2 1) (layers "F.Cu") (net 1 "A"))
  )
)
"""

open("bench/_synthetic_pad_angle.kicad_pcb", "w", encoding="utf-8").write(PCB)
b = pcbnew.LoadBoard("bench/_synthetic_pad_angle.kicad_pcb")
out = []
for fp in b.GetFootprints():
    for p in fp.Pads():
        out.append({
            "ref": fp.GetReference(),
            "fp_rot": round(fp.GetOrientationDegrees(), 3),
            "pad_abs_rot": round(p.GetOrientationDegrees(), 3),
            "pos_mm": [round(pcbnew.ToMM(p.GetPosition().x), 4),
                       round(pcbnew.ToMM(p.GetPosition().y), 4)],
        })
print("JSON " + json.dumps(out, indent=1))