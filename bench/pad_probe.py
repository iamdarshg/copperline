import sys, json
import pcbnew

board = pcbnew.LoadBoard(sys.argv[1])
out = []
for fp in board.GetFootprints():
    if fp.GetReference() not in ("J2", "J1"):
        continue
    frot = fp.GetOrientationDegrees()
    for p in fp.Pads():
        pos = p.GetPosition()
        sz = p.GetSize()
        out.append({
            "ref": fp.GetReference(),
            "pad": p.GetNumber(),
            "fp_rot_deg": round(frot, 3),
            "pad_rot_deg": round(p.GetOrientationDegrees(), 3),
            "pos_mm": [round(pcbnew.ToMM(pos.x), 4), round(pcbnew.ToMM(pos.y), 4)],
            "size_mm": [round(pcbnew.ToMM(sz.x), 4), round(pcbnew.ToMM(sz.y), 4)],
        })
print("JSON " + json.dumps(out))