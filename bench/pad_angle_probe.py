"""Authoritative pad-angle semantics probe.

`src/kicad.cpp` computes `pad_rot = -(frot + p.rot)`, i.e. it treats the angle
written on a `(pad ... (at x y ANGLE))` line as relative to the footprint. This
probe checks that against pcbnew, which reports the pad's absolute orientation.

Pads are paired positionally: pcbnew iterates footprints and pads in file order,
and so does the file parser here.
"""
import sys, json, re
import pcbnew

board = pcbnew.LoadBoard(sys.argv[1])
src = open(sys.argv[1], encoding="utf-8").read()

# --- file side: per-footprint list of pad angles, in file order -------------
def split_blocks(text, head_re):
    """Yield (start_of_body, body) for each block opened by head_re, honouring
    paren depth so nested blocks do not bleed into each other."""
    for m in re.finditer(head_re, text):
        i = m.start()
        depth = 0
        j = i
        while j < len(text):
            c = text[j]
            if c == "(":
                depth += 1
            elif c == ")":
                depth -= 1
                if depth == 0:
                    break
            j += 1
        yield i, text[i:j + 1]

out_re = re.compile(r'\(footprint\s+"')
pad_re = re.compile(r'\(pad\s+"([^"]*)"')
at_re = re.compile(r'\(at\s+(-?[\d.]+)\s+(-?[\d.]+)(?:\s+(-?[\d.]+))?\)')
ref_re = re.compile(r'\(property\s+"Reference"\s+"([^"]*)"')

file_pads = []          # (ref, pad_number, file_angle)
for _, block in split_blocks(src, out_re):
    rm = ref_re.search(block)
    ref = rm.group(1) if rm else None
    fa = at_re.search(block)
    frot = float(fa.group(3) or 0) if fa else 0.0
    for _, pblock in split_blocks(block, pad_re):
        pnum = pad_re.search(pblock).group(1)
        pa = at_re.search(pblock)
        if not pa:
            continue
        file_pads.append((ref, pnum, frot, float(pa.group(3) or 0)))

# --- pcbnew side: absolute orientation, same iteration order ---------------
kicad_pads = []
for fp in board.GetFootprints():
    for p in fp.Pads():
        kicad_pads.append((fp.GetReference(), p.GetNumber(),
                           round(p.GetOrientationDegrees(), 3)))

if len(file_pads) != len(kicad_pads):
    print("JSON " + json.dumps({"error": "count mismatch",
                                "file": len(file_pads), "kicad": len(kicad_pads)}))
    sys.exit(0)

pairs = []
for (fref, fnum, frot, prot), (kref, knum, krot) in zip(file_pads, kicad_pads):
    if fref != kref or fnum != knum:
        continue
    pairs.append({"ref": fref, "pad": fnum, "frot": frot,
                  "file_angle": prot, "kicad_abs": krot})

abs_eq_file = sum(1 for p in pairs if abs(p["kicad_abs"] - p["file_angle"]) < 0.01)
abs_eq_sum = sum(1 for p in pairs
                 if abs((p["kicad_abs"] - (p["frot"] + p["file_angle"])) % 360) < 0.01)
print("JSON " + json.dumps({
    "pairs": len(pairs),
    "abs_equals_file_angle": abs_eq_file,
    "abs_equals_frot_plus_file_angle": abs_eq_sum,
    "nonzero_examples": [p for p in pairs
                         if p["frot"] and p["file_angle"]][:8],
}))