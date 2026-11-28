import sys, json, re
import pcbnew

board = pcbnew.LoadBoard(sys.argv[1])

# Ground truth from pcbnew: absolute pad orientation + size.
truth = {}
for fp in board.GetFootprints():
    for p in fp.Pads():
        truth[(fp.GetReference(), p.GetNumber(), tuple(p.GetPosition()))] = (
            round(p.GetOrientationDegrees(), 3),
            round(pcbnew.ToMM(p.GetSize().x), 4),
            round(pcbnew.ToMM(p.GetSize().y), 4),
        )

# File-side view: footprint angle and pad angle as written.
src = open(sys.argv[1], encoding="utf-8").read()
rows = []
fp_re = re.compile(r'\(footprint "([^"]*)"')
at_re = re.compile(r'\(at\s+(-?[\d.]+)\s+(-?[\d.]+)(?:\s+(-?[\d.]+))?\)')
pad_re = re.compile(r'\(pad "([^"]*)"')

for m in fp_re.finditer(src):
    ref = None
    # Reference lives in a (property "Reference" "X") or fp_text just below.
    seg = src[m.end():m.end() + 4000]
    rm = re.search(r'\(property "Reference" "([^"]*)"', seg)
    if rm:
        ref = rm.group(1)
    fa = at_re.search(seg[:200])
    if not fa:
        continue
    frot = float(fa.group(3) or 0)
    for pm in pad_re.finditer(seg):
        pnum = pm.group(1)
        pa = at_re.search(seg[pm.end():pm.end() + 200])
        if not pa:
            continue
        prot = float(pa.group(3) or 0)
        rows.append({"ref": ref, "pad": pnum, "frot": frot, "prot": prot})

# Keys where the file has both a nonzero footprint rotation and a nonzero pad
# rotation tell us whether the file pad angle is absolute or relative.
seen = set()
print("JSON " + json.dumps([r for r in rows
                            if r["frot"] and r["prot"]
                            and not (r["ref"], r["pad"], r["prot"]) in seen])[:4000])