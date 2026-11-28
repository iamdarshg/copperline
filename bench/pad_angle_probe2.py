"""Pad-angle-absent rule: in the file a pad may be written `(at x y)` with no
angle, in which case KiCad inherits the footprint orientation. Confirm that
against pcbnew and report how the current importer's `-(frot + p.rot)` differs
from the truth for every pad class we see on real boards."""
import sys, json, re
import pcbnew

board = pcbnew.LoadBoard(sys.argv[1])
src = open(sys.argv[1], encoding="utf-8").read()


def split_blocks(text, head_re):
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
        yield text[i:j + 1]


out_re = re.compile(r'\(footprint\s+"')
pad_re = re.compile(r'\(pad\s+"([^"]*)"')
at_re = re.compile(r'\(at\s+(-?[\d.]+)\s+(-?[\d.]+)(?:\s+(-?[\d.]+))?\)')
ref_re = re.compile(r'\(property\s+"Reference"\s+"([^"]*)"')

file_pads = []
for block in split_blocks(src, out_re):
    rm = ref_re.search(block)
    ref = rm.group(1) if rm else None
    fa = at_re.search(block)
    frot = float(fa.group(3) or 0) if fa else 0.0
    for pblock in split_blocks(block, pad_re):
        pnum = pad_re.search(pblock).group(1)
        pa = at_re.search(pblock)
        if not pa:
            continue
        has_angle = pa.group(3) is not None
        file_pads.append((ref, pnum, frot,
                          float(pa.group(3) or 0), has_angle))

kicad_pads = []
for fp in board.GetFootprints():
    for p in fp.Pads():
        kicad_pads.append((fp.GetReference(), p.GetNumber(),
                           round(p.GetOrientationDegrees(), 3)))

stats = {"with_angle": 0, "no_angle": 0,
         "no_angle_abs_equals_frot": 0,
         "with_angle_abs_equals_file": 0,
         "importer_wrong": 0}
examples = []
for (fref, fnum, frot, prot, has_angle), (kref, knum, krot) in zip(file_pads, kicad_pads):
    if fref != kref or fnum != knum:
        continue
    if has_angle:
        stats["with_angle"] += 1
        if abs(krot - prot) < 0.01:
            stats["with_angle_abs_equals_file"] += 1
    else:
        stats["no_angle"] += 1
        if abs((krot - frot) % 360) < 0.01 or abs(krot - frot) < 0.01:
            stats["no_angle_abs_equals_frot"] += 1
    # What the importer currently computes (negated, as geometry uses Y-down).
    importer_abs = (frot + (prot if has_angle else 0.0)) % 360
    if abs(((importer_abs - krot + 180) % 360) - 180) > 0.01:
        stats["importer_wrong"] += 1
        if len(examples) < 8:
            examples.append({"ref": fref, "pad": fnum, "frot": frot,
                             "file_angle": prot, "has_angle": has_angle,
                             "kicad_abs": krot, "importer_abs": importer_abs})

print("JSON " + json.dumps({"stats": stats, "examples": examples}, indent=1))