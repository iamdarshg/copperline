"""Census the copper zones of a .kicad_pcb: filled_polygon blocks per layer,
vertex counts, and how the importer's last-wins + vertex-cap rules would treat
each one. Read-only; pure text parse (no pcbnew, no router)."""
import re
import sys
from collections import defaultdict

path = sys.argv[1] if len(sys.argv) > 1 else \
    r'D:\CodeProjects\drone-arm\hardware\main\rev_b\main_rev_b.kicad_pcb'
CAP = 16384

text = open(path, encoding='utf-8', errors='ignore').read()

# Split the file into (zone ...) top-level blocks by paren depth.
def top_blocks(src, name):
    out = []
    i = 0
    needle = '(' + name
    while True:
        j = src.find(needle, i)
        if j < 0:
            break
        depth = 0
        k = j
        while k < len(src):
            if src[k] == '(':
                depth += 1
            elif src[k] == ')':
                depth -= 1
                if depth == 0:
                    k += 1
                    break
            k += 1
        out.append(src[j:k])
        i = k
    return out

zones = top_blocks(text, 'zone')
print(f'zones: {len(zones)}')

# For each zone: net name, layers, and per-filled_polygon vertex counts.
rows = []
for zi, z in enumerate(zones):
    if '(keepout' in z and '(filled_polygon' not in z:
        continue
    mnet = re.search(r'\(net_name "([^"]*)"\)', z)
    net = mnet.group(1) if mnet else '<noname>'
    layers = re.findall(r'\(layer "([^"]+)"\)', z)
    fills = top_blocks(z, 'filled_polygon')
    per_layer = defaultdict(list)
    for fp in fills:
        fl = re.search(r'\(layer "([^"]+)"\)', fp)
        if not fl:
            continue
        per_layer[fl.group(1)].append(len(re.findall(r'\(xy ', fp)))
    for lay, counts in per_layer.items():
        rows.append((zi, net, lay, counts))

print('\n%-4s %-16s %-8s %6s %8s %8s  %s' %
      ('zone', 'net', 'layer', 'blocks', 'maxv', 'sumv', 'importer fate'))
bad = 0
for zi, net, lay, counts in rows:
    mx = max(counts)
    fate = []
    # last-wins: only the last block per (zone, layer) survives
    if len(counts) > 1:
        fate.append(f'LAST-WINS keeps {counts[-1]} of {mx} verts')
        bad += 1
    # vertex cap: that surviving block must be <= CAP
    surv = counts[-1]
    if surv > CAP:
        fate.append('DROPPED >cap')
        bad += 1
    elif len(counts) == 1 and mx > CAP:
        fate.append('DROPPED >cap')
        bad += 1
    print('%-4d %-16s %-8s %6d %8d %8d  %s' %
          (zi, net, lay, len(counts), mx, sum(counts),
           '; '.join(fate) if fate else 'ok'))

print(f'\nrows with a defect: {bad} of {len(rows)}')