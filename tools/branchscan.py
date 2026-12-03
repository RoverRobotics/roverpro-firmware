#!/usr/bin/env python3
"""PC-relative branch range scan for a PIC24 (XC16, small code model) image.
usage: branchscan.py <objdump -d listing> <map file> [N]
RCALL/BRA: disp = target - (pc+2) must lie in [-65536, +65534] (16-bit signed word offset).
Prints the N tightest real branches (with the containing object from the map) and the
worst-case margin: a branch from the last code word of the image to the lowest routine
in the low library block (what a float/memcpy call would get if its module were linked last)."""
import re, sys
dis, mapf = sys.argv[1], sys.argv[2]
n = int(sys.argv[3]) if len(sys.argv) > 3 else 15
secs, dinit = [], []          # (start, end, object) input .text sections
for l in open(mapf):
    m = re.match(r'^ \.(text|isr)\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)\s+(\S+)', l)
    if m: s = int(m.group(2), 16); secs.append((s, s + int(m.group(3), 16), m.group(4).split('/')[-1]))
    m = re.match(r'^\.dinit\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)$', l.strip() and l.rstrip())
    if m: s = int(m.group(1), 16); dinit.append((s, s + int(m.group(2), 16)))
def obj(a):
    for s, e, o in secs:
        if s <= a < e: return o
    return None
syms = {}
rows = []
for line in open(dis, errors='replace'):
    m = re.match(r'^([0-9a-f]+) <(_[^.>][^>]*)>:', line)
    if m: syms[int(m.group(1), 16)] = m.group(2)
    m = re.match(r'^\s+([0-9a-f]+):\t[0-9a-f ]+\t(rcall|bra)\s+(?:[A-Z]+,\s*)?0x([0-9a-f]+)\s*<([^>]*)>', line)
    if m:
        pc = int(m.group(1), 16); tgt = int(m.group(3), 16)
        if obj(pc) is None: continue            # .dinit data decoded as code, etc.
        d = tgt - (pc + 2)
        margin = (65534 - d) // 2 if d >= 0 else (d + 65536) // 2
        rows.append((margin, m.group(2), pc, obj(pc), tgt, m.group(4)))
rows.sort()
print(f'{len(rows)} PC-relative branches in code; tightest {n}:')
for r in rows[:n]:
    print(f'  {r[0]:6d} words  {r[1]:5s} 0x{r[2]:05x} ({r[3]}) -> 0x{r[4]:05x} {r[5]}')
top = max(e for s, e, o in secs)
low = sorted({r[4]: r[5] for r in rows if r[4] < 0x5000 and r[2] >= 0x5000}.items())
print(f'top of code 0x{top:05x} ({obj(top-2)})')
for t, name in low[:1] + [x for x in low if x[1] in ('___subsf3', '___addsf3', '_memcpy')]:
    print(f'  worst case to {name} @0x{t:05x}: {(t + 0x10000 - top)//2} words')
