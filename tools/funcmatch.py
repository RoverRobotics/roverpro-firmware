#!/usr/bin/env python3
"""For every function in image B (symbols from B's ELF nm), look for an
identical body in image A.  Two levels: exact 24-bit words, and 'shape'
(opcode byte only -> tolerant to relocated addresses/literals).
Usage: funcmatch.py A.hex B.hex B.nm"""
import sys
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from hexdiff import load, words

A, B = words(load(sys.argv[1])), words(load(sys.argv[2]))
fn = []
for l in open(sys.argv[3]):
    p = l.split()
    if len(p) >= 3 and p[-2] in 'TtW' and not p[-1].startswith('.') and p[-1] != 'L0':
        fn.append((int(p[0], 16), p[-1]))
fn = sorted(set(fn))
bk = sorted(B)
endB = {}
starts = sorted(set(a for a, _ in fn))
def body(W, a, end):
    out = []
    while a < end and a in W:
        out.append(W[a]); a += 2
    return out
ka = sorted(A); sa = [A[k] for k in ka]; oa = [w >> 16 for w in sa]
idx_exact = {}; idx_shape = {}
K = 6
for i in range(len(sa) - K):
    idx_exact.setdefault(tuple(sa[i:i+K]), []).append(i)
    idx_shape.setdefault(tuple(oa[i:i+K]), []).append(i)
res = {'exact': 0, 'shape': 0, 'missing': 0}
missing = []
shape_only = []
for j, (a, name) in enumerate(fn):
    nxt = next((s for s in starts if s > a), a + 0x400)
    b = body(B, a, nxt)
    if len(b) < K or a < 0x2000 or a >= 0x2A000:
        continue
    ob = [w >> 16 for w in b]
    found = None
    for i in idx_exact.get(tuple(b[:K]), []):
        if sa[i:i+len(b)] == b: found = 'exact'; break
    if not found:
        for i in idx_shape.get(tuple(ob[:K]), []):
            if oa[i:i+len(b)] == ob: found = 'shape'; break
    if not found:
        found = 'missing'; missing.append((a, name, len(b)))
    elif found == 'shape':
        shape_only.append((a, name, len(b)))
    res[found] += 1
print(res)
print('functions whose body (opcode shape) is NOT found in A:')
for a, n, l in missing: print(f'  {a:05X} {l:4d}w {n}')
print('functions found only by shape (relocated operands):', len(shape_only))
