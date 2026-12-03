#!/usr/bin/env python3
"""Align two PIC24 hex images word-by-word (difflib) and attribute each
non-equal block to the function symbol (from `xc16-nm -n` of image B's ELF)."""
import sys, difflib, bisect
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from hexdiff import load, words

def syms(nmfile):
    out = []
    for l in open(nmfile):
        p = l.split()
        if len(p) >= 3 and p[-2] in 'tTwW':
            out.append((int(p[0], 16), p[-1]))
    out.sort()
    return out

def sym_at(ss, a):
    i = bisect.bisect_right([s[0] for s in ss], a) - 1
    return ss[i][1] if i >= 0 else '?'

A, B = words(load(sys.argv[1])), words(load(sys.argv[2]))
ss = syms(sys.argv[3])
lo, hi = int(sys.argv[4], 16), int(sys.argv[5], 16)
ka = sorted(k for k in A if lo <= k <= hi); kb = sorted(k for k in B if lo <= k <= hi)
sa = [A[k] for k in ka]; sb = [B[k] for k in kb]
# mask out absolute-address operands roughly: compare opcode byte only for alignment
oa = [w >> 16 for w in sa]; ob = [w >> 16 for w in sb]
sm = difflib.SequenceMatcher(None, oa, ob, autojunk=False)
from collections import Counter
c = Counter()
for tag, i1, i2, j1, j2 in sm.get_opcodes():
    if tag == 'equal':
        continue
    addr = kb[j1] if j1 < len(kb) else kb[-1]
    s = sym_at(ss, addr)
    c[s] += (j2 - j1) - (i2 - i1)
    print(f'{tag:8s} A[{ka[i1] if i1<len(ka) else 0:05X} +{i2-i1}] B[{addr:05X} +{j2-j1}]  {s}')
print('net word delta per function (B-A):')
for s, d in c.most_common():
    if d: print(f'  {d:+5d}  {s}')
