#!/usr/bin/env python3
"""Function-level semantic diff of two `xc16-objdump -d` listings.
Operands that are addresses/literals (0x...) and <symbol> annotations are
masked, so a function that only moved (relocation) compares equal.
Usage: disdiff.py A.dis B.dis"""
import re, sys
def funcs(path):
    out, cur = {}, None
    for line in open(path, errors='replace'):
        m = re.match(r'^[0-9a-f]+ <(_[^>]+|__[^>]+)>:', line)
        if m:
            cur = m.group(1); out.setdefault(cur, []); continue
        m = re.match(r'^\s+[0-9a-f]+:\t[0-9a-f ]+\t(.*)$', line)
        if m and cur:
            ins = re.sub(r'0x[0-9a-f]+', 'X', m.group(1))
            ins = re.sub(r'<[^>]*>', '', ins).strip()
            out[cur].append(ins)
    return out
A, B = funcs(sys.argv[1]), funcs(sys.argv[2])
changed = [f for f in A if f in B and A[f] != B[f]]
added = [f for f in B if f not in A]
removed = [f for f in A if f not in B]
same = [f for f in A if f in B and A[f] == B[f]]
print(f'functions: A={len(A)} B={len(B)} identical(after masking)={len(same)}')
print('changed :', ', '.join(f'{f}({len(A[f])}->{len(B[f])})' for f in changed))
print('added   :', ', '.join(f'{f}({len(B[f])})' for f in added))
print('removed :', ', '.join(removed))
