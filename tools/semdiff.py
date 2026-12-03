#!/usr/bin/env python3
"""Relocation-aware comparison of two PIC24 XC16 images (A = reference, B = new).
Every code/data address operand is rewritten as symbol+offset of its own image, so a function that only moved,
or that refers to variables that only moved, compares equal; a changed literal, opcode or target does not.
usage: semdiff.py A.dis A.nmS A.hex B.dis B.nmS B.hex   (objdump -d, nm -n -S, Intel hex)
Compares: every function body, initial values of every RAM variable (.dinit decoded), variable sizes,
.const bytes, interrupt vectors."""
import re, sys, bisect
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from hexdiff import load, words
from dinit import decode

class Img:
    def __init__(s, dis, nm, hexf):
        s.ins = {}
        for l in open(dis, errors='replace'):
            m = re.match(r'^\s+([0-9a-f]+):\t[0-9a-f ]+\t(.*)$', l)
            if m: s.ins[int(m.group(1), 16)] = m.group(2).strip()
        s.code, s.data = [], []
        for l in open(nm):
            p = l.split()
            if len(p) == 4 and p[2] in 'TtW' and not p[3].startswith('.'):
                s.code.append((int(p[0], 16), int(p[1], 16), p[3]))
            elif len(p) == 3 and p[1] in 'Tt' and not p[2].startswith(('.', 'L')):
                s.code.append((int(p[0], 16), None, p[2]))
            elif len(p) == 4 and p[2] in 'bBdDsSvV':
                s.data.append((int(p[0], 16), int(p[1], 16), p[3]))
            elif len(p) == 3 and p[1] in 'bBdD':          # size not recorded: up to the next variable
                s.data.append((int(p[0], 16), None, p[2]))
        s.data.sort()
        s.data = [(a, sz if sz is not None else (s.data[i + 1][0] - a if i + 1 < len(s.data) else 2), n)
                  for i, (a, sz, n) in enumerate(s.data)]
        s.code.sort()
        cs = [a for a, _, _ in s.code]
        s.funcs = {}
        for i, (a, sz, n) in enumerate(s.code):
            end = a + sz if sz else (cs[i + 1] if i + 1 < len(cs) else a + 2)
            if n not in s.funcs: s.funcs[n] = (a, end)
        s.cstart = cs; s.dstart = [a for a, _, _ in s.data]
        s.W = words(load(hexf))
    def csym(s, v):
        i = bisect.bisect_right(s.cstart, v) - 1
        if i < 0: return None
        a, _, n = s.code[i]; return n if v == a else f'{n}+{v - a:#x}'
    def dsym(s, v):
        i = bisect.bisect_right(s.dstart, v) - 1
        if i >= 0:
            a, sz, n = s.data[i]
            if a <= v < a + max(sz, 1): return n if v == a else f'{n}+{v - a:#x}'
        return None
    def toks(s, t):
        """split an instruction into (skeleton, [(raw literal, symbolic form)])"""
        t = re.sub(r'\s*<[^>]*>', '', t)
        br = re.match(r'(bra|rcall|call|goto|do)\b', t) is not None
        lits = []
        def lit(m):
            v = int(m.group(1), 16)
            if br and v >= 0x200 and not m.string[max(0, m.start() - 1)] == '#':
                sym = '@' + (s.csym(v) or m.group(0))
            else:
                d = s.dsym(v) if 0x800 <= v < 0x4800 else None
                sym = '&' + d if d else ('@' + s.csym(v) if v >= 0x200 and v in s.funcs_at() else m.group(0))
            lits.append((m.group(0), sym)); return 'X'
        return re.sub(r'0x([0-9a-f]+)', lit, t), lits
    def funcs_at(s):
        if not hasattr(s, '_fa'): s._fa = {a for a, _, _ in s.code}
        return s._fa
    def body(s, n):
        a, e = s.funcs[n]
        return [s.toks(s.ins[x]) for x in range(a, e, 2) if x in s.ins]

def same_ins(x, y):
    """equal skeleton, and every literal either unchanged or the same symbol+offset after relocation"""
    return x[0] == y[0] and len(x[1]) == len(y[1]) and all(a[0] == b[0] or a[1] == b[1] for a, b in zip(x[1], y[1]))
def show(x):
    sk = x[0]
    for raw, sym in x[1]: sk = sk.replace('X', raw if raw == sym else f'{raw}({sym})', 1)
    return sk

def ram_image(img, dinit_at):
    recs, _ = decode(img.W, dinit_at)
    mem = {}
    for dst, ln, fmt, data in recs:
        for i in range(ln): mem[dst + i] = data[i] if fmt else 0
    return mem

def dinit_addr(img):
    # crt0: mov #lo(.dinit), w0; mov #hi(.dinit), w1; rcall __data_init
    a = img.funcs['__data_init'][0]
    for x, t in img.ins.items():
        if re.match(r'rcall\s+0x%x\b' % a, t):
            lo = int(re.match(r'mov\.w\s+#0x([0-9a-f]+), w0', img.ins[x - 4]).group(1), 16)
            hi = int(re.match(r'mov\.w\s+#0x([0-9a-f]+), w1', img.ins[x - 2]).group(1), 16)
            return hi << 16 | lo
    raise SystemExit('dinit start not found')

A = Img(*sys.argv[1:4]); B = Img(*sys.argv[4:7])
rc = 0
fa, fb = set(A.funcs), set(B.funcs)
same, changed = [], []
for n in sorted(fa & fb):
    ba, bb = A.body(n), B.body(n)
    (same if len(ba) == len(bb) and all(map(same_ins, ba, bb)) else changed).append(n)
print(f'functions: A {len(fa)}  B {len(fb)}  identical after relocation {len(same)}  changed {len(changed)}')
print('  only in A:', ' '.join(sorted(fa - fb)) or '-')
print('  only in B:', ' '.join(sorted(fb - fa)) or '-')
for n in changed:
    ba, bb = A.body(n), B.body(n)
    print(f'  CHANGED {n}: {len(ba)} -> {len(bb)} instructions')
    for i, (x, y) in enumerate(zip(ba, bb)):
        if not same_ins(x, y): print(f'     [{i}] {show(x)}  |  {show(y)}')
    rc = 1
# RAM variables: sizes and initial values
da = {n: (a, sz) for a, sz, n in A.data}; db = {n: (a, sz) for a, sz, n in B.data}
ma, mb = ram_image(A, dinit_addr(A)), ram_image(B, dinit_addr(B))
nd = 0
print(f'RAM symbols: A {len(da)}  B {len(db)}; only in A: {" ".join(sorted(set(da) - set(db))) or "-"}; only in B: {" ".join(sorted(set(db) - set(da))) or "-"}')
for n in sorted(set(da) & set(db)):
    (aa, sa), (ab, sb) = da[n], db[n]
    va = [ma.get(aa + i) for i in range(sa)]; vb = [mb.get(ab + i) for i in range(sb)]
    if sa != sb or va != vb:
        if sa == sb and None not in va + vb and sa % 2 == 0 and all(
                wa == wb or (A.dsym(wa) and A.dsym(wa) == B.dsym(wb))
                for wa, wb in ((va[i] | va[i + 1] << 8, vb[i] | vb[i + 1] << 8) for i in range(0, sa, 2))):
            nrel = sum(1 for i in range(0, sa, 2) if va[i:i + 2] != vb[i:i + 2])
            print(f'  RAM {n}: initial value differs only in {nrel} pointer words, each to the same variable after relocation')
            continue
        nd += 1; rc = 1
        fmt = lambda v: ''.join('--' if b is None else f'{b:02x}' for b in v)
        print(f'  RAM {n}: size {sa}->{sb} init {fmt(va)} -> {fmt(vb)}')
print(f'RAM variables with a different size or initial value: {nd}')
def const_words(img):   # .const = 0x5000 up to the first code after it (the .text that follows)
    end = min(a for a in img.cstart if a > 0x5000)
    return [img.W.get(x) for x in range(0x5000, end, 2)]
ca, cb = const_words(A), const_words(B)
cdiff = [(0x5000 + 2 * i, x, y) for i, (x, y) in enumerate(zip(ca, cb)) if x != y]
print(f'.const: {len(ca)} / {len(cb)} words, {len(cdiff)} differing')
for a, x, y in cdiff:
    print(f'  0x{a:05x}: {x if x is None else hex(x)} -> {y if y is None else hex(y)}'
          f'  [{A.dsym(x & 0xFFFF) if x else ""} | {B.dsym(y & 0xFFFF) if y else ""}]')
def vec(img, lo, hi):
    return [img.csym(img.W.get(x, 0) & 0xFFFFFF) for x in range(lo, hi, 2)]
print('IVT/AIVT targets identical by symbol:', vec(A, 4, 0x200) == vec(B, 4, 0x200))
sys.exit(rc)
