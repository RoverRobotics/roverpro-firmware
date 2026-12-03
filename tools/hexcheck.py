#!/usr/bin/env python3
"""Host-side check of a Power_Board firmware hex (PIC24FJ256GB106, bootypic app layout).
usage: hexcheck.py image.hex image.nmS BUILDNO [reference.hex reference.nmS]
  image.nmS = `xc16-nm -n -S image.elf`
Checks: record checksums; every word inside reset/IVT/AIVT/program/config; BuildNO (regs 40/88 read _BuildNO,
an initialised variable: its .dinit value); parameter layout 0x012E (reg 102: `mov #0x12e, Wn` inside
_fwp_register); flash use and free program words; with a reference image also: config words, IVT/AIVT
vectors (by target symbol) and the number of 0x012E immediates are the same.  Exit 1 on any failure.
The image's layout word comes from HEXCHECK_LAYOUT (default 0x012E), the reference's from HEXCHECK_REF_LAYOUT
(default 0x012E); the image must use its layout as often as the reference uses its own."""
import os
import sys
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from hexdiff import load, words
from dinit import decode

PROG_LO, PROG_HI = 0x2000, 0x2000 + 0x28BFA          # p24FJ256GB106_app.gld "program"
OK_RANGES = [(0x0, 0x4), (0x4, 0x100), (0x104, 0x200), (PROG_LO, PROG_HI), (0x2ABFA, 0x2AC00)]
LAYOUT = int(os.environ.get('HEXCHECK_LAYOUT', '0x012E'), 16)
REF_LAYOUT = int(os.environ.get('HEXCHECK_REF_LAYOUT', '0x012E'), 16)
fails = []

def check(cond, msg):
    print(('  ok   ' if cond else '  FAIL ') + msg)
    if not cond: fails.append(msg)

def checksums(path):
    bad = 0
    for line in open(path):
        line = line.strip()
        if line.startswith(':'):
            b = bytes.fromhex(line[1:])
            bad += (sum(b) & 0xFF) != 0
    return bad

def syms(nm):
    out = {}
    for l in open(nm):
        p = l.split()
        if len(p) >= 3: out.setdefault(p[-1], int(p[0], 16))
    return out

def mov_lit(w, lit):          # mov.w #lit16, Wn  = 0010 kkkk kkkk kkkk kkkk dddd
    return (w & 0xFFFFF0) == (0x200000 | lit << 4)

def analyse(hexf, nmf, layout=None):
    layout = LAYOUT if layout is None else layout
    W, S = words(load(hexf)), syms(nmf)
    dinit = S['__dinit_tblpage'] << 16 | S['__dinit_tbloffset']
    recs, end = decode(W, dinit)
    ram = {}
    for dst, ln, fmt, data in recs:
        for i in range(ln): ram[dst + i] = data[i] if fmt else 0
    b = S['_BuildNO']
    build = ram.get(b, 0) | ram.get(b + 1, 0) << 8
    fr = S['_fwp_register']
    fr_end = min(a for a in S.values() if a > fr and a in {v for k, v in S.items() if k.startswith('_')})
    lay_fr = [a for a in range(fr, fr_end, 2) if mov_lit(W.get(a, 0), layout)]
    lay_all = sum(1 for a, w in W.items() if PROG_LO <= a < PROG_HI and mov_lit(w, layout))
    prog = [a for a in W if PROG_LO <= a < PROG_HI]
    by_addr = sorted((v, k) for k, v in S.items() if k.startswith('_') and PROG_LO <= v < PROG_HI)
    import bisect
    keys = [a for a, _ in by_addr]
    def sym(v):
        i = bisect.bisect_right(keys, v) - 1
        return by_addr[i][1] if i >= 0 and keys[i] == v else hex(v)
    vec = [sym(W.get(a, 0) & 0xFFFFFF) for a in list(range(0x4, 0x100, 2)) + list(range(0x104, 0x200, 2))]
    cfg = [W.get(a) for a in (0x2ABFA, 0x2ABFC, 0x2ABFE)]
    return dict(W=W, dinit=dinit, dinit_end=end, nrec=len(recs), build=build, lay_fr=lay_fr, lay_all=lay_all,
                prog=prog, vec=vec, cfg=cfg)

def main():
    hexf, nmf, want = sys.argv[1], sys.argv[2], int(sys.argv[3])
    print(f'{hexf}')
    check(checksums(hexf) == 0, 'Intel-HEX record checksums')
    r = analyse(hexf, nmf)
    stray = [a for a in r['W'] if not any(lo <= a < hi for lo, hi in OK_RANGES)]
    check(not stray, f'all words inside reset/IVT/AIVT/program/config ({len(stray)} outside)')
    check(r['W'].get(0) is not None and (r['W'][0] & 0xFF0000) == 0x040000, 'reset vector is a GOTO')
    check(r['nrec'] > 0, f'.dinit at 0x{r["dinit"]:05x}: {r["nrec"]} records, table ends at 0x{r["dinit_end"]:05x}')
    check(r['build'] == want, f'BuildNO (regs 40/88, _BuildNO initial value) = {r["build"]} (want {want})')
    check(len(r['lay_fr']) == 1, f'reg 102 layout 0x{LAYOUT:04X} immediate in _fwp_register '
                                 f'({len(r["lay_fr"])} found, {r["lay_all"]} in the image)')
    used = len(r['prog']); total = (PROG_HI - PROG_LO) // 2
    top = max(r['prog'])
    print(f'  info program region: {used} of {total} words used ({used * 3} bytes), {total - used} words free '
          f'({(total - used) * 3} bytes); highest code word 0x{top:05x}')
    check(top < PROG_HI, 'image ends below the config words')
    if len(sys.argv) > 5:
        ref = analyse(sys.argv[4], sys.argv[5], REF_LAYOUT)
        print(f'  reference {sys.argv[4]}: BuildNO {ref["build"]}, {len(ref["prog"])} program words')
        check(r['cfg'] == ref['cfg'], 'config words CONFIG3/2/1 identical: ' + ' '.join(f'{c:06x}' for c in r['cfg'] if c is not None))
        check(r['vec'] == ref['vec'], 'IVT/AIVT: every vector points to the same symbol')
        check(r['lay_all'] == ref['lay_all'], f'0x{LAYOUT:04X} immediates: {r["lay_all"]} (reference 0x{REF_LAYOUT:04X}: {ref["lay_all"]})')
        print(f'  info size change vs reference: {len(r["prog"]) - len(ref["prog"]):+d} program words')
    print('PASS' if not fails else f'FAIL ({len(fails)})')
    return 1 if fails else 0

if __name__ == '__main__':
    sys.exit(main())
