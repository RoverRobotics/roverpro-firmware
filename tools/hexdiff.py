#!/usr/bin/env python3
"""Compare two PIC24 Intel-HEX images by content (record layout ignored).
Byte address b -> PC address b//2 (4 hex bytes per 24-bit instruction word,
the 4th 'phantom' byte is always 0)."""
import sys

def load(path):
    mem, upper = {}, 0
    for line in open(path):
        line = line.strip()
        if not line.startswith(':'):
            continue
        b = bytes.fromhex(line[1:])
        n, addr, typ = b[0], (b[1] << 8) | b[2], b[3]
        data = b[4:4 + n]
        if typ == 0:
            for i, v in enumerate(data):
                mem[upper + addr + i] = v
        elif typ == 4:
            upper = ((data[0] << 8) | data[1]) << 16
    return mem

def words(mem):
    """PC address -> 24-bit word"""
    w = {}
    for a in mem:
        if a % 4 == 0:
            w[a // 2] = mem.get(a, 0xff) | (mem.get(a + 1, 0xff) << 8) | (mem.get(a + 2, 0xff) << 16)
    return w

def ranges(addrs):
    out = []
    for a in sorted(addrs):
        if out and a <= out[-1][1] + 2:
            out[-1][1] = a
        else:
            out.append([a, a])
    return out

def main():
    a, b = load(sys.argv[1]), load(sys.argv[2])
    wa, wb = words(a), words(b)
    keys = set(wa) | set(wb)
    diff = [k for k in keys if wa.get(k) != wb.get(k)]
    print(f'A: {len(a)} bytes / {len(wa)} words   B: {len(b)} bytes / {len(wb)} words')
    print(f'differing instruction words: {len(diff)}')
    for lo, hi in ranges(diff)[:200]:
        print(f'  PC 0x{lo:05X}-0x{hi:05X} ({(hi - lo) // 2 + 1} words)')
    return 0 if not diff else 1

if __name__ == '__main__':
    sys.exit(main())
