#!/usr/bin/env python3
"""Decode the XC16 .dinit (data-initialisation) template of a PIC24 hex image.
Record: dst, len, fmt (each the low 16 bits of one program word; fmt bits 0..6: 0 clear, 1 copy 2 bytes/word,
2 copy 3 bytes/word (tblrdl + tblrdh low byte); bits 7.. page), then the data words; dst 0 ends the table.
usage: dinit.py image.hex 0x<dinit start>   (prints the records)"""
import sys
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from hexdiff import load, words

def decode(W, a):
    recs = []
    while True:
        dst = W[a] & 0xFFFF; a += 2
        if dst == 0: return recs, a
        ln = W[a] & 0xFFFF; a += 2
        fmt = W[a] & 0x7F; a += 2
        data = bytearray()
        if fmt in (1, 2):
            per = 2 if fmt == 1 else 3
            while len(data) < ln:
                w = W[a]; a += 2
                data += bytes([w & 0xFF, (w >> 8) & 0xFF, (w >> 16) & 0xFF][:per])
            data = data[:ln]
        elif fmt != 0:
            raise ValueError(f'dinit fmt {fmt} at 0x{a:x}')
        recs.append((dst, ln, fmt, bytes(data)))

if __name__ == '__main__':
    W = words(load(sys.argv[1])); recs, end = decode(W, int(sys.argv[2], 16))
    for dst, ln, fmt, data in recs:
        print(f'0x{dst:04x} len {ln:4d} fmt {fmt} {data[:16].hex()}{"..." if ln > 16 else ""}')
    print(f'end 0x{end:05x}')
