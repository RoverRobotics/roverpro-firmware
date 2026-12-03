#!/usr/bin/env python3
"""Make a Windows-authored source tree build on a case-sensitive filesystem.

For every `#include "x/y.h"` / `#include <x/y.h>` found in the staged tree, if the
path does not exist with that exact casing but exists case-insensitively in
one of the search dirs (the including file's dir + the -I dirs), create a
symlink with the requested casing.  Operates on a *staging copy* only; the
original source is never touched.  Prints every link it creates.
"""
import os
import re
import sys

INC_RE = re.compile(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]', re.M)


def ci_link(base, rel, root, log):
    """Walk rel under base; where a component is missing with the exact case
    but exists with another case, create a symlink with the wanted case.
    Returns True if the full path exists afterwards."""
    cur = base
    for part in rel.split('/'):
        if part in ('', '.'):
            continue
        if part == '..':
            cur = os.path.dirname(cur)
            continue
        if not os.path.isdir(cur):
            return False
        exact = os.path.join(cur, part)
        if not os.path.lexists(exact):
            hits = sorted(e for e in os.listdir(cur) if e.lower() == part.lower())
            if not hits:
                return False
            if not os.path.realpath(cur).startswith(root):
                return False          # never touch dirs outside the staged tree
            os.symlink(hits[0], exact)
            log.append(f'case-link: {os.path.relpath(exact, root)} -> {hits[0]}')
        cur = exact
    return os.path.exists(cur)


def main():
    root = os.path.abspath(sys.argv[1])
    incdirs = [os.path.abspath(d) for d in sys.argv[2:]]
    log = []
    for dp, _, fns in os.walk(root):
        for fn in fns:
            if not fn.lower().endswith(('.c', '.h', '.s', '.inc')):
                continue
            path = os.path.join(dp, fn)
            try:
                text = open(path, encoding='latin-1').read()
            except OSError:
                continue
            for raw in INC_RE.findall(text):
                rel = raw.replace('\\', '/')
                for base in [dp] + incdirs:
                    if os.path.exists(os.path.join(base, raw)):
                        break
                    if os.path.exists(os.path.join(base, rel)) or ci_link(base, rel, root, log):
                        if raw != rel:
                            # Windows-style "DIR\\file.h": GCC on Linux takes the
                            # backslash literally, so provide a file with that name.
                            lit = os.path.join(base, raw)
                            if not os.path.lexists(lit) and os.path.realpath(base).startswith(root):
                                os.symlink(rel, lit)
                                log.append(f'bslash-link: {os.path.relpath(lit, root)} -> {rel}')
                        break
    print('\n'.join(log))
    print(f'{len(log)} case links created')


if __name__ == '__main__':
    main()
