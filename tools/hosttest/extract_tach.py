#!/usr/bin/env python3
"""Extract the F4 tach code from InputCapture.c for test_tach.c.
Usage: extract_tach.py <InputCapture.c> tach_extracted.c"""
import sys
s = open(sys.argv[1]).read()
a = s.index('static volatile bool is_timer3_running'); b = s.index('/*---------------------------Test Harness')
c = s.index('void IC1_ISR(void) {'); d = s.index('void IC2_ISR(void) {')
e = s.index('void IC_UpdatePeriods(void) {'); f = s.index('void IC_Deinit(void)')
# 2.0.9: also IC_set_dir_glitch_tol (it restarts the readings on a change; test_release)
g = s.find('void IC_set_dir_glitch_tol(uint8_t on) {')
extra = ''
if g >= 0 and not (a <= g < b or c <= g < d or e <= g < f):
    k = s.index('{', g); depth = 0
    while True:
        depth += {'{': 1, '}': -1}.get(s[k], 0)
        if depth == 0: break
        k += 1
    extra = '\n' + s[g:k + 1] + '\n'
open(sys.argv[2], 'w').write('/* extracted from InputCapture.c -- do not edit */\n' + s[a:b] + s[c:d] + s[e:f] + extra)
