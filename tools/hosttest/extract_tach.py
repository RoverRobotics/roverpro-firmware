#!/usr/bin/env python3
"""Extract the F4 tach code from InputCapture.c for test_tach.c.
Usage: extract_tach.py <InputCapture.c> tach_extracted.c"""
import sys
s = open(sys.argv[1]).read()
a = s.index('static volatile bool is_timer3_running'); b = s.index('/*---------------------------Test Harness')
c = s.index('void IC1_ISR(void) {'); d = s.index('void IC2_ISR(void) {')
e = s.index('void IC_UpdatePeriods(void) {'); f = s.index('void IC_Deinit(void)')
open(sys.argv[2], 'w').write('/* extracted from InputCapture.c -- do not edit */\n' + s[a:b] + s[c:d] + s[e:f])
