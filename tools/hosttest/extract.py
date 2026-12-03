#!/usr/bin/env python3
"""Pull the real F1/F2/F3 host-link code out of device_robot_motor.c so it can
be compiled natively and fuzzed. Usage: extract.py <device_robot_motor.c> <out.c>"""
import sys
s = open(sys.argv[1]).read()
a = s.index('\t#define LINK_INTERBYTE_TIMEOUT_T4')
b = s.index('\t// F3: flipper calibration result')
defs = s[a:b]
c = s.index('#ifdef XbeeTest\nstatic void link_count_reject')
d = s.index('//XbeeTest code ends', c)
d = s.index('}', d) + 1
code = ('/* extracted from device_robot_motor.c -- do not edit */\n' + defs + '\n' + s[c:d] + '\n').replace('asm volatile("RESET")', 'HW_RESET()').replace('link_reset_pending=1;', 'link_reset_pending=1; HW_RESET();')
open(sys.argv[2], 'w').write(code)
