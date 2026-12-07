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
hook = ''
if 'closed_loop_hook_frame' in s[c:d]:   # 2.0.9: test-hook frames go to the loop glue (stub; drive_aux.c is tested in test_drive_aux)
    hook = ('static unsigned hook_frames;\n'
            'void closed_loop_hook_frame(uint8_t cmd, uint8_t val, int motors_neutral) '
            '{ (void)cmd; (void)val; (void)motors_neutral; hook_frames++; }\n')
code = ('/* extracted from device_robot_motor.c -- do not edit */\n' + defs + '\n' + hook + s[c:d] + '\n').replace('asm volatile("RESET")', 'HW_RESET()').replace('link_reset_pending=1;', 'link_reset_pending=1; HW_RESET();')
open(sys.argv[2], 'w').write(code)
