#!/usr/bin/env python3
"""20007: pull the 1 kHz battery-current check (BATVolCheckingTimerExpired
block, incl. the BAT_OC_TRIP trip and the 20007 trip/peak notes) and the
recovery block out of device_robot_motor.c for test_ocrec.c.
Usage: extract_bat.py <device_robot_motor.c> <out.c>"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # run with -I: add our own directory only
from extract_ol import block_from  # noqa: E402
s = open(sys.argv[1]).read().replace('\r\n', '\n')
a = s.index(' \tif(BATVolCheckingTimerExpired==True)')
b = s.index(' \tif(BATRecoveryTimerExpired==True)')
out = ('/* extracted from device_robot_motor.c -- do not edit */\n#include "bat_stubs.h"\n'
       'void bat_check_block(void)\n{\n  int i; long temp1, temp2;\n  static int overcurrent_counter = 0;\n'
       + ('  uint8_t injected;   /* 2.0.9 */\n' if 'closed_loop_hook_take' in s else '')
       + block_from(s, a) + '\n' + block_from(s, b) + '\n}\n')
open(sys.argv[2], 'w').write(out)
