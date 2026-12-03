#!/usr/bin/env python3
"""20007: pull the 20006 I2C2Update() and CheckI2C2Idle() out of a
device_robot_motor_i2c.c so test_i2c2.c can run them on the I2C2 model.
Usage: extract_i2c2_old.py <device_robot_motor_i2c.c> <out.c>"""
import sys
s = open(sys.argv[1], newline='').read().replace('\r\n', '\n')
a = s.index('//fan controller, TMP112, battery, EEPROM\nvoid I2C2Update(void)')
b = s.index('void I2C3Update(void)')
c = s.index('int CheckI2C2Idle()\n{')
d = s.index('int CheckI2C3Idle()', c)
code = ('/* extracted from the 20006 device_robot_motor_i2c.c -- do not edit */\n'
        '#include "old_i2c2_stubs.h"\n' + s[a:b] + '\n' + s[c:d] + '\n')
open(sys.argv[2], 'w').write(code)
