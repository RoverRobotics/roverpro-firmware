#!/usr/bin/env python3
"""20007: pull the motor-current path (GetCurrent, GetControlCurrent, the 1 kHz
CurrentFB block of Device_MotorController_Process) and, for 20007 sources, the
open-loop ramp (ol_ramp_steps, speed_control_loop, the HIGH_SPEED case of
USBInput) out of a device_robot_motor.c for test_ol.c.
Usage: extract_ol.py <device_robot_motor.c> <out.c>"""
import sys

def block_from(s, start):
    """text from start up to the brace that closes the first '{' after it"""
    i = s.index('{', start)
    depth = 0
    for j in range(i, len(s)):
        if s[j] == '{': depth += 1
        elif s[j] == '}':
            depth -= 1
            if depth == 0: return s[start:j + 1]
    raise ValueError('unbalanced')

def main():
  s = open(sys.argv[1]).read().replace('\r\n', '\n')
  out = ['/* extracted from device_robot_motor.c -- do not edit */\n#include "ol_stubs.h"\n']
  for fn in ('void GetCurrent(int Channel)', 'void GetControlCurrent(int Channel)'):
      out.append(block_from(s, s.index(fn)) + '\n')
  k = s.index(' \tif(CurrentFBTimerExpired==True)')
  out.append('void current_fb_block(void)\n{\n  int i;\n' + block_from(s, k) + '\n}\n')
  if 'ol_ramp_steps' in s:
      a = s.index('#define OL_FLIPPER_RAMP_DUTY_PER_S')
      b = s.index('void USBInput()')
      out.append('#define HAVE_OL_RAMP 1\n' + s[a:b])
      out.append(block_from(s, s.index('int speed_control_loop(unsigned char i, int desired_speed, int step)')) + '\n')
      c = s.index('    case HIGH_SPEED:\n')
      d = s.index('    break;', c)
      out.append('void high_speed_case(void)\n{\n'
                 '  static uint16_t ol_last_ms = 0, ol_acc_drive = 0, ol_acc_flip = 0;\n'
                 '  uint16_t ol_dt; int ol_step_drive = 0, ol_step_flip = 0;\n'
                 '  switch (state) {\n' + s[c:d] + '    break;\n  }\n}\n')
  open(sys.argv[2], 'w').write(''.join(out))

if __name__ == '__main__':
  main()
