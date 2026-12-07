#!/usr/bin/env python3
"""Extract the USB OUT-packet register parser of ProcessIO (main.c), from the gNewData
toggle to the IN-packet send, for test_usb_parse.c (2.0.9).
Usage: extract_usb.py <main.c> <out.c>"""
import sys
s = open(sys.argv[1]).read()
a = s.index('gNewData = !gNewData;')
b = s.index('if(!USBHandleBusy(USBGenericInHandle)', a)
open(sys.argv[2], 'w').write('/* extracted from main.c -- do not edit */\n' + s[a:b] + '\n')
