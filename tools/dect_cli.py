#!/usr/bin/env python3
"""Send console commands to the DECT handset firmware and print what it logs.

usage: dect_cli.py [-p COM23] [-t seconds] [-u regex] item...
  item: a console command, or @N to wait N seconds (output keeps printing) before the next one.
  -t: keep reading this long after the last command (default 5)
  -u: stop early once a line matches this regex
"""
import argparse
import re
import sys
import time

import serial

ap = argparse.ArgumentParser()
ap.add_argument("-p", "--port", default="COM23")
ap.add_argument("-t", "--timeout", type=float, default=5.0)
ap.add_argument("-u", "--until", default=None)
ap.add_argument("items", nargs="*")
a = ap.parse_args()

s = serial.Serial()
s.port = a.port
s.baudrate = 115200
s.timeout = 0.05
s.dtr = False  # no reset through the USB-Serial-JTAG control lines
s.rts = False
s.open()

until = re.compile(a.until) if a.until else None
buf = b""
hit = False


def pump(seconds):
    """Print output for this long; True if the 'until' pattern showed up."""
    global buf, hit
    end = time.time() + seconds
    while time.time() < end and not hit:
        try:
            d = s.read(4096)
        except serial.SerialException as e:
            # the USB-Serial-JTAG port drops out now and then on Windows: reopen it, the board keeps running
            print(f"[dect_cli: port lost ({e}), reconnecting]", flush=True)
            s.close()
            while time.time() < end:
                time.sleep(1)
                try:
                    s.open()
                    break
                except serial.SerialException:
                    pass
            continue
        if not d:
            continue
        buf += d
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            text = line.decode(errors="replace").rstrip("\r")
            print(text, flush=True)
            if until and until.search(text):
                hit = True
    return hit


for item in a.items:
    if hit:
        break
    if item.startswith("@"):
        pump(float(item[1:]))
    else:
        s.write(item.encode() + b"\r")
        pump(0.3)
pump(a.timeout)
if buf:
    print(buf.decode(errors="replace"), flush=True)
s.close()
sys.exit(0)
