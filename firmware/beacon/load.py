#!/usr/bin/env python3
"""Load a v2 EVENT_BEACON into a beacon over USB (cell removed!).

  load.py PORT --msg-id 1 --seq 1 --event 2 --value 180 -p F100 -p T90
  load.py PORT --erase
"""
import argparse
import struct
import time


def prim(s):
    kind, mag = s[0].upper(), int(s[1:])
    if kind == "F" and 0 <= mag <= 255:
        return bytes([0, mag])
    if kind == "T" and -127 <= mag <= 127:
        return bytes([1, mag & 0xFF])
    raise argparse.ArgumentTypeError("use F<0..255 cm> or T<-127..127 deg>")


def build(a):
    f = struct.pack(">BBHBBIBBB", 1, a.origin, a.msg_id, a.ttl, a.seq, a.ts,
                    a.event, a.value, len(a.prim)) + b"".join(a.prim)
    x = 0
    for b in f:
        x ^= b
    return f + bytes([x])


def main():
    i = lambda v: int(v, 0)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", help="serial port, or - to only print the command")
    ap.add_argument("--erase", action="store_true")
    for name, d in (("msg-id", 1), ("origin", 1), ("seq", 1), ("ttl", 4), ("ts", 0), ("event", 0), ("value", 0)):
        ap.add_argument("--" + name, type=i, default=d)
    ap.add_argument("-p", "--prim", type=prim, action="append", default=[])
    a = ap.parse_args()
    if len(a.prim) > 114:
        ap.error("at most 114 primitives (limit of a radio LOAD)")
    cmd = "ERASE" if a.erase else "LOAD " + build(a).hex()
    print(cmd)
    if a.port == "-":
        return
    import serial  # pip install pyserial

    s = serial.Serial()
    s.port, s.baudrate, s.timeout = a.port, 115200, 0.2
    s.dtr = s.rts = False
    s.open()

    def echo(seconds, until=None):
        end = time.time() + seconds
        while time.time() < end:
            line = s.readline().decode(errors="replace").strip()
            if line:
                print("  <", line)
            if until and line.startswith(until):
                return

    echo(4, "READY")  # opening the port may reset the board
    s.write(cmd.encode() + b"\n")
    echo(2)


if __name__ == "__main__":
    main()
