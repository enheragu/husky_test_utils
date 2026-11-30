#!/usr/bin/env python3
"""Enable the NMEA sentences needed for GNSS time on the Harxon TS100 antenna.

Adds GPRMC and GPZDA (UTC date + time) and GPGSA/GPGSV (satellites, DOP, C/N0
for diagnosing poor fixes) at 1 Hz, keeping the existing GPGGA output, and
saves the configuration. Uses the same command protocol as gui_antena_config.py
($CFG GNSS / LOG <msg> ONTIME <s> / saveconfig / $CFG QUIT).

The serial port must be free: stop sensors.service first (nmea driver owns it).
  ts100_enable_time_logs.py [-p /dev/ttyS0] [-b 115200] [--dry-run] [--read-only]
Revert a sentence with:  $CFG GNSS / UNLOG <msg> / saveconfig / $CFG QUIT
"""
import argparse
import collections
import time

import serial

LOGS = ["GPRMC", "GPZDA", "GPGSA", "GPGSV"]


def send(ser, cmd, wait=0.4):
    ser.write((cmd + "\r\n").encode("ascii"))
    time.sleep(wait)
    out = ser.read(ser.in_waiting or 1).decode("ascii", "replace")
    replies = [l for l in out.replace("\r", "").split("\n") if l and not l.startswith("$GP")]
    print(">> %-24s << %s" % (cmd, " | ".join(replies)[:200] or "(no reply)"))


def sample(ser, seconds):
    ser.reset_input_buffer()
    t0 = time.time()
    buf = b""
    while time.time() - t0 < seconds:
        buf += ser.read(ser.in_waiting or 1)
    lines = [l for l in buf.decode("ascii", "replace").replace("\r", "").split("\n") if l.startswith("$")]
    kinds = collections.Counter(l[1:6] for l in lines)
    print("sentences in %.0f s: %s" % (seconds, dict(kinds)))
    for k in ("GPRMC", "GPZDA", "GPGGA"):
        ex = [l for l in lines if l[1:6] == k]
        if ex:
            print("  e.g. %s" % ex[-1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-p", "--port", default="/dev/ttyS0")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--read-only", action="store_true", help="only sample the current output")
    a = ap.parse_args()
    with serial.Serial(a.port, a.baud, timeout=0.2) as ser:
        print("== current output")
        sample(ser, 5)
        if a.read_only:
            return
        cmds = ["$CFG PROINFO", "$CFG GNSS"] + ["LOG %s ONTIME 1" % m for m in LOGS] + ["saveconfig", "$CFG QUIT"]
        if a.dry_run:
            print("would send:", cmds)
            return
        print("== configuring")
        for c in cmds:
            send(ser, c, wait=1.0 if c in ("saveconfig", "$CFG PROINFO") else 0.4)
        time.sleep(1.0)
        print("== new output")
        sample(ser, 6)


if __name__ == "__main__":
    main()
