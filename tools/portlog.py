#!/usr/bin/env python3
"""
portlog.py - log an ESP32 board's serial output to a file.

The ESP32-S3 native USB port re-enumerates when it is opened or the board resets, and the /dev/ttyACMx
number can change, which makes picocom exit. This script:
  - keeps DTR/RTS low when opening the port (avoids resetting the board)
  - reconnects by itself (use the stable /dev/serial/by-id/... name)
  - prints to the screen and appends to the file

Install:  pip install pyserial
Usage:
  ls -l /dev/serial/by-id/
  ./portlog.py "/dev/serial/by-id/*AA:BB:CC*" gnd.log
  ./portlog.py /dev/ttyACM0 air.log -t          # -t = timestamp every line
Stop with Ctrl-C.
"""
import argparse
import datetime
import glob
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial not found: pip install pyserial")


def resolve(pattern):
    """Resolve a glob pattern to a port, or None if nothing matches."""
    if any(c in pattern for c in "*?["):
        found = sorted(glob.glob(pattern))
        return found[0] if found else None
    return pattern


def main():
    ap = argparse.ArgumentParser(description="ESP32 serial logger with auto-reconnect")
    ap.add_argument("port", help="e.g. /dev/ttyACM0 or \"/dev/serial/by-id/*...*\"")
    ap.add_argument("logfile")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-t", "--timestamp", action="store_true", help="timestamp every line")
    a = ap.parse_args()

    out = open(a.logfile, "ab", buffering=0)
    stdout = sys.stdout.buffer
    notified = False
    try:
        while True:
            port = resolve(a.port)
            ser = None
            if port:
                try:
                    ser = serial.Serial()
                    ser.port = port
                    ser.baudrate = a.baud
                    ser.timeout = 1
                    ser.dtr = False       # avoid reset
                    ser.rts = False
                    ser.open()
                except (serial.SerialException, OSError):
                    ser = None
            if ser is None:
                if not notified:
                    print("[portlog] port not available, waiting...", file=sys.stderr)
                    notified = True
                time.sleep(0.5)
                continue
            print("[portlog] connected: %s" % port, file=sys.stderr)
            notified = False
            try:
                while True:
                    line = ser.readline()
                    if not line:
                        continue
                    if a.timestamp:
                        line = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3].encode() + b" " + line
                    out.write(line)
                    stdout.write(line)
                    stdout.flush()
            except (serial.SerialException, OSError):
                print("[portlog] port lost, reconnecting...", file=sys.stderr)
                try:
                    ser.close()
                except Exception:
                    pass
                time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n[portlog] stopped. Log: %s" % a.logfile, file=sys.stderr)


if __name__ == "__main__":
    main()
