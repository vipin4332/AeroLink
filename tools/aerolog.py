#!/usr/bin/env python3
"""
aerolog.py - AeroLink flight log tool (Linux)

List, download and delete the flight logs (.tlog) stored in the flash of an AIR or GROUND board over USB.

Install:   pip install -r requirements.txt
Usage:
  ./aerolog.py ls                 list flights (id, size, file name)
  ./aerolog.py info               storage status (free space, drops, errors)
  ./aerolog.py get 7              download flight 7 to ./aerologs/
  ./aerolog.py getall             download all flights not yet saved
  ./aerolog.py rm 7               delete flight 7
  ./aerolog.py rmall              delete all flights
  ./aerolog.py format             erase the whole log area now (seconds to minutes)
  ./aerolog.py start | stop       start / stop a log by hand (bench test)

Port: found automatically if one /dev/ttyACM* exists, otherwise pass -p /dev/ttyACM1.
Close QGC before reading from the GROUND board.
The radio link pauses during a download, so only do this disarmed / on the bench.
"""
import argparse, glob, os, sys, time, zlib

try:
    import serial
except ImportError:
    sys.exit("pyserial not found: pip install pyserial")


def open_port(path):
    ser = serial.Serial()
    ser.port = path
    ser.baudrate = 115200
    ser.timeout = 1
    ser.dtr = False          # avoids resetting the ESP32-S3 when the port opens
    ser.rts = False
    ser.open()
    time.sleep(0.2)
    ser.reset_input_buffer()
    return ser


def find_port(arg):
    if arg:
        return arg
    ports = sorted(glob.glob("/dev/ttyACM*"))
    if len(ports) == 1:
        return ports[0]
    sys.exit("Specify the port: -p /dev/ttyACMx  (found: %s)" % (ports or "none"))


def send(ser, cmd):
    ser.reset_input_buffer()
    ser.write((cmd + "\n").encode())
    ser.flush()


def read_text_until_done(ser, timeout=10.0):
    """All lines up to AEROLOG-DONE (callers ignore unrelated stats lines)."""
    lines, t0 = [], time.time()
    while time.time() - t0 < timeout:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode(errors="replace").strip()
        if line.startswith("AEROLOG-DONE"):
            return lines
        if line:
            lines.append(line)
    sys.exit("No reply from the board. Correct port? Firmware with FLIGHT_LOG 1? QGC closed on the ground unit?")


def parse_ls(lines):
    flights = []
    for l in lines:
        if l.startswith("F "):
            p = l.split(None, 5)           # F id kind sectors bytes complete name...
            flights.append(dict(id=int(p[1]), kind=p[2], sectors=int(p[3]), size=int(p[4]), complete=p[5].split()[0] == "1",
                                name=p[5].split(None, 1)[1].split()[0]))
    return flights


def cmd_ls(ser):
    send(ser, "ls")
    lines = read_text_until_done(ser, 60)
    fl = parse_ls(lines)
    for l in lines:
        if l.startswith("AEROLOG-ERR"):
            print(l)
    if not fl:
        print("No flight logs.")
    for f in fl:
        note = "" if f["complete"] else "   (oldest part was removed, only the latest part remains)"
        print("flight %-4d %s  %8.1f KB  %s%s" % (f["id"], f["kind"], f["size"] / 1024.0, f["name"], note))
    return fl


def cmd_get(ser, fid, outdir):
    send(ser, "get %d" % fid)
    t0 = time.time()
    header = None
    while time.time() - t0 < 60:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode(errors="replace").strip()
        if line.startswith("AEROLOG-ERR"):
            print(line)
            read_text_until_done(ser, 5)
            return None
        if line.startswith("AEROLOG-GET "):
            header = line.split()
            break
    if not header:
        sys.exit("No header received for flight %d." % fid)
    size, name = int(header[2]), header[3]
    data = bytearray()
    t0 = time.time()
    while len(data) < size:
        chunk = ser.read(min(4096, size - len(data)))
        if chunk:
            data += chunk
            t0 = time.time()
        elif time.time() - t0 > 15:
            sys.exit("Download stalled (%d / %d bytes)." % (len(data), size))
    end = None
    t0 = time.time()
    while time.time() - t0 < 10:
        raw = ser.readline()
        line = raw.decode(errors="replace").strip()
        if line.startswith("AEROLOG-END"):
            end = int(line.split()[1], 16)
            break
    read_text_until_done(ser, 5)
    crc = zlib.crc32(bytes(data)) & 0xFFFFFFFF
    if end is None or crc != end:
        sys.exit("CRC mismatch (got %08x, board sent %s). File not saved, please retry." % (crc, "%08x" % end if end is not None else "?"))
    os.makedirs(outdir, exist_ok=True)
    path = os.path.join(outdir, name)
    with open(path, "wb") as f:
        f.write(data)
    print("saved %s  (%.1f KB, CRC OK)" % (path, size / 1024.0))
    return path


def main():
    ap = argparse.ArgumentParser(description="AeroLink flight log tool")
    ap.add_argument("cmd", choices=["ls", "info", "get", "getall", "rm", "rmall", "format", "start", "stop"])
    ap.add_argument("id", nargs="?", type=int, help="flight number (for get / rm)")
    ap.add_argument("-p", "--port", help="serial port, e.g. /dev/ttyACM0")
    ap.add_argument("-o", "--out", default="aerologs", help="download folder (default ./aerologs)")
    a = ap.parse_args()

    ser = open_port(find_port(a.port))
    try:
        if a.cmd == "ls":
            cmd_ls(ser)
        elif a.cmd == "get":
            if a.id is None:
                sys.exit("give a flight number: get 7")
            cmd_get(ser, a.id, a.out)
        elif a.cmd == "getall":
            for f in cmd_ls(ser):
                p = os.path.join(a.out, f["name"])
                if os.path.exists(p) and os.path.getsize(p) == f["size"]:
                    print("skip (already downloaded): %s" % f["name"])
                    continue
                cmd_get(ser, f["id"], a.out)
        else:
            if a.cmd in ("rm",) and a.id is None:
                sys.exit("give a flight number: rm 7")
            word = {"start": "logstart", "stop": "logstop"}.get(a.cmd, a.cmd)
            send(ser, word + (" %d" % a.id if a.cmd == "rm" else ""))
            for l in read_text_until_done(ser, 120 if a.cmd == "format" else 15):
                print(l)
    finally:
        ser.close()


if __name__ == "__main__":
    main()
