#!/usr/bin/env python3
"""Pull the robot's flash log (/robot_log.txt on the ESP32) over USB and save it as a text file.

Usage (needs pyserial:  pip install pyserial):
    python3 extract_log.py /dev/ttyUSB0                     # saves robot_log_<date>.txt here
    python3 extract_log.py COM5 my_run1.txt --baud 115200
    python3 extract_log.py --from-capture saved_serial.txt my_run1.txt   # re-parse a saved Serial capture

What it does: sends 'x' (emergency stop, so the robot is stopped), then 'l' (dump the log),
and keeps only the text between '=== LOG DUMP BEGIN ===' and '=== LOG DUMP END ==='.
Opening the serial port may reset the ESP32 (auto-reset on USB); that does not erase the log.
"""
import argparse
import datetime
import sys

BEGIN = "=== LOG DUMP BEGIN ==="
END = "=== LOG DUMP END ==="


def extract_between_markers(lines):
    """Return the log text found between the dump markers (no marker lines). Raises if no complete dump."""
    out, inside, found_end = [], False, False
    for raw in lines:
        line = raw.rstrip("\r\n")
        if not inside:
            if line.strip() == BEGIN:
                inside = True
            continue
        if line.strip() == END:
            found_end = True
            break
        out.append(line)
    if not found_end:
        raise ValueError("no complete log dump found (missing %r or %r)" % (BEGIN, END))
    return out


def read_from_serial(port, baud, timeout_s):
    import serial  # pyserial
    with serial.Serial(port, baud, timeout=1) as ser:
        ser.write(b"x")       # emergency stop first: 'l' is refused while the robot is running
        ser.flush()
        ser.write(b"l")
        ser.flush()
        def gen():
            deadline = datetime.datetime.now() + datetime.timedelta(seconds=timeout_s)
            while datetime.datetime.now() < deadline:
                raw = ser.readline()
                if not raw:
                    continue
                text = raw.decode("utf-8", errors="replace")
                yield text
                if text.strip() == END:
                    return
        return list(gen())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", help="serial port, e.g. /dev/ttyUSB0 or COM5 (omit with --from-capture)")
    ap.add_argument("out", nargs="?", help="output file (default: robot_log_<timestamp>.txt)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--timeout", type=float, default=600.0, help="seconds to wait for the dump (default 600)")
    ap.add_argument("--from-capture", metavar="FILE", help="parse a saved Serial capture instead of a live port")
    args = ap.parse_args()

    if args.from_capture:
        with open(args.from_capture, encoding="utf-8", errors="replace") as f:
            lines = f.readlines()
        out_path = args.port or args.out or "robot_log_extracted.txt"
    else:
        if not args.port:
            ap.error("give a serial port, or --from-capture FILE")
        try:
            lines = read_from_serial(args.port, args.baud, args.timeout)
        except ImportError:
            sys.exit("pyserial is missing: pip install pyserial")
        out_path = args.out or ("robot_log_%s.txt" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))

    try:
        body = extract_between_markers(lines)
    except ValueError as e:
        sys.exit("error: " + str(e))

    with open(out_path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(body) + "\n")
    print("saved %d lines to %s" % (len(body), out_path))


if __name__ == "__main__":
    main()
