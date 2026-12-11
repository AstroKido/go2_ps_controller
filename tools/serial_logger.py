#!/usr/bin/env python3
"""Timestamped serial logging & interactive command tool for go2_ps_controller."""

import argparse
import datetime
import os
import select
import sys
import termios
import time


def open_serial_no_reset(port: str, baud: int = termios.B115200) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = baud
    attrs[5] = baud
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def main() -> int:
    parser = argparse.ArgumentParser(description="ESP32 go2_ps_controller serial logger")
    parser.add_argument("--port", default="/dev/cu.usbserial-0001")
    parser.add_argument("--duration", type=float, default=5.0, help="Capture duration in seconds (0 = indefinite)")
    parser.add_argument("--send", action="append", default=[], help="Command(s) to send after opening")
    parser.add_argument("--log-dir", default="logs", help="Directory for timestamped session logs")
    args = parser.parse_args()

    os.makedirs(args.log_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = os.path.join(args.log_dir, f"serial_{ts}.log")

    fd = open_serial_no_reset(args.port)
    start = time.monotonic()
    sent = False
    buf = b""

    with open(log_path, "w", encoding="utf-8") as log_f:
        header = f"# Session started {ts} on {args.port} @ 115200\n"
        log_f.write(header)
        sys.stdout.write(header)
        sys.stdout.flush()

        try:
            while True:
                now = time.monotonic()
                if not sent and (now - start) >= 0.4:
                    for cmd in args.send:
                        os.write(fd, (cmd + "\n").encode("utf-8"))
                        marker = f"[{datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]}] >>> {cmd}\n"
                        log_f.write(marker)
                        sys.stdout.write(marker)
                        sys.stdout.flush()
                        time.sleep(0.25)
                    sent = True

                if args.duration > 0 and (now - start) >= args.duration:
                    break

                timeout = 0.1
                if args.duration > 0:
                    timeout = min(timeout, max(0.01, args.duration - (now - start)))
                r, _, _ = select.select([fd], [], [], timeout)
                if r:
                    try:
                        chunk = os.read(fd, 4096)
                    except BlockingIOError:
                        continue
                    if not chunk:
                        continue
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        text = line.decode("utf-8", errors="replace").rstrip("\r")
                        stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
                        out = f"[{stamp}] {text}\n"
                        log_f.write(out)
                        sys.stdout.write(out)
                        sys.stdout.flush()
            if buf:
                text = buf.decode("utf-8", errors="replace").rstrip("\r")
                stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
                out = f"[{stamp}] {text}\n"
                log_f.write(out)
                sys.stdout.write(out)
                sys.stdout.flush()
        except KeyboardInterrupt:
            pass
        finally:
            os.close(fd)

    print(f"# Saved log to {log_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
