#!/usr/bin/env python3
"""Pre-integration ESP32 regression: selftest, 5s 50 Hz scheduler/SBUS check, reboot & BT check."""

import argparse
import datetime
import os
import select
import sys
import termios
import time


def open_serial(port: str) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def read_for(fd: int, duration_s: float, log_f, stop_on=None) -> tuple[bool, list[str]]:
    deadline = time.monotonic() + duration_s
    buf = b""
    lines = []
    while time.monotonic() < deadline:
        r, _, _ = select.select([fd], [], [], min(0.05, max(0.01, deadline - time.monotonic())))
        if not r:
            continue
        try:
            chunk = os.read(fd, 4096)
        except BlockingIOError:
            continue
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            text = raw.decode("utf-8", errors="replace").rstrip("\r")
            stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
            out = f"[{stamp}] {text}\n"
            log_f.write(out)
            sys.stdout.write(out)
            sys.stdout.flush()
            lines.append(text)
            if stop_on and stop_on in text:
                return True, lines
    return False, lines


def send(fd: int, cmd: str, log_f) -> None:
    stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
    out = f"[{stamp}] >>> {cmd}\n"
    log_f.write(out)
    sys.stdout.write(out)
    sys.stdout.flush()
    os.write(fd, (cmd + "\n").encode("utf-8"))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/cu.usbserial-0001")
    parser.add_argument("--log-dir", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs"))
    args = parser.parse_args()

    os.makedirs(args.log_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = os.path.join(args.log_dir, f"preint_sched_reboot_{ts}.log")

    fd = open_serial(args.port)
    try:
        with open(log_path, "w", encoding="utf-8") as log_f:
            read_for(fd, 2.5, log_f, "Type 'help' for CLI commands.")
            send(fd, "selftest", log_f)
            read_for(fd, 1.5, log_f, "[SELFTEST] Complete:")

            send(fd, "validate start 5", log_f)
            read_for(fd, 8.0, log_f, "Restored SBUS_DRY_RUN")

            send(fd, "reboot", log_f)
            read_for(fd, 3.0, log_f, "Type 'help' for CLI commands.")
            send(fd, "status", log_f)
            read_for(fd, 1.0, log_f, "[SBUS-HEX]")

            print(f"# Saved log to {log_path}")
    finally:
        os.close(fd)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
