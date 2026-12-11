#!/usr/bin/env python3
"""Run multi-pass hardware SBUS loopback verification on ESP32 and save timestamped log."""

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


def read_until(fd: int, marker: str, timeout_s: float, log_f) -> tuple[bool, str]:
    deadline = time.monotonic() + timeout_s
    buf = b""
    collected = []
    found = False

    while time.monotonic() < deadline:
        remaining = max(0.01, deadline - time.monotonic())
        r, _, _ = select.select([fd], [], [], min(0.1, remaining))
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
            raw_line, buf = buf.split(b"\n", 1)
            text = raw_line.decode("utf-8", errors="replace").rstrip("\r")
            stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
            line = f"[{stamp}] {text}\n"
            log_f.write(line)
            sys.stdout.write(line)
            sys.stdout.flush()
            collected.append(text)
            if marker and marker in text:
                found = True
                return found, "\n".join(collected)

    return found, "\n".join(collected)


def send_cmd(fd: int, cmd: str, log_f) -> None:
    stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
    line = f"[{stamp}] >>> {cmd}\n"
    log_f.write(line)
    sys.stdout.write(line)
    sys.stdout.flush()
    os.write(fd, (cmd + "\n").encode("utf-8"))


def main() -> int:
    parser = argparse.ArgumentParser(description="Run ESP32 hardware SBUS loopback tests")
    parser.add_argument("--port", default="/dev/cu.usbserial-0001")
    parser.add_argument("--log-dir", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs"))
    args = parser.parse_args()

    os.makedirs(args.log_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = os.path.join(args.log_dir, f"sbus_loopback_{ts}.log")

    fd = open_serial(args.port)
    try:
        with open(log_path, "w", encoding="utf-8") as log_f:
            header = f"# Hardware SBUS Loopback Verification {ts} on {args.port}\n"
            log_f.write(header)
            sys.stdout.write(header)
            sys.stdout.flush()

            # Wait briefly for boot banner (or settle if already booted)
            read_until(fd, "Type 'help' for Serial CLI commands.", 2.5, log_f)
            time.sleep(0.2)

            # Pass 1: 1,000 consecutive frames @ 20 ms (50 Hz real Go2 cadence)
            send_cmd(fd, "sbus loopback 1000 20", log_f)
            ok1, _ = read_until(fd, "RESULT:", 35.0, log_f)
            read_until(fd, "----------", 1.0, log_f)

            # Pass 2: 1,000 consecutive frames @ 4 ms (250 Hz burst stress)
            send_cmd(fd, "sbus loopback 1000 4", log_f)
            ok2, _ = read_until(fd, "RESULT:", 15.0, log_f)
            read_until(fd, "----------", 1.0, log_f)

            # Verify final status
            send_cmd(fd, "status", log_f)
            read_until(fd, "[SBUS-HEX]", 2.0, log_f)

            footer = f"# Saved loopback verification log to {log_path} (pass1_done={ok1}, pass2_done={ok2})\n"
            log_f.write(footer)
            sys.stdout.write(footer)
            sys.stdout.flush()
            return 0 if (ok1 and ok2) else 1
    finally:
        os.close(fd)


if __name__ == "__main__":
    raise SystemExit(main())
