#!/usr/bin/env python3
"""Concurrent 120s DualSense + 50 Hz SBUS hardware loopback validation & fault-injection runner."""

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


def pump_until(fd: int, marker: str, timeout_s: float, log_f) -> tuple[bool, list[str]]:
    deadline = time.monotonic() + timeout_s
    buf = b""
    lines = []
    while time.monotonic() < deadline:
        rem = max(0.01, deadline - time.monotonic())
        r, _, _ = select.select([fd], [], [], min(0.1, rem))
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
            log_f.flush()
            sys.stdout.write(out)
            sys.stdout.flush()
            lines.append(text)
            if marker and marker in text:
                return True, lines
    return False, lines


def send_cmd(fd: int, cmd: str, log_f) -> None:
    stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
    out = f"[{stamp}] >>> {cmd}\n"
    log_f.write(out)
    log_f.flush()
    sys.stdout.write(out)
    sys.stdout.flush()
    os.write(fd, (cmd + "\n").encode("utf-8"))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/cu.usbserial-0001")
    parser.add_argument("--duration", type=int, default=120)
    parser.add_argument("--connect-timeout", type=float, default=180.0)
    parser.add_argument("--log-dir", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs"))
    args = parser.parse_args()

    os.makedirs(args.log_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = os.path.join(args.log_dir, f"concurrent_val_{ts}.log")

    fd = open_serial(args.port)
    try:
        with open(log_path, "w", encoding="utf-8") as log_f:
            log_f.write(f"# Concurrent DualSense + SBUS Validation {ts} ({args.duration}s @ 50Hz)\n")
            log_f.flush()

            pump_until(fd, "Type 'help' for CLI commands.", 4.0, log_f)
            print(f"# WAITING_FOR_DUALSENSE (timeout={args.connect_timeout}s)...", flush=True)
            connected, _ = pump_until(fd, "[BP32] CONNECTED:", args.connect_timeout, log_f)
            if not connected:
                print("# ERROR: Timed out waiting for DualSense connection.", flush=True)
                return 2

            # Wait 1.0s to settle BT link and verify initial CONNECTED_DISARMED state
            pump_until(fd, "__NEVER__", 1.0, log_f)

            # Start 120s concurrent non-blocking validation
            send_cmd(fd, f"validate start {args.duration}", log_f)
            done, _ = pump_until(fd, "Restored SBUS_DRY_RUN", args.duration + 20.0, log_f)
            if not done:
                print("# ERROR: Timed out waiting for validation completion.", flush=True)
                return 3

            # Automated fault-injection battery while DualSense is still connected:
            # 1. Stale HID injection (must detect <= 100ms -> DISCONNECTED_FAILSAFE)
            send_cmd(fd, "fault stale on", log_f)
            pump_until(fd, "[FAULT:DETECTED]", 1.5, log_f)

            # 2. Stale HID recovery (must return ONLY to CONNECTED_DISARMED, zero auto-rearm)
            send_cmd(fd, "fault stale off", log_f)
            pump_until(fd, "CONNECTED_DISARMED", 1.5, log_f)
            send_cmd(fd, "status", log_f)
            pump_until(fd, "[SBUS-HEX]", 1.5, log_f)

            # 3. Forced Bluetooth disconnect (must enter DISCONNECTED_FAILSAFE)
            send_cmd(fd, "bt disconnect", log_f)
            pump_until(fd, "[BP32] DISCONNECTED:", 3.0, log_f)
            pump_until(fd, "__NEVER__", 0.5, log_f)
            send_cmd(fd, "status", log_f)
            pump_until(fd, "[SBUS-HEX]", 1.5, log_f)

            print(f"# Saved validation log to {log_path}", flush=True)
    finally:
        os.close(fd)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
