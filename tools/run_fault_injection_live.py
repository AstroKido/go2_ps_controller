#!/usr/bin/env python3
"""Live safety fault-injection verification: clean stale HID, physical power-off, reconnect, reboot."""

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
        r, _, _ = select.select([fd], [], [], min(0.05, rem))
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
    parser.add_argument("--log-dir", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs"))
    parser.add_argument("--wait-timeout", type=float, default=120.0)
    args = parser.parse_args()

    os.makedirs(args.log_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = os.path.join(args.log_dir, f"fault_injection_live_{ts}.log")

    fd = open_serial(args.port)
    try:
        with open(log_path, "w", encoding="utf-8") as log_f:
            log_f.write(f"# Live Fault Injection Verification {ts}\n")
            pump_until(fd, "Type 'help' for CLI commands.", 4.0, log_f)

            print("# STEP 1: Waiting for DualSense connect...", flush=True)
            ok, _ = pump_until(fd, "[BP32] CONNECTED:", args.wait_timeout, log_f)
            if not ok:
                return 2
            pump_until(fd, "__NEVER__", 0.8, log_f)

            # Check initial status (freshness < 30 ms, CONNECTED_DISARMED)
            send_cmd(fd, "status", log_f)
            pump_until(fd, "[SBUS-HEX]", 1.5, log_f)

            # Clean stale HID fault injection from fresh CONNECTED_DISARMED
            print("# STEP 2: Injecting stale HID fault from steady state...", flush=True)
            send_cmd(fd, "fault stale on", log_f)
            pump_until(fd, "[FAULT:DETECTED]", 1.5, log_f)

            # Recovery -> must return to CONNECTED_DISARMED only (never armed)
            send_cmd(fd, "fault stale off", log_f)
            pump_until(fd, "CONNECTED_DISARMED", 1.5, log_f)
            send_cmd(fd, "status", log_f)
            pump_until(fd, "[SBUS-HEX]", 1.5, log_f)

            # Physical power-off test
            print("# STEP 3: Waiting for physical DualSense power-off (hold PS ~10s)...", flush=True)
            ok_off, _ = pump_until(fd, "[BP32] DISCONNECTED:", args.wait_timeout, log_f)
            if not ok_off:
                return 3
            pump_until(fd, "__NEVER__", 0.4, log_f)
            send_cmd(fd, "status", log_f)
            pump_until(fd, "[SBUS-HEX]", 1.5, log_f)

            # Physical reconnection test
            print("# STEP 4: Waiting for physical DualSense reconnection (press PS)...", flush=True)
            ok_re, _ = pump_until(fd, "[BP32] CONNECTED:", args.wait_timeout, log_f)
            if not ok_re:
                return 4
            pump_until(fd, "__NEVER__", 0.5, log_f)
            send_cmd(fd, "status", log_f)
            pump_until(fd, "[SBUS-HEX]", 1.5, log_f)

            # Clean ESP32 reboot test
            print("# STEP 5: Testing clean ESP32 reboot...", flush=True)
            send_cmd(fd, "reboot", log_f)
            pump_until(fd, "Type 'help' for CLI commands.", 4.0, log_f)
            send_cmd(fd, "status", log_f)
            pump_until(fd, "[SBUS-HEX]", 1.5, log_f)

            print(f"# Saved fault-injection log to {log_path}", flush=True)
    finally:
        os.close(fd)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
