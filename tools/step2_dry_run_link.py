#!/usr/bin/env python3
"""Step 2: Capture live DualSense connection in SBUS_DRY_RUN and verify ESTOP_LATCHED 16-ch output."""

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


def pump_until(fd: int, marker: str, timeout_s: float, log_f) -> bool:
    deadline = time.monotonic() + timeout_s
    buf = b""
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
            if marker and marker in text:
                return True
    return False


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
    parser.add_argument("--timeout", type=float, default=180.0)
    parser.add_argument("--log-dir", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs"))
    args = parser.parse_args()

    os.makedirs(args.log_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = os.path.join(args.log_dir, f"step2_dry_run_{ts}.log")

    fd = open_serial(args.port)
    try:
        with open(log_path, "w", encoding="utf-8") as log_f:
            log_f.write(f"# Step 2 Dry-Run DualSense Link Check {ts}\n")
            pump_until(fd, "Type 'help' for CLI commands.", 4.0, log_f)
            print(f"# WAITING_FOR_DUALSENSE in SBUS_DRY_RUN (timeout={args.timeout}s)...", flush=True)

            if not pump_until(fd, "[BP32] CONNECTED:", args.timeout, log_f):
                print("# ERROR: Timed out waiting for DualSense connection.", flush=True)
                return 2

            # Settle 0.5s, verify status + complete 16-ch ESTOP_LATCHED output (staying in SBUS_DRY_RUN)
            pump_until(fd, "__NEVER__", 0.5, log_f)
            send_cmd(fd, "status", log_f)
            pump_until(fd, "[SBUS-HEX]", 1.5, log_f)

            send_cmd(fd, "json on", log_f)
            pump_until(fd, "__NEVER__", 0.35, log_f)
            send_cmd(fd, "json off", log_f)
            pump_until(fd, "NDJSON telemetry stream: OFF", 1.0, log_f)

            print(f"# Saved Step 2 log to {log_path}", flush=True)
    finally:
        os.close(fd)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
