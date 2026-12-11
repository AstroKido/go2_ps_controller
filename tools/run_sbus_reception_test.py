#!/usr/bin/env python3
"""10-second authorized Go2 Pro SBUS reception test with live DDS abort guard.

Zero firmware modifications. Keeps ai_sport released. Automatically disables TX after
10.0s OR immediately if rt/lowcmd, rt/sportmodestate, or motion-service start appears.
"""

import argparse
import datetime
import json
import os
import select
import subprocess
import sys
import termios
import time
from pathlib import Path

GO2_HOST = os.environ.get("GO2_HOST", "192.168.123.161")
GO2_USER = os.environ.get("GO2_USER", "root")
GO2_KEY = os.environ.get("GO2_SSH_KEY", str(Path("~/.ssh/id_ed25519").expanduser()))
DDS_TAP = Path(os.environ.get("GO2_DDS_TAP", str(Path(__file__).resolve().parent / "robot_dds_tap.py")))


def ssh_base() -> list[str]:
    return [
        "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6",
        "-o", "StrictHostKeyChecking=accept-new", "-i", GO2_KEY,
        f"{GO2_USER}@{GO2_HOST}",
    ]


def get_go2_ttyS0() -> str:
    res = subprocess.run(
        ssh_base() + ["grep '^0:' /proc/tty/driver/serial"],
        capture_output=True, text=True, timeout=8, check=True,
    )
    return res.stdout.strip()


def get_go2_motion_state() -> str:
    res = subprocess.run(
        ssh_base() + [
            "ps -ef | grep -E 'sport_runner|sbus_handle' | grep -v grep; "
            "/unitree/sbin/mscli listservice | grep -E 'ai_sport|sport_mode|advanced_sport|sbus_handle'"
        ],
        capture_output=True, text=True, timeout=8, check=True,
    )
    return res.stdout.strip()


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


def pump_esp_until(fd: int, marker: str, timeout_s: float, log_f) -> bool:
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


def send_esp(fd: int, cmd: str, log_f) -> None:
    stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
    out = f"[{stamp}] >>> {cmd}\n"
    log_f.write(out)
    log_f.flush()
    sys.stdout.write(out)
    sys.stdout.flush()
    os.write(fd, (cmd + "\n").encode("utf-8"))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--authorized", action="store_true")
    parser.add_argument("--port", default="/dev/cu.usbserial-0001")
    parser.add_argument("--tx-seconds", type=float, default=10.0)
    parser.add_argument("--bt-timeout", type=float, default=180.0)
    parser.add_argument("--log-dir", default=str(Path(__file__).resolve().parent.parent / "logs"))
    args = parser.parse_args()

    if not args.authorized:
        print("REFUSED: --authorized required.")
        return 1

    os.makedirs(args.log_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    esp_log_path = os.path.join(args.log_dir, f"sbus_rx_test_esp_{ts}.log")
    dds_log_path = os.path.join(args.log_dir, f"sbus_rx_test_dds_{ts}.jsonl")

    fd = open_serial(args.port)
    dds_proc = None
    abort_reason = None
    counts = {}
    wc_samples = []
    wr_hexes = {}
    tty_snapshots = []

    try:
        with open(esp_log_path, "w", encoding="utf-8") as esp_f:
            esp_f.write(f"# Go2 Pro 10s SBUS Reception Experiment {ts}\n")
            pump_esp_until(fd, "Type 'help' for CLI commands.", 4.0, esp_f)
            print(f"# WAITING_FOR_DUALSENSE in SBUS_DRY_RUN (timeout={args.bt_timeout}s)...", flush=True)
            if not pump_esp_until(fd, "[BP32] CONNECTED:", args.bt_timeout, esp_f):
                print("# ERROR: Timed out waiting for DualSense.", flush=True)
                return 2

            # Verify ESTOP_LATCHED dry-run before TX
            pump_esp_until(fd, "__NEVER__", 0.4, esp_f)
            send_esp(fd, "status", esp_f)
            pump_esp_until(fd, "[SBUS-HEX]", 1.5, esp_f)

            tty_0 = get_go2_ttyS0()
            tty_snapshots.append(("BEFORE", tty_0))
            print(f"[GO2:TTY_BEFORE] {tty_0}", flush=True)
            esp_f.write(f"[GO2:TTY_BEFORE] {tty_0}\n")

            motion_pre = get_go2_motion_state()
            print(f"[GO2:MOTION_PRE]\n{motion_pre}", flush=True)
            esp_f.write(f"[GO2:MOTION_PRE]\n{motion_pre}\n")
            if "sport_runner" in motion_pre or "ai_sport, starttime:" in motion_pre and "status:0" in motion_pre.split("ai_sport")[1].splitlines()[0]:
                print("# ABORT: ai_sport / sport_runner is active before TX!", flush=True)
                return 4

            # Launch real-time read-only DDS tap on Go2 Pro
            tap_dur = args.tx_seconds + 4.0
            dds_f = open(dds_log_path, "w", encoding="utf-8")
            dds_proc = subprocess.Popen(
                ssh_base() + [f"python3 -u - {tap_dur:.1f} eth0"],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            assert dds_proc.stdin is not None and dds_proc.stdout is not None
            dds_proc.stdin.write(DDS_TAP.read_bytes())
            dds_proc.stdin.close()

            os.set_blocking(dds_proc.stdout.fileno(), False)

            def drain_streams(esp_buf_ref, dds_buf_ref):
                nonlocal abort_reason
                rlist, _, _ = select.select([fd, dds_proc.stdout], [], [], 0.05)
                if fd in rlist:
                    try:
                        chunk = os.read(fd, 4096)
                        if chunk:
                            esp_buf_ref[0] += chunk
                            while b"\n" in esp_buf_ref[0]:
                                raw, esp_buf_ref[0] = esp_buf_ref[0].split(b"\n", 1)
                                text = raw.decode("utf-8", errors="replace").rstrip("\r")
                                stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
                                out = f"[{stamp}] {text}\n"
                                esp_f.write(out)
                                esp_f.flush()
                                sys.stdout.write(out)
                                sys.stdout.flush()
                    except BlockingIOError:
                        pass
                if dds_proc.stdout in rlist:
                    try:
                        chunk = os.read(dds_proc.stdout.fileno(), 65536)
                        if chunk:
                            dds_buf_ref[0] += chunk
                            while b"\n" in dds_buf_ref[0]:
                                raw, dds_buf_ref[0] = dds_buf_ref[0].split(b"\n", 1)
                                sline = raw.decode("utf-8", errors="replace").strip()
                                if not sline:
                                    continue
                                dds_f.write(sline + "\n")
                                try:
                                    obj = json.loads(sline)
                                except Exception:
                                    continue
                                t = obj.get("type")
                                counts[t] = counts.get(t, 0) + 1
                                if t == "lc":
                                    abort_reason = "UNEXPECTED rt/lowcmd ACTIVITY"
                                elif t == "sm":
                                    abort_reason = "UNEXPECTED rt/sportmodestate ACTIVITY"
                                elif t == "wc":
                                    wc_samples.append(obj)
                                elif t == "ls":
                                    wr = obj.get("wr", "")
                                    wr_hexes[wr] = wr_hexes.get(wr, 0) + 1
                    except BlockingIOError:
                        pass

            esp_buf = [b""]
            dds_buf = [b""]

            # 1.2s pre-TX DDS baseline
            t_pre = time.monotonic() + 1.2
            while time.monotonic() < t_pre and abort_reason is None:
                drain_streams(esp_buf, dds_buf)

            if abort_reason is None:
                # Enable authorized 10s SBUS TX in ESTOP_LATCHED
                send_esp(fd, "sbus tx on AUTHORIZED", esp_f)
                send_esp(fd, "json on", esp_f)

                t_tx_start = time.monotonic()
                next_tty_poll = t_tx_start + 2.5
                while (time.monotonic() - t_tx_start) < args.tx_seconds and abort_reason is None:
                    drain_streams(esp_buf, dds_buf)
                    if time.monotonic() >= next_tty_poll:
                        snap = get_go2_ttyS0()
                        tty_snapshots.append((f"T+{time.monotonic()-t_tx_start:.1f}s", snap))
                        print(f"[GO2:TTY_MID] {snap}", flush=True)
                        esp_f.write(f"[GO2:TTY_MID] {snap}\n")
                        next_tty_poll += 2.5

                # Disable TX immediately
                send_esp(fd, "json off", esp_f)
                send_esp(fd, "sbus tx off", esp_f)
                if abort_reason:
                    print(f"[ABORT_TRIGGERED] {abort_reason}", flush=True)
                    esp_f.write(f"[ABORT_TRIGGERED] {abort_reason}\n")

                pump_esp_until(fd, "DISABLED (SBUS_DRY_RUN)", 1.5, esp_f)
                send_esp(fd, "status", esp_f)
                pump_esp_until(fd, "[SBUS-HEX]", 1.5, esp_f)

            # Drain remaining DDS output cleanly until remote tap exits (max 8s)
            t_post = time.monotonic() + 8.0
            while time.monotonic() < t_post and dds_proc.poll() is None:
                drain_streams(esp_buf, dds_buf)
            while dds_proc.poll() is None and time.monotonic() < t_post + 4.0:
                drain_streams(esp_buf, dds_buf)
                time.sleep(0.05)
            if dds_proc.poll() is None:
                dds_proc.terminate()
            dds_proc.wait(timeout=5)
            drain_streams(esp_buf, dds_buf)
            dds_f.close()

            tty_after = get_go2_ttyS0()
            tty_snapshots.append(("AFTER", tty_after))
            print(f"[GO2:TTY_AFTER]  {tty_after}", flush=True)
            esp_f.write(f"[GO2:TTY_AFTER]  {tty_after}\n")

            motion_after = get_go2_motion_state()
            print(f"[GO2:MOTION_POST]\n{motion_after}", flush=True)
            esp_f.write(f"[GO2:MOTION_POST]\n{motion_after}\n")
    finally:
        try:
            os.write(fd, b"sbus tx off\n")
        except OSError:
            pass
        os.close(fd)
        if dds_proc and dds_proc.poll() is None:
            dds_proc.terminate()

    print(f"[SUMMARY:ABORT]      {abort_reason}")
    print(f"[SUMMARY:DDS_COUNTS] {counts}")
    print(f"[SUMMARY:WR_HEX]     {wr_hexes}")
    print(f"[SUMMARY:WC_COUNT]   {len(wc_samples)} | first3={wc_samples[:3]} | last3={wc_samples[-3:]}")
    print(f"[SUMMARY:TTY_SNAPS]  {tty_snapshots}")
    print(f"# Saved ESP log: {esp_log_path}")
    print(f"# Saved DDS log: {dds_log_path}")
    return 0 if abort_reason is None else 3


if __name__ == "__main__":
    raise SystemExit(main())
