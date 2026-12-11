#!/usr/bin/env python3
"""Minimum bounded Go2 Pro Step 2 SBUS decoding & DDS forwarding validation.

Proves end-to-end decoding by sbus_handle while ai_sport remains released:
  1. Pre-check: verifies motion isolation and zero DDS subscribers on rt/api/sport/request.
  2. Authorized bounded live TX:
     - ESTOP_LATCHED baseline (zero DDS publications)
     - DualSense Options -> Options (UNLOCK_START: CH5=992, CH13=1792) -> rt/api/sport/request api_id=1002
     - DualSense L1 + brief stick deflect -> nonzero rt/wirelesscontroller
     - Center stick / release L1 -> zero-value rt/wirelesscontroller ([0,0,0,0])
     - Circle (E-STOP) + automatic sbus tx off -> SBUS_DRY_RUN restored
  3. Optional --teardown-reset-lock mode: restarts only sbus_handle via mscli and verifies
     fresh PID, /dev/ttyS0 FD, ai_sport still disabled, and zero DDS activity (boot lock restored).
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


def run_ssh(cmd: str, timeout: float = 10.0) -> str:
    res = subprocess.run(ssh_base() + [cmd], capture_output=True, text=True, timeout=timeout, check=True)
    return res.stdout.strip()


def get_go2_ttyS0() -> str:
    return run_ssh("grep '^0:' /proc/tty/driver/serial")


def get_go2_motion_state() -> str:
    return run_ssh(
        "ps -ef | grep -E 'sport_runner|sbus_handle' | grep -v grep; "
        "/unitree/sbin/mscli listservice | grep -E 'ai_sport|sport_mode|advanced_sport|obstacles_avoid|sbus_handle'"
    )


def get_sbus_handle_info() -> dict:
    out = run_ssh(
        "pid=$(cat /unitree/var/run/sbus_handle.pid 2>/dev/null || true); "
        "echo \"PID=$pid\"; "
        "if [ -n \"$pid\" ] && [ -d \"/proc/$pid/fd\" ]; then ls -l /proc/$pid/fd/3; fi; "
        "/unitree/sbin/mscli getservice sbus_handle"
    )
    info = {"raw": out, "pid": None, "tty_fd3": False, "alive": False}
    for line in out.splitlines():
        if line.startswith("PID="):
            val = line.split("=", 1)[1].strip()
            if val.isdigit():
                info["pid"] = int(val)
        if "/dev/ttyS0" in line:
            info["tty_fd3"] = True
        if "status:0" in line:
            info["alive"] = True
    return info


def check_zero_sport_request_subscribers() -> tuple[bool, str]:
    py = (
        "import time\n"
        "from cyclonedds.domain import DomainParticipant\n"
        "from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsSubscription, BuiltinTopicDcpsPublication\n"
        "dp = DomainParticipant(0)\n"
        "rs = BuiltinDataReader(dp, BuiltinTopicDcpsSubscription)\n"
        "rp = BuiltinDataReader(dp, BuiltinTopicDcpsPublication)\n"
        "time.sleep(0.5)\n"
        "subs = [s.topic_name for s in rs.take(200)]\n"
        "pubs = [p.topic_name for p in rp.take(200)]\n"
        "sport_subs = subs.count('rt/api/sport/request')\n"
        "lowcmd_pubs = pubs.count('rt/lowcmd')\n"
        "sm_pubs = pubs.count('rt/sportmodestate')\n"
        "print(f'sport_req_subs={sport_subs} lowcmd_pubs={lowcmd_pubs} sportmodestate_pubs={sm_pubs}')\n"
    )
    out = run_ssh(f"PYTHONPATH=/unitree/module/pet_go python3 -c \"{py}\"")
    ok = ("sport_req_subs=0" in out) and ("lowcmd_pubs=0" in out) and ("sm_pubs=0" in out or "sportmodestate_pubs=0" in out)
    return ok, out


def motion_services_disabled(motion_txt: str) -> bool:
    if "sport_runner" in motion_txt:
        return False
    for svc in ("ai_sport", "sport_mode", "advanced_sport"):
        for line in motion_txt.splitlines():
            if f"name:{svc}," in line:
                if "status:1" not in line or "enable:0" not in line:
                    return False
    return True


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
            if log_f:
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
    if log_f:
        log_f.write(out)
        log_f.flush()
    sys.stdout.write(out)
    sys.stdout.flush()
    os.write(fd, (cmd + "\n").encode("utf-8"))


def run_teardown(port: str, prev_pid: int | None) -> int:
    print("=== Step 9 Teardown: Reset & Verify Stock sbus_handle Boot Lock ===")
    fd = open_serial(port)
    try:
        send_esp(fd, "sbus tx off", None)
        send_esp(fd, "estop", None)
        pump_esp_until(fd, "DISABLED (SBUS_DRY_RUN)", 1.5, None)
        send_esp(fd, "status", None)
        pump_esp_until(fd, "[SBUS-HEX]", 1.5, None)
    finally:
        os.close(fd)

    motion_pre = get_go2_motion_state()
    if not motion_services_disabled(motion_pre):
        print(f"ABORT: Motion services are not disabled before teardown:\n{motion_pre}")
        return 2

    before = get_sbus_handle_info()
    print(f"[TEARDOWN:BEFORE] pid={before['pid']} alive={before['alive']} fd3_ttyS0={before['tty_fd3']}")

    res_out = run_ssh("/unitree/sbin/mscli restartservice sbus_handle", timeout=12.0)
    print(f"[TEARDOWN:RESTART] {res_out}")
    time.sleep(1.5)

    after = get_sbus_handle_info()
    print(f"[TEARDOWN:AFTER]  pid={after['pid']} alive={after['alive']} fd3_ttyS0={after['tty_fd3']}")

    # 2.5s read-only DDS silence check confirming stock boot lock is active
    tap = subprocess.run(
        ssh_base() + ["python3 -u - 2.5 eth0"],
        input=DDS_TAP.read_bytes(),
        capture_output=True,
        timeout=15.0,
    )
    dds_lines = [json.loads(l) for l in tap.stdout.decode("utf-8", errors="replace").splitlines() if l.strip().startswith("{")]
    end_meta = [m for m in dds_lines if m.get("type") == "meta" and m.get("event") == "end"]
    counts = end_meta[-1].get("counts", {}) if end_meta else {}
    motion_post = get_go2_motion_state()

    pid_changed = after["pid"] is not None and (after["pid"] != before["pid"]) and (prev_pid is None or after["pid"] != prev_pid)
    silent_ok = counts.get("wc", 1) == 0 and counts.get("lc", 1) == 0 and counts.get("sm", 1) == 0
    sport_req_msgs = [
        m for m in dds_lines
        if m.get("type") == "api" and m.get("topic") == "rt/api/sport/request" and m.get("api_id") != 1034
    ]
    isolated_ok = motion_services_disabled(motion_post)

    print(f"[TEARDOWN:DDS_2.5S] counts={counts} sport_req={len(sport_req_msgs)}")
    print(f"[TEARDOWN:MOTION_POST]\n{motion_post}")
    passed = after["alive"] and after["tty_fd3"] and pid_changed and silent_ok and (len(sport_req_msgs) == 0) and isolated_ok
    print(f"[TEARDOWN:RESULT] {'PASS' if passed else 'FAIL'} (pid_changed={pid_changed}, silent_ok={silent_ok}, isolated={isolated_ok})")
    return 0 if passed else 3


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--authorized", action="store_true")
    parser.add_argument("--teardown-reset-lock", action="store_true")
    parser.add_argument("--prev-pid", type=int, default=None)
    parser.add_argument("--port", default="/dev/cu.usbserial-0001")
    parser.add_argument("--tx-seconds", type=float, default=60.0)
    parser.add_argument("--bt-timeout", type=float, default=180.0)
    parser.add_argument("--log-dir", default=str(Path(__file__).resolve().parent.parent / "logs"))
    args = parser.parse_args()

    if args.teardown_reset_lock:
        return run_teardown(args.port, args.prev_pid)

    if not args.authorized:
        print("REFUSED: Explicit human authorization (--authorized) required after confirming mechanical containment and independent stopping.")
        return 1

    os.makedirs(args.log_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    esp_log_path = os.path.join(args.log_dir, f"sbus_decode_test_esp_{ts}.log")
    dds_log_path = os.path.join(args.log_dir, f"sbus_decode_test_dds_{ts}.jsonl")

    fd = open_serial(args.port)
    dds_proc = None
    abort_reason = None
    counts = {}
    sport_reqs = []
    wc_samples = []
    wc_nonzero = []
    wc_zero_after_nonzero = []
    saw_nonzero = False
    tty_snapshots = []

    try:
        with open(esp_log_path, "w", encoding="utf-8") as esp_f:
            esp_f.write(f"# Go2 Pro Step 2 Bounded SBUS Decoding Test {ts}\n")
            pump_esp_until(fd, "Type 'help' for CLI commands.", 4.0, esp_f)
            print(f"# WAITING_FOR_DUALSENSE in SBUS_DRY_RUN (timeout={args.bt_timeout}s)...", flush=True)
            if not pump_esp_until(fd, "[BP32] CONNECTED:", args.bt_timeout, esp_f):
                print("# ERROR: Timed out waiting for DualSense.", flush=True)
                return 2

            pump_esp_until(fd, "__NEVER__", 0.4, esp_f)
            send_esp(fd, "status", esp_f)
            pump_esp_until(fd, "[SBUS-HEX]", 1.5, esp_f)

            tty_before = get_go2_ttyS0()
            tty_snapshots.append(("BEFORE", tty_before))
            motion_pre = get_go2_motion_state()
            subs_ok, subs_info = check_zero_sport_request_subscribers()
            sbus_pre = get_sbus_handle_info()

            print(f"[GO2:TTY_BEFORE]  {tty_before}", flush=True)
            print(f"[GO2:SBUS_HANDLE] pid={sbus_pre['pid']} alive={sbus_pre['alive']} fd3_ttyS0={sbus_pre['tty_fd3']}", flush=True)
            print(f"[GO2:DDS_SUBS]    {subs_info}", flush=True)
            print(f"[GO2:MOTION_PRE]\n{motion_pre}", flush=True)

            if not motion_services_disabled(motion_pre) or not subs_ok:
                print("# ABORT: Motion isolation or zero sport/request subscriber check FAILED!", flush=True)
                return 4

            tap_dur = args.tx_seconds + 5.0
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

            saw_estop_return = [False]

            def drain_streams(esp_buf_ref, dds_buf_ref):
                nonlocal abort_reason, saw_nonzero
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
                                if saw_nonzero and wc_zero_after_nonzero and '"action":"DAMP"' in text:
                                    saw_estop_return[0] = True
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
                                elif t == "api" and obj.get("topic") == "rt/api/sport/request":
                                    sport_reqs.append(obj)
                                    print(f"\n[DDS:SPORT_REQ] api_id={obj.get('api_id')} param={obj.get('param')}", flush=True)
                                elif t == "wc":
                                    wc_samples.append(obj)
                                    mag = abs(obj.get("lx", 0.0)) + abs(obj.get("ly", 0.0)) + abs(obj.get("rx", 0.0)) + abs(obj.get("ry", 0.0))
                                    if mag > 0.001:
                                        saw_nonzero = True
                                        wc_nonzero.append(obj)
                                        if len(wc_nonzero) <= 3:
                                            print(f"\n[DDS:WC_NONZERO] {obj}", flush=True)
                                    elif saw_nonzero:
                                        wc_zero_after_nonzero.append(obj)
                                        print(f"\n[DDS:WC_ZERO_RETURN] {obj}", flush=True)
                    except BlockingIOError:
                        pass

            esp_buf = [b""]
            dds_buf = [b""]

            t_pre = time.monotonic() + 1.2
            while time.monotonic() < t_pre and abort_reason is None:
                drain_streams(esp_buf, dds_buf)

            if abort_reason is None:
                send_esp(fd, "sbus tx on AUTHORIZED", esp_f)
                send_esp(fd, "json on", esp_f)
                print("\n>>> OPERATOR ACTION SEQUENCE (within window):", flush=True)
                print("    1. Tap Options ONCE (unlatch -> CONNECTED_DISARMED)", flush=True)
                print("    2. Tap Options AGAIN (ARMED_IDLE + UNLOCK_START CH5=992, CH13=1792 -> expect api_id=1002)", flush=True)
                print("    3. Hold L1 + deflect Left Stick forward ~0.5s, then center stick & release L1", flush=True)
                print("    4. Tap Circle (E-STOP -> ESTOP_LATCHED)\n", flush=True)

                t_tx_start = time.monotonic()
                while (time.monotonic() - t_tx_start) < args.tx_seconds and abort_reason is None:
                    drain_streams(esp_buf, dds_buf)
                    if saw_estop_return[0]:
                        time.sleep(0.3)
                        drain_streams(esp_buf, dds_buf)
                        break

                send_esp(fd, "json off", esp_f)
                send_esp(fd, "sbus tx off", esp_f)
                if abort_reason:
                    send_esp(fd, "estop", esp_f)
                    print(f"[ABORT_TRIGGERED] {abort_reason}", flush=True)

                pump_esp_until(fd, "DISABLED (SBUS_DRY_RUN)", 1.5, esp_f)
                send_esp(fd, "status", esp_f)
                pump_esp_until(fd, "[SBUS-HEX]", 1.5, esp_f)

            t_post = time.monotonic() + 7.0
            while time.monotonic() < t_post and dds_proc.poll() is None:
                drain_streams(esp_buf, dds_buf)
            if dds_proc.poll() is None:
                dds_proc.terminate()
            dds_proc.wait(timeout=5)
            drain_streams(esp_buf, dds_buf)
            dds_f.close()

            tty_after = get_go2_ttyS0()
            tty_snapshots.append(("AFTER", tty_after))
            motion_post = get_go2_motion_state()
            print(f"[GO2:TTY_AFTER]  {tty_after}", flush=True)
            print(f"[GO2:MOTION_POST]\n{motion_post}", flush=True)
    finally:
        try:
            os.write(fd, b"sbus tx off\n")
        except OSError:
            pass
        os.close(fd)
        if dds_proc and dds_proc.poll() is None:
            dds_proc.terminate()

    has_bal = any(r.get("api_id") == 1002 for r in sport_reqs)
    decode_pass = (abort_reason is None) and has_bal and (len(wc_nonzero) > 0) and (len(wc_zero_after_nonzero) > 0)
    print("\n================ STEP 2 DECODE SUMMARY ================")
    print(f"ABORT:              {abort_reason}")
    print(f"DDS_COUNTS:         {counts}")
    print(f"SPORT_REQUESTS:     {[(r.get('api_id'), r.get('param')) for r in sport_reqs]}")
    print(f"WC_NONZERO_COUNT:   {len(wc_nonzero)} sample={wc_nonzero[0] if wc_nonzero else None}")
    print(f"WC_ZERO_RET_COUNT:  {len(wc_zero_after_nonzero)} sample={wc_zero_after_nonzero[0] if wc_zero_after_nonzero else None}")
    print(f"TTY_SNAPSHOTS:      {tty_snapshots}")
    print(f"STEP2_RESULT:       {'PASS' if decode_pass else 'FAIL'}")
    print(f"ESP_LOG:            {esp_log_path}")
    print(f"DDS_LOG:            {dds_log_path}")
    return 0 if decode_pass else 3


if __name__ == "__main__":
    raise SystemExit(main())
