#!/usr/bin/env python3
"""Step 3B physical single-action button-mapping test harness (ai_sport active, NO walking).

Executes and monitors ONE action stage at a time before proceeding:
  - balance_unlock : Options -> Options (UNLOCK_START -> api_id=1002 BalanceStand)
  - stop_move      : Options -> Options -> Cross (zero-speed STOP_MOVE check)
  - damp           : Options -> Options -> Circle (api_id=1001 Damp physical actuation check)
  - posture_toggle : Options -> Options -> D-pad Up (single CH8 stateful toggle 1004/1005)

Note: Only D-pad Up is mapped as a single stateful CH8 posture toggle
(StandUp 1004 <-> StandDown 1005); D-pad Down is unassigned. Use StandDown
as the normal resting and shutdown posture.
Also note: Step 3B validates button actuation only; emergency-stop and disconnect
protection require separate safety tests.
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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_step3a_isolated_dds import is_known_readonly_poll  # noqa: E402

GO2_HOST = os.environ.get("GO2_HOST", "192.168.123.161")
GO2_USER = os.environ.get("GO2_USER", "root")
GO2_KEY = os.environ.get("GO2_SSH_KEY", str(Path("~/.ssh/id_ed25519").expanduser()))
DDS_TAP = Path(os.environ.get("GO2_DDS_TAP", str(Path(__file__).resolve().parent / "robot_dds_tap.py")))

MAX_TILT_RAD = 0.45  # ~25.8 deg safety tilt abort threshold
ALLOWED_STEP3B_APIS = {1001, 1002, 1004, 1005}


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


def get_go2_service_state() -> str:
    return run_ssh(
        "ps -ef | grep -E 'sport_runner|sbus_handle' | grep -v grep; "
        "/unitree/sbin/mscli listservice | grep -E 'ai_sport|sport_mode|advanced_sport|obstacles_avoid|sbus_handle'"
    )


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


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--authorized", action="store_true")
    parser.add_argument(
        "--stage",
        choices=["balance_unlock", "stop_move", "damp", "posture_toggle"],
        default="balance_unlock",
    )
    parser.add_argument("--port", default="/dev/cu.usbserial-0001")
    parser.add_argument("--tx-seconds", type=float, default=45.0)
    parser.add_argument("--bt-timeout", type=float, default=180.0)
    parser.add_argument("--log-dir", default=str(Path(__file__).resolve().parent.parent / "logs"))
    args = parser.parse_args()

    if not args.authorized:
        print("REFUSED: Explicit human authorization (--authorized) required before enabling SBUS TX with ai_sport active.")
        return 1

    os.makedirs(args.log_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    esp_log_path = os.path.join(args.log_dir, f"step3b_{args.stage}_esp_{ts}.log")
    dds_log_path = os.path.join(args.log_dir, f"step3b_{args.stage}_dds_{ts}.jsonl")

    fd = open_serial(args.port)
    dds_proc = None
    abort_reason = None
    counts = {}
    sbus_sport_reqs = []
    unexpected_apis = []
    readonly_polls = {"sport_1034": 0, "obstacles_avoid_1002": 0}
    wc_events = []
    sm_first = None
    sm_last = None
    ls_first = None
    ls_last = None
    max_sm_speed = 0.0
    tty_snapshots = []
    stage_done_at = None

    try:
        with open(esp_log_path, "w", encoding="utf-8") as esp_f:
            esp_f.write(f"# Go2 Pro Step 3 Button Test ({args.stage}) {ts}\n")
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
            svc_pre = get_go2_service_state()
            print(f"[GO2:TTY_BEFORE] {tty_before}", flush=True)
            print(f"[GO2:SVC_PRE]\n{svc_pre}", flush=True)
            if "sport_runner" not in svc_pre:
                print("# ABORT: sport_runner (ai_sport) is not running!", flush=True)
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

            saw_target_esp = False
            last_sm_mode = None

            def drain_streams(esp_buf_ref, dds_buf_ref):
                nonlocal abort_reason, sm_first, sm_last, ls_first, ls_last, max_sm_speed, stage_done_at, saw_target_esp, last_sm_mode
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
                                if '"state":"ARMED_ACTIVE"' in text or '"deadman":true' in text:
                                    abort_reason = "WALKING/DEADMAN PROHIBITED IN STEP 3B"
                                if args.stage == "stop_move" and '"action":"STOP_MOVE"' in text and '"state":"ARMED_IDLE"' in text:
                                    saw_target_esp = True
                                    if stage_done_at is None:
                                        stage_done_at = time.monotonic() + 2.0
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
                                if t == "api":
                                    topic = obj.get("topic")
                                    api_id = obj.get("api_id")
                                    if is_known_readonly_poll(topic, api_id):
                                        key = "sport_1034" if topic == "rt/api/sport/request" else "obstacles_avoid_1002"
                                        readonly_polls[key] += 1
                                    elif topic == "rt/api/sport/request" and api_id in ALLOWED_STEP3B_APIS:
                                        sbus_sport_reqs.append(obj)
                                        print(f"\n[DDS:SPORT_REQ] tm={obj.get('tm'):.2f}s api_id={api_id} param={obj.get('param')}", flush=True)
                                        if args.stage == "balance_unlock" and api_id == 1002:
                                            stage_done_at = time.monotonic() + 2.5
                                        elif args.stage == "damp" and api_id == 1001:
                                            stage_done_at = time.monotonic() + 2.5
                                        elif args.stage == "posture_toggle" and api_id in (1004, 1005):
                                            stage_done_at = time.monotonic() + 3.0
                                    else:
                                        unexpected_apis.append(obj)
                                        abort_reason = f"UNEXPECTED API REQUEST topic={topic} api_id={api_id}"
                                elif t == "wc":
                                    wc_events.append(obj)
                                    mag = abs(obj.get("lx", 0.0)) + abs(obj.get("ly", 0.0)) + abs(obj.get("rx", 0.0)) + abs(obj.get("ry", 0.0))
                                    if mag > 0.001:
                                        abort_reason = f"UNEXPECTED NONZERO WIRELESSCONTROLLER {obj}"
                                elif t == "sm":
                                    if sm_first is None:
                                        sm_first = obj
                                    sm_last = obj
                                    vel = obj.get("vel", [0.0, 0.0, 0.0])
                                    spd = max(abs(vel[0]), abs(vel[1]), abs(obj.get("yr", 0.0)))
                                    if spd > max_sm_speed:
                                        max_sm_speed = spd
                                    if obj.get("mode") != last_sm_mode:
                                        last_sm_mode = obj.get("mode")
                                        print(f"\n[DDS:SM] tm={obj.get('tm'):.2f}s mode={obj.get('mode')} gait={obj.get('gait')} bh={obj.get('bh')} ff={obj.get('ff')} rpy={obj.get('rpy')}", flush=True)
                                    rpy = obj.get("rpy", [0.0, 0.0, 0.0])
                                    if abs(rpy[0]) > MAX_TILT_RAD or abs(rpy[1]) > MAX_TILT_RAD:
                                        abort_reason = f"EXCESSIVE ROBOT TILT rpy={rpy}"
                                elif t == "ls":
                                    if ls_first is None:
                                        ls_first = obj
                                    ls_last = obj
                    except BlockingIOError:
                        pass

            esp_buf = [b""]
            dds_buf = [b""]

            # 1.2s pre-TX baseline
            t_pre = time.monotonic() + 1.2
            while time.monotonic() < t_pre and abort_reason is None:
                drain_streams(esp_buf, dds_buf)

            if abort_reason is None:
                send_esp(fd, "sbus tx on AUTHORIZED", esp_f)
                send_esp(fd, "json on", esp_f)
                print(f"\n>>> STEP 3B ACTION STAGE={args.stage} (NO WALKING / NO L1):", flush=True)
                if args.stage == "balance_unlock":
                    print("    - Tap Options once (unlatch), pause ~0.5s, tap Options again (UNLOCK_START -> BalanceStand 1002)", flush=True)
                elif args.stage == "stop_move":
                    print("    - Tap Options x2 to arm (if latched), then tap Cross (zero-speed STOP_MOVE)", flush=True)
                elif args.stage == "damp":
                    print("    - Tap Options x2 to arm (if latched), then tap Circle (Damp 1001 actuation check)", flush=True)
                elif args.stage == "posture_toggle":
                    print("    - Tap Options x2 to arm (if latched), then tap D-pad Up ONCE (single CH8 toggle 1004/1005; D-pad Down unassigned)", flush=True)

                t_tx_start = time.monotonic()
                while (time.monotonic() - t_tx_start) < args.tx_seconds and abort_reason is None:
                    drain_streams(esp_buf, dds_buf)
                    if stage_done_at is not None and time.monotonic() >= stage_done_at:
                        break

                send_esp(fd, "json off", esp_f)
                send_esp(fd, "sbus tx off", esp_f)
                if abort_reason:
                    send_esp(fd, "estop", esp_f)
                    print(f"[ABORT_TRIGGERED] {abort_reason}", flush=True)

                pump_esp_until(fd, "DISABLED (SBUS_DRY_RUN)", 1.5, esp_f)
                send_esp(fd, "status", esp_f)
                pump_esp_until(fd, "[SBUS-HEX]", 1.5, esp_f)

            t_post = time.monotonic() + 4.5
            while time.monotonic() < t_post and dds_proc.poll() is None:
                drain_streams(esp_buf, dds_buf)
            if dds_proc.poll() is None:
                dds_proc.terminate()
            dds_proc.wait(timeout=5)
            drain_streams(esp_buf, dds_buf)
            dds_f.close()

            tty_after = get_go2_ttyS0()
            tty_snapshots.append(("AFTER", tty_after))
            svc_post = get_go2_service_state()
            print(f"[GO2:TTY_AFTER] {tty_after}", flush=True)
            print(f"[GO2:SVC_POST]\n{svc_post}", flush=True)
    finally:
        try:
            os.write(fd, b"sbus tx off\n")
        except OSError:
            pass
        os.close(fd)
        if dds_proc and dds_proc.poll() is None:
            dds_proc.terminate()

    ls_summary = lambda obj: None if obj is None else {
        "tm": round(obj.get("tm", 0.0), 2), "pv": obj.get("pv"), "soc": obj.get("soc"),
        "rpy": obj.get("rpy"), "ff": obj.get("ff"), "wr_nz": any(c != "0" for c in obj.get("wr", "")),
    }
    sm_summary = lambda obj: None if obj is None else {
        "tm": round(obj.get("tm", 0.0), 2), "mode": obj.get("mode"), "gait": obj.get("gait"),
        "bh": obj.get("bh"), "vel": obj.get("vel"), "rpy": obj.get("rpy"), "ff": obj.get("ff"),
    }
    print(f"\n================ STEP 3B SUMMARY (stage={args.stage}) ================")
    print(f"ABORT:           {abort_reason}")
    print(f"DDS_COUNTS:      {counts}")
    print(f"SPORT_REQS_SBUS: {[(round(r.get('tm', 0.0), 2), r.get('api_id'), r.get('param')) for r in sbus_sport_reqs]}")
    print(f"READONLY_POLLS:  {readonly_polls}")
    print(f"UNEXPECTED_APIS: {unexpected_apis}")
    print(f"WC_COUNT:        {len(wc_events)}")
    print(f"MAX_SM_SPEED:    {max_sm_speed:.4f}")
    print(f"SM_FIRST:        {sm_summary(sm_first)}")
    print(f"SM_LAST:         {sm_summary(sm_last)}")
    print(f"LS_FIRST:        {ls_summary(ls_first)}")
    print(f"LS_LAST:         {ls_summary(ls_last)}")
    print(f"TTY_SNAPSHOTS:   {tty_snapshots}")
    print(f"ESP_LOG:         {esp_log_path}")
    print(f"DDS_LOG:         {dds_log_path}")
    return 0 if abort_reason is None else 3


if __name__ == "__main__":
    raise SystemExit(main())
