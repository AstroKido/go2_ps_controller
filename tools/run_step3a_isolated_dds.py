#!/usr/bin/env python3
"""Step 3A isolated DDS action-channel verification (ai_sport released).

Validates decoded sbus_handle DDS outputs for GO2_STANDARD action mappings
while all stock motion services remain released and inactive:
  - Options -> Options (UNLOCK_START): rt/api/sport/request api_id=1002 (BalanceStand)
  - R1 gear cycling (SLOW -> NORMAL -> SPORT -> SLOW): zero Dance1 (1022)
  - D-pad Up / D-pad Down (CH8 toggle): rt/api/sport/request api_id=1004 / 1005
  - Cross (STOP_MOVE) & resting sticks: zero nonzero rt/wirelesscontroller output
  - Circle (DAMP / ESTOP_LATCHED): rt/api/sport/request api_id=1001 (Damp)
  - Zero unintended API requests and zero rt/lowcmd / rt/sportmodestate frames

Automatically disables SBUS TX and runs sbus_handle boot-lock teardown on exit.
Never restores ai_sport.
"""

import argparse
import datetime
import json
import os
import select
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_sbus_decode_test import (  # noqa: E402
    DDS_TAP,
    check_zero_sport_request_subscribers,
    get_go2_motion_state,
    get_go2_ttyS0,
    get_sbus_handle_info,
    motion_services_disabled,
    open_serial,
    pump_esp_until,
    run_teardown,
    ssh_base,
    send_esp,
)

EXPECTED_SPORT_API_IDS = {1001, 1002, 1004, 1005}


def is_known_readonly_poll(topic: str, api_id: int) -> bool:
    """Return True for Go2 background read-only telemetry polls seen before SBUS TX."""
    if topic == "rt/api/sport/request" and api_id == 1034:
        return True  # Stock GetState poll (economicGait, bodyHeight, footRaiseHeight, speedLevel)
    if topic in ("rt/api/obstacles_avoid/request", "rt/api/obstacles_avoid/response") and api_id == 1002:
        return True  # Stock obstacles_avoid SwitchGet status poll & response
    return False


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--authorized", action="store_true")
    parser.add_argument("--port", default="/dev/cu.usbserial-0001")
    parser.add_argument("--tx-seconds", type=float, default=90.0)
    parser.add_argument("--bt-timeout", type=float, default=180.0)
    parser.add_argument("--no-teardown", action="store_true")
    parser.add_argument("--log-dir", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs"))
    args = parser.parse_args()

    if not args.authorized:
        print("REFUSED: Explicit human authorization (--authorized) required.")
        return 1

    os.makedirs(args.log_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    esp_log_path = os.path.join(args.log_dir, f"step3a_esp_{ts}.log")
    dds_log_path = os.path.join(args.log_dir, f"step3a_dds_{ts}.jsonl")

    # Verify motion isolation BEFORE enabling any serial / TX activity
    motion_pre = get_go2_motion_state()
    subs_ok, subs_info = check_zero_sport_request_subscribers()
    sbus_pre = get_sbus_handle_info()
    tty_before = get_go2_ttyS0()
    print(f"[GO2:TTY_BEFORE]  {tty_before}", flush=True)
    print(f"[GO2:SBUS_HANDLE] pid={sbus_pre['pid']} alive={sbus_pre['alive']} fd3_ttyS0={sbus_pre['tty_fd3']}", flush=True)
    print(f"[GO2:DDS_SUBS]    {subs_info}", flush=True)
    print(f"[GO2:MOTION_PRE]\n{motion_pre}", flush=True)

    if not motion_services_disabled(motion_pre) or not subs_ok or not sbus_pre["alive"] or not sbus_pre["tty_fd3"]:
        print("# ABORT: Motion isolation or sbus_handle readiness check FAILED!", flush=True)
        return 4

    fd = open_serial(args.port)
    dds_proc = None
    abort_reason = None
    counts = {}
    sport_reqs = []
    other_apis = []
    readonly_polls = {"sport_1034": 0, "obstacles_avoid_1002": 0}
    wc_nonzero = []
    esp_actions = []
    gears_seen = set()

    try:
        with open(esp_log_path, "w", encoding="utf-8") as esp_f:
            esp_f.write(f"# Go2 Pro Step 3A Isolated DDS Verification {ts}\n")
            pump_esp_until(fd, "Type 'help' for CLI commands.", 4.0, esp_f)
            print(f"# WAITING_FOR_DUALSENSE in SBUS_DRY_RUN (tap PS on DualSense; timeout={args.bt_timeout:.0f}s)...", flush=True)
            if not pump_esp_until(fd, "[BP32] CONNECTED:", args.bt_timeout, esp_f):
                print("# ERROR: Timed out waiting for DualSense.", flush=True)
                return 2

            pump_esp_until(fd, "__NEVER__", 0.4, esp_f)
            send_esp(fd, "status", esp_f)
            pump_esp_until(fd, "[SBUS-HEX]", 1.5, esp_f)

            tap_dur = args.tx_seconds + 6.0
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

            saw_unlock = False
            posture_toggles = 0
            saw_stop_move = False
            saw_damp_after_toggle = False
            ready_to_finish = False

            def drain_streams(esp_buf_ref, dds_buf_ref):
                nonlocal abort_reason, saw_unlock, posture_toggles, saw_stop_move, saw_damp_after_toggle, ready_to_finish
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
                                if text.startswith("{"):
                                    try:
                                        ev = json.loads(text)
                                        if "gear" in ev:
                                            gears_seen.add(ev["gear"])
                                        act = ev.get("action")
                                        if act and act != "NONE":
                                            esp_actions.append(act)
                                            if act == "STOP_MOVE" and ev.get("state") == "ARMED_IDLE":
                                                saw_stop_move = True
                                            if act == "DAMP" and saw_unlock and posture_toggles >= 2 and saw_stop_move and len(gears_seen) >= 3:
                                                saw_damp_after_toggle = True
                                    except json.JSONDecodeError:
                                        pass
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
                                elif t == "api":
                                    topic = obj.get("topic")
                                    api_id = obj.get("api_id")
                                    if is_known_readonly_poll(topic, api_id):
                                        key = "sport_1034" if topic == "rt/api/sport/request" else "obstacles_avoid_1002"
                                        readonly_polls[key] += 1
                                    elif topic == "rt/api/sport/request":
                                        sport_reqs.append(obj)
                                        print(f"\n[DDS:SPORT_REQ] tm={obj.get('tm'):.2f}s api_id={api_id} param={obj.get('param')}", flush=True)
                                        if api_id == 1002:
                                            saw_unlock = True
                                        elif api_id in (1004, 1005):
                                            posture_toggles += 1
                                        elif api_id == 1001 and saw_damp_after_toggle:
                                            ready_to_finish = True
                                    else:
                                        other_apis.append(obj)
                                        print(f"\n[DDS:OTHER_API] topic={topic} api_id={api_id} param={obj.get('param')}", flush=True)
                                elif t == "wc":
                                    mag = abs(obj.get("lx", 0.0)) + abs(obj.get("ly", 0.0)) + abs(obj.get("rx", 0.0)) + abs(obj.get("ry", 0.0))
                                    if mag > 0.001:
                                        wc_nonzero.append(obj)
                                        print(f"\n[DDS:WC_NONZERO] {obj}", flush=True)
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
                print("\n>>> STEP 3A DUALSENSE SEQUENCE:", flush=True)
                print("    1. Tap Options ONCE (unlatch -> CONNECTED_DISARMED)", flush=True)
                print("    2. Tap Options AGAIN (arm UNLOCK_START -> expect api_id=1002)", flush=True)
                print("    3. Tap R1 x3 (cycle SLOW -> NORMAL -> SPORT -> SLOW; expect zero Dance1/1022)", flush=True)
                print("    4. Tap D-pad Up, pause ~1s, tap D-pad Down (expect api_id=1004 / 1005 toggle)", flush=True)
                print("    5. Tap Cross (STOP_MOVE; keep sticks centered)", flush=True)
                print("    6. Tap Circle (DAMP / ESTOP_LATCHED -> expect api_id=1001)\n", flush=True)

                t_tx_start = time.monotonic()
                while (time.monotonic() - t_tx_start) < args.tx_seconds and abort_reason is None:
                    drain_streams(esp_buf, dds_buf)
                    if ready_to_finish:
                        time.sleep(0.8)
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

            t_post = time.monotonic() + 6.0
            while time.monotonic() < t_post and dds_proc.poll() is None:
                drain_streams(esp_buf, dds_buf)
            if dds_proc.poll() is None:
                dds_proc.terminate()
            dds_proc.wait(timeout=5)
            drain_streams(esp_buf, dds_buf)
            dds_f.close()
    finally:
        try:
            os.write(fd, b"sbus tx off\n")
        except OSError:
            pass
        os.close(fd)
        if dds_proc and dds_proc.poll() is None:
            dds_proc.terminate()

    teardown_rc = 0
    if not args.no_teardown:
        teardown_rc = run_teardown(args.port, sbus_pre["pid"])

    api_ids = [r.get("api_id") for r in sport_reqs]
    unintended_sport = [r for r in sport_reqs if r.get("api_id") not in EXPECTED_SPORT_API_IDS]
    unintended_other = list(other_apis)
    has_1002 = 1002 in api_ids
    has_1004 = 1004 in api_ids
    has_1005 = 1005 in api_ids
    has_1001 = 1001 in api_ids
    has_gears = len(gears_seen) >= 3
    zero_wc_nonzero = len(wc_nonzero) == 0
    zero_lc = counts.get("lc", 0) == 0 and counts.get("sm", 0) == 0

    passed = (
        abort_reason is None
        and has_1002
        and has_1004
        and has_1005
        and has_1001
        and has_gears
        and saw_stop_move
        and zero_wc_nonzero
        and zero_lc
        and len(unintended_sport) == 0
        and len(unintended_other) == 0
        and teardown_rc == 0
    )

    print("\n================ STEP 3A ISOLATED DDS SUMMARY ================")
    print(f"ABORT:              {abort_reason}")
    print(f"DDS_COUNTS:         {counts}")
    print(f"SPORT_REQUESTS:     {[(round(r.get('tm', 0.0), 2), r.get('api_id'), r.get('param')) for r in sport_reqs]}")
    print(f"READONLY_POLLS:     {readonly_polls}")
    print(f"UNINTENDED_SPORT:   {len(unintended_sport)} {unintended_sport}")
    print(f"UNINTENDED_OTHER:   {len(unintended_other)} {unintended_other}")
    print(f"GEARS_SEEN:         {sorted(gears_seen)}")
    print(f"ESP_ACTIONS:        {esp_actions}")
    print(f"WC_NONZERO_COUNT:   {len(wc_nonzero)}")
    print(f"TEARDOWN_RC:        {teardown_rc}")
    print(f"STEP3A_RESULT:      {'PASS' if passed else 'FAIL'}")
    print(f"ESP_LOG:            {esp_log_path}")
    print(f"DDS_LOG:            {dds_log_path}")
    return 0 if passed else 3


if __name__ == "__main__":
    raise SystemExit(main())
