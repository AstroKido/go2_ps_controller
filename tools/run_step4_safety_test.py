#!/usr/bin/env python3
"""Step 4 safety & stopping-latency validation harness (ai_sport active, SLOW gear only).

Reuses existing SSH/DDS/serial infrastructure from Steps 2 & 3 to test and time:
  - stop_move      : Cross STOP_MOVE physical stopping from SLOW L1 walking
  - circle_damp    : Circle DAMP (1001) physical stopping from SLOW L1 walking
  - bt_disconnect  : DualSense power-off / BT drop -> DISCONNECTED_FAILSAFE -> DAMP -> reconnect latch
  - stale_hid      : CLI `fault stale on` <=100ms stale-HID detection -> DAMP -> recovery latch
  - esp_power_loss : Physical ESP32 USB unplug (UART silence) -> empirical Go2 response -> USB replug latch

Safety guards:
  - Refuses without --authorized.
  - Enforces SLOW gear only (aborts immediately if NORMAL/SPORT gear is entered).
  - Enforces tilt limit (< 0.45 rad) and unexpected-API abort (whitelisting known read-only polls).
  - Measures internal ESP ms, internal Go2 DDS delta, and host monotonic end-to-end latency.
  - Always restores SBUS_DRY_RUN (`sbus tx off`) on exit (except during intentional power-loss unplug).
  - Normal resting/shutdown posture is StandDown (`mode=5`) via D-pad Up CH8 POSTURE_TOGGLE.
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
from run_sbus_decode_test import DDS_TAP, open_serial, pump_esp_until, send_esp, ssh_base  # noqa: E402
from run_step3_button_test import MAX_TILT_RAD, get_go2_service_state, get_go2_ttyS0  # noqa: E402
from run_step3a_isolated_dds import is_known_readonly_poll  # noqa: E402

ALLOWED_STEP4_SPORT_APIS = {1001, 1002, 1004, 1005}
STOP_SPEED_EPS = 0.03
STOP_SUSTAIN_S = 0.15


def sm_speed(obj: dict) -> float:
    vel = obj.get("vel", [0.0, 0.0, 0.0])
    return max(abs(vel[0]), abs(vel[1]), abs(obj.get("yr", 0.0)))


def wc_mag(obj: dict) -> float:
    return abs(obj.get("lx", 0.0)) + abs(obj.get("ly", 0.0)) + abs(obj.get("rx", 0.0)) + abs(obj.get("ry", 0.0))


def wait_for_serial_replug(port: str, timeout_s: float) -> int | None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if os.path.exists(port):
            try:
                return open_serial(port)
            except OSError:
                pass
        time.sleep(0.25)
    return None


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--authorized", action="store_true")
    parser.add_argument(
        "--scenario",
        choices=["stop_move", "circle_damp", "bt_disconnect", "stale_hid", "esp_power_loss"],
        default="stop_move",
    )
    parser.add_argument("--port", default="/dev/cu.usbserial-0001")
    parser.add_argument("--tx-seconds", type=float, default=45.0)
    parser.add_argument("--bt-timeout", type=float, default=120.0)
    parser.add_argument("--fault-delay-s", type=float, default=12.0,
                        help="Delay after TX start before auto-injecting stale_hid (after arming/moving)")
    parser.add_argument("--log-dir", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs"))
    args = parser.parse_args()

    if not args.authorized:
        print("REFUSED: Explicit human authorization (--authorized) required before enabling Step 4 live TX.")
        return 1

    os.makedirs(args.log_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    esp_log_path = os.path.join(args.log_dir, f"step4_{args.scenario}_esp_{ts}.log")
    dds_log_path = os.path.join(args.log_dir, f"step4_{args.scenario}_dds_{ts}.jsonl")

    fd = open_serial(args.port)
    dds_proc = None
    abort_reason = None
    counts = {}
    sport_reqs = []
    unexpected_apis = []
    readonly_polls = {"sport_1034": 0, "obstacles_avoid_1002": 0}
    wc_nonzero_events = []
    wc_zero_events = []
    tty_snapshots = []

    latency = {
        "trigger_kind": None,
        "esp_trigger_host": None,
        "esp_trigger_ts_ms": None,
        "dds_wc_zero_host": None,
        "dds_wc_zero_tm": None,
        "dds_api1001_host": None,
        "dds_api1001_tm": None,
        "dds_sm_stop_host": None,
        "dds_sm_stop_tm": None,
        "max_sm_speed": 0.0,
    }
    saw_motion = False
    trigger_seen = False
    post_recovery_motion = []
    recovery_phase = False
    reconnected_after_drop = False
    unplugged_seen = False
    usb_replugg_ok = False
    stop_candidate_t = None
    stale_injected = False
    stale_cleared = False
    scenario_done_at = None

    try:
        with open(esp_log_path, "w", encoding="utf-8") as esp_f:
            esp_f.write(f"# Go2 Pro Step 4 Safety Validation ({args.scenario}) {ts}\n")
            pump_esp_until(fd, "Type 'help' for CLI commands.", 4.0, esp_f)
            print(f"# WAITING_FOR_DUALSENSE in SBUS_DRY_RUN (timeout={args.bt_timeout:.0f}s)...", flush=True)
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

            tap_dur = args.tx_seconds + 20.0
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

            esp_buf = [b""]
            dds_buf = [b""]

            def handle_esp_line(text: str) -> None:
                nonlocal abort_reason, saw_motion, trigger_seen, recovery_phase, reconnected_after_drop, scenario_done_at
                now_h = time.monotonic()
                if "[BP32] DISCONNECTED:" in text and not trigger_seen:
                    trigger_seen = True
                    latency["trigger_kind"] = "BT_DISCONNECT"
                    latency["esp_trigger_host"] = now_h
                    print(f"\n[STEP4:TRIGGER] BT disconnect observed at host={now_h:.3f}", flush=True)
                elif "[BP32] CONNECTED:" in text and trigger_seen:
                    reconnected_after_drop = True
                    recovery_phase = True
                    print("\n[STEP4:RECOVERY] DualSense reconnected; verifying ESTOP_LATCHED...", flush=True)
                    if args.scenario in ("bt_disconnect", "esp_power_loss") and scenario_done_at is None:
                        scenario_done_at = now_h + 2.5

                if not text.startswith("{"):
                    return
                try:
                    ev = json.loads(text)
                except json.JSONDecodeError:
                    return

                gear = ev.get("gear")
                if gear and gear != "SLOW":
                    abort_reason = f"NON-SLOW GEAR PROHIBITED IN STEP 4 ({gear})"
                    return

                st = ev.get("state")
                act = ev.get("action")
                if st == "ARMED_ACTIVE":
                    saw_motion = True
                    if recovery_phase:
                        post_recovery_motion.append(("ESP_ARMED_ACTIVE", ev))
                        abort_reason = "UNINTENDED AUTO-MOTION AFTER RECOVERY"

                if recovery_phase and act == "UNLOCK_START":
                    post_recovery_motion.append(("ESP_AUTO_UNLOCK", ev))
                    abort_reason = "UNINTENDED AUTO-UNLOCK AFTER RECOVERY"

                if not trigger_seen:
                    if args.scenario == "stop_move" and saw_motion and act == "STOP_MOVE":
                        trigger_seen = True
                        latency["trigger_kind"] = "CROSS_STOP_MOVE"
                        latency["esp_trigger_host"] = now_h
                        latency["esp_trigger_ts_ms"] = ev.get("ts")
                        scenario_done_at = now_h + 2.5
                    elif args.scenario == "circle_damp" and act == "DAMP" and st == "ESTOP_LATCHED":
                        trigger_seen = True
                        latency["trigger_kind"] = "CIRCLE_DAMP"
                        latency["esp_trigger_host"] = now_h
                        latency["esp_trigger_ts_ms"] = ev.get("ts")
                        recovery_phase = True
                        scenario_done_at = now_h + 3.0
                    elif args.scenario == "stale_hid" and st == "DISCONNECTED_FAILSAFE" and ev.get("failsafe"):
                        trigger_seen = True
                        latency["trigger_kind"] = "STALE_HID_FAILSAFE"
                        latency["esp_trigger_host"] = now_h
                        latency["esp_trigger_ts_ms"] = ev.get("ts")

            def drain_streams() -> None:
                nonlocal fd, abort_reason, unplugged_seen, trigger_seen, recovery_phase, stop_candidate_t, scenario_done_at
                r_fds = [dds_proc.stdout]
                if fd is not None:
                    r_fds.append(fd)
                rlist, _, _ = select.select(r_fds, [], [], 0.05)

                if fd is not None and fd in rlist:
                    try:
                        chunk = os.read(fd, 4096)
                        if chunk == b"":
                            raise OSError("Serial EOF (ESP32 unplugged)")
                        esp_buf[0] += chunk
                        while b"\n" in esp_buf[0]:
                            raw, esp_buf[0] = esp_buf[0].split(b"\n", 1)
                            text = raw.decode("utf-8", errors="replace").rstrip("\r")
                            stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
                            out = f"[{stamp}] {text}\n"
                            esp_f.write(out)
                            esp_f.flush()
                            sys.stdout.write(out)
                            sys.stdout.flush()
                            handle_esp_line(text)
                    except BlockingIOError:
                        pass
                    except OSError as exc:
                        if args.scenario == "esp_power_loss":
                            unplugged_seen = True
                            if not trigger_seen:
                                trigger_seen = True
                                latency["trigger_kind"] = "ESP_POWER_LOSS"
                                latency["esp_trigger_host"] = time.monotonic()
                            print(f"\n[STEP4:ESP_UNPLUGGED] {exc} (observing Go2 DDS 5s...)", flush=True)
                            try:
                                os.close(fd)
                            except OSError:
                                pass
                            fd = None
                        else:
                            abort_reason = f"UNEXPECTED SERIAL ERROR: {exc}"

                if dds_proc.stdout in rlist:
                    try:
                        chunk = os.read(dds_proc.stdout.fileno(), 65536)
                        if chunk:
                            dds_buf[0] += chunk
                            while b"\n" in dds_buf[0]:
                                raw, dds_buf[0] = dds_buf[0].split(b"\n", 1)
                                sline = raw.decode("utf-8", errors="replace").strip()
                                if not sline:
                                    continue
                                dds_f.write(sline + "\n")
                                try:
                                    obj = json.loads(sline)
                                except Exception:
                                    continue
                                now_h = time.monotonic()
                                t = obj.get("type")
                                counts[t] = counts.get(t, 0) + 1
                                if t == "api":
                                    topic, api_id = obj.get("topic"), obj.get("api_id")
                                    if is_known_readonly_poll(topic, api_id):
                                        key = "sport_1034" if topic == "rt/api/sport/request" else "obstacles_avoid_1002"
                                        readonly_polls[key] += 1
                                    elif topic == "rt/api/sport/request" and api_id in ALLOWED_STEP4_SPORT_APIS:
                                        sport_reqs.append(obj)
                                        print(f"\n[DDS:SPORT_REQ] tm={obj.get('tm'):.2f}s api_id={api_id}", flush=True)
                                        if trigger_seen and api_id == 1001 and latency["dds_api1001_host"] is None:
                                            latency["dds_api1001_host"] = now_h
                                            latency["dds_api1001_tm"] = obj.get("tm")
                                    else:
                                        unexpected_apis.append(obj)
                                        abort_reason = f"UNEXPECTED API topic={topic} api_id={api_id}"
                                elif t == "wc":
                                    if wc_mag(obj) > 0.001:
                                        wc_nonzero_events.append(obj)
                                        if recovery_phase:
                                            post_recovery_motion.append(("DDS_WC_NONZERO", obj))
                                    else:
                                        wc_zero_events.append(obj)
                                        if trigger_seen and latency["dds_wc_zero_host"] is None:
                                            latency["dds_wc_zero_host"] = now_h
                                            latency["dds_wc_zero_tm"] = obj.get("tm")
                                elif t == "sm":
                                    spd = sm_speed(obj)
                                    if spd > latency["max_sm_speed"]:
                                        latency["max_sm_speed"] = spd
                                    rpy = obj.get("rpy", [0.0, 0.0, 0.0])
                                    if abs(rpy[0]) > MAX_TILT_RAD or abs(rpy[1]) > MAX_TILT_RAD:
                                        abort_reason = f"EXCESSIVE TILT rpy={rpy}"
                                    if trigger_seen and latency["dds_sm_stop_host"] is None:
                                        if spd <= STOP_SPEED_EPS:
                                            if stop_candidate_t is None:
                                                stop_candidate_t = now_h
                                            elif (now_h - stop_candidate_t) >= STOP_SUSTAIN_S:
                                                latency["dds_sm_stop_host"] = stop_candidate_t
                                                latency["dds_sm_stop_tm"] = obj.get("tm")
                                        else:
                                            stop_candidate_t = None
                    except BlockingIOError:
                        pass

            # 1.2s pre-TX baseline
            t_pre = time.monotonic() + 1.2
            while time.monotonic() < t_pre and abort_reason is None:
                drain_streams()

            unplug_prompted = False
            replug_deadline = None

            if abort_reason is None:
                send_esp(fd, "sbus tx on AUTHORIZED", esp_f)
                send_esp(fd, "json on", esp_f)
                print(f"\n>>> STEP 4 SAFETY SCENARIO={args.scenario} (SLOW GEAR ONLY):", flush=True)
                print("    Note: Keep robot in clear perimeter; end session in StandDown (D-pad Up toggle) when done.", flush=True)
                if args.scenario == "stop_move":
                    print("    1. Options x2 -> D-pad Up (stand if lying) -> hold L1 + gentle Left Stick forward -> tap Cross (STOP_MOVE)", flush=True)
                elif args.scenario == "circle_damp":
                    print("    1. Options x2 -> D-pad Up (stand if lying) -> hold L1 + gentle Left Stick forward -> tap Circle (DAMP)", flush=True)
                elif args.scenario == "bt_disconnect":
                    print("    1. Options x2 -> L1 + brief walk -> HOLD PS ~10s to power controller off -> wait 3s -> tap PS to reconnect", flush=True)
                elif args.scenario == "stale_hid":
                    print(f"    1. Options x2 (+ optional L1 walk) within {args.fault_delay_s:.0f}s; script will auto-inject `fault stale on`", flush=True)
                elif args.scenario == "esp_power_loss":
                    print("    1. Options x2 (BalanceStand 1002) -> UNPLUG ESP32 USB cable -> wait 5s -> replug USB & tap PS", flush=True)

                t_tx_start = time.monotonic()
                while (time.monotonic() - t_tx_start) < args.tx_seconds and abort_reason is None:
                    drain_streams()
                    now = time.monotonic()
                    if args.scenario == "stale_hid" and fd is not None and not stale_injected and (now - t_tx_start) >= args.fault_delay_s:
                        stale_injected = True
                        latency["esp_trigger_host"] = now
                        latency["trigger_kind"] = "FAULT_STALE_INJECTED"
                        send_esp(fd, "fault stale on", esp_f)
                    if args.scenario == "stale_hid" and fd is not None and trigger_seen and not stale_cleared and (now - latency["esp_trigger_host"]) >= 2.5:
                        stale_cleared = True
                        recovery_phase = True
                        send_esp(fd, "fault stale off", esp_f)
                        scenario_done_at = now + 2.5
                    if args.scenario == "esp_power_loss" and unplugged_seen and fd is None:
                        elapsed_unplug = now - latency["esp_trigger_host"]
                        if elapsed_unplug >= 5.0:
                            if not unplug_prompted:
                                unplug_prompted = True
                                replug_deadline = now + 45.0
                                print("\n>>> 5s UART SILENCE OBSERVED. REPLUG ESP32 USB CABLE & TAP PS ON DUALSENSE...", flush=True)
                            if os.path.exists(args.port):
                                try:
                                    fd = open_serial(args.port)
                                except OSError:
                                    fd = None
                            if fd is not None:
                                usb_replugg_ok = True
                                recovery_phase = True
                                pump_esp_until(fd, "Type 'help' for CLI commands.", 4.0, esp_f)
                                send_esp(fd, "status", esp_f)
                                pump_esp_until(fd, "[SBUS-HEX]", 1.5, esp_f)
                                scenario_done_at = time.monotonic() + 3.0
                            elif replug_deadline is not None and now >= replug_deadline:
                                abort_reason = "ESP32 USB NOT REPLUGGED IN TIME"
                    if scenario_done_at is not None and time.monotonic() >= scenario_done_at:
                        break

                if fd is not None:
                    if stale_injected and not stale_cleared:
                        send_esp(fd, "fault stale off", esp_f)
                    send_esp(fd, "json off", esp_f)
                    send_esp(fd, "sbus tx off", esp_f)
                    if abort_reason:
                        send_esp(fd, "estop", esp_f)
                        print(f"[ABORT_TRIGGERED] {abort_reason}", flush=True)
                    pump_esp_until(fd, "DISABLED (SBUS_DRY_RUN)", 1.5, esp_f)
                    send_esp(fd, "status", esp_f)
                    pump_esp_until(fd, "[SBUS-HEX]", 1.5, esp_f)

            t_post = time.monotonic() + 3.0
            while time.monotonic() < t_post and dds_proc.poll() is None:
                drain_streams()
            if dds_proc.poll() is None:
                dds_proc.terminate()
            dds_proc.wait(timeout=5)
            drain_streams()
            dds_f.close()

            tty_snapshots.append(("AFTER", get_go2_ttyS0()))
            print(f"[GO2:TTY_AFTER] {tty_snapshots[-1][1]}", flush=True)
    finally:
        if fd is not None:
            try:
                os.write(fd, b"fault stale off\nsbus tx off\n")
            except OSError:
                pass
            try:
                os.close(fd)
            except OSError:
                pass
        if dds_proc and dds_proc.poll() is None:
            dds_proc.terminate()

    def ms_delta(a, b):
        return None if (a is None or b is None) else round((b - a) * 1000.0, 1)

    print(f"\n================ STEP 4 SUMMARY (scenario={args.scenario}) ================")
    print(f"ABORT:                {abort_reason}")
    print(f"DDS_COUNTS:           {counts}")
    print(f"SPORT_REQS_SBUS:      {[(round(r.get('tm', 0.0), 2), r.get('api_id')) for r in sport_reqs]}")
    print(f"READONLY_POLLS:       {readonly_polls}")
    print(f"UNEXPECTED_APIS:      {unexpected_apis}")
    print(f"WC_NONZERO / ZERO:    {len(wc_nonzero_events)} / {len(wc_zero_events)}")
    print(f"MAX_SM_SPEED:         {latency['max_sm_speed']:.4f}")
    print(f"POST_RECOVERY_MOTION: {post_recovery_motion}")
    print(f"LATENCY_HOST_MS:      wc_zero={ms_delta(latency['esp_trigger_host'], latency['dds_wc_zero_host'])}, "
          f"api1001={ms_delta(latency['esp_trigger_host'], latency['dds_api1001_host'])}, "
          f"sm_stop={ms_delta(latency['esp_trigger_host'], latency['dds_sm_stop_host'])}")
    if args.scenario == "esp_power_loss":
        print(f"ESP_POWER_LOSS:       unplugged={unplugged_seen} replugged_dry_run={usb_replugg_ok}")
    if args.scenario == "bt_disconnect":
        print(f"BT_RECONNECT_LATCHED: {reconnected_after_drop and len(post_recovery_motion) == 0}")
    print(f"ESP_LOG:              {esp_log_path}")
    print(f"DDS_LOG:              {dds_log_path}")
    return 0 if (abort_reason is None and len(post_recovery_motion) == 0) else 3


if __name__ == "__main__":
    raise SystemExit(main())
