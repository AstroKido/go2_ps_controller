# Step 4 Safety & `SLOW`-Gear Dynamic Validation Report

**Baseline Firmware**: Commit `2c374ff` (`go2_ps_controller v0.3.0-preint`, `GO2_STANDARD`, `SBUS_DRY_RUN` boot default, single `D-pad Up` `CH8 POSTURE_TOGGLE`, `SLOW` gear locked)  
**Motion Mode**: Stock `ai_sport` active (`sport_runner` PID `1733`, `sbus_handle` PID `1303`), `soc=99% -> ~96%`, `pv≈31.78 -> 31.5 V`.  
**Harness**: [run_step4_safety_test.py](../tools/run_step4_safety_test.py) (with non-blocking serial-unplug DDS drain fix).

---

## 1. Phase 4A — Static Safety & Reconnection Checks (Zero Walking)

| Scenario | Fault Trigger | ESP32 Safety & Failsafe | Go2 DDS & Physical Response | End-to-End Host Latency | Recovery Check | Logs |
|---|---|---|---|---|---|---|
| **`stale_hid`** | CLI `fault stale on` | Detected in **`88.39 ms`** (`DISCONNECTED_FAILSAFE`, `fs=1`, `DAMP`) | `api_id=1001` (`Damp`), `mode 9 -> 7`, zero unexpected APIs (`rx: 0 -> 21425`, `857*25`) | `api1001=102.1 ms` | `fault stale off` -> `ESTOP_LATCHED`, `POST_RECOVERY_MOTION=[]` | `step4_stale_hid_esp_20261211_202302.log` |
| **`bt_disconnect`** | Hold `PS` 10 s (controller off) | `[BP32] DISCONNECTED` -> `DISCONNECTED_FAILSAFE` (`fs=1`, `DAMP`) | `api_id=1001` (`Damp`), `mode 9 -> 7` (`rx: 21425 -> 85000`, `2543*25`) | `api1001=146.0 ms` | DualSense `PS` reconnect -> `ESTOP_LATCHED`, `BT_RECONNECT_LATCHED=True` | `step4_bt_disconnect_esp_20261211_202440.log` |
| **`esp_power_loss`** | Unplug ESP32 USB cable (`~15 s` UART2 silence) | Power loss stops UART2 TX; USB replug boots `SBUS_DRY_RUN` + `DISCONNECTED_FAILSAFE` | Go2 held calm standing (`mode=9`, `bh=0.3085 m`), zero twitches/collapse (`0` unintended APIs) | — *(no `1001` emitted on UART silence)* | USB replug -> `SBUS_DRY_RUN` (`TX frames: 0`), `POST_RECOVERY_MOTION=[]` | `step4_esp_power_loss_esp_20261211_202705.log` |

**Power-Loss Architecture Note**: Because `sbus_handle` stops receiving frames on ESP32 power loss rather than synthesising `Damp`, an operator must retain independent Unitree remote/app stop readiness if an ESP32 power failure occurs mid-motion (while stationary standing holds safely). *(One `pe:1` UART parity framing glitch appeared on `/dev/ttyS0` during the hard USB power pull; zero new parity errors occurred in subsequent `4960` frames.)*

---

## 2. Phase 4B — `SLOW`-Gear Joystick Control & Dynamic Stopping Validation

| Scenario | DualSense Input & Axes Covered | Go2 `rt/wirelesscontroller` & `sportmodestate` | Stopping & Latency | Recovery / Hygiene | Logs |
|---|---|---|---|---|---|
| **`stop_move`** | `L1` + forward/back walk (`ly=[-0.15, +0.14]`), tap `Cross` (`STOP_MOVE`) | `wc` `369` nonzero / `4` zero; `MAX_SM_SPEED=0.2594 m/s`; zero unintended APIs (`rx: 108526 -> 168501`, `2399*25`) | `sm_stop=789.7 ms` from `Cross` trigger to sustained `<= 0.03 m/s` | `ABORT=None`, `SBUS_DRY_RUN` restored | `step4_stop_move_esp_20261211_203109.log` |
| **`circle_damp`** | `L1` + fwd/back/strafe/yaw (`lx=[-0.14,+0.15], ly=[-0.15,+0.14], rx=[-0.14,+0.15]`), tap `Circle` mid-walk | `wc` `281` nonzero / `6` zero; `MAX_SM_SPEED=0.3579 m/s`; `api_id=1001`, `mode 9 -> 7`, `bh=0.0691 m` (`rx: 168501 -> 232526`, `2561*25`) | `api1001=121.0 ms`, `mode 9 -> 7` at `49.17 s` (`+292 ms` after `1001`) | `ESTOP_LATCHED`, `POST_RECOVERY_MOTION=[]`, `SBUS_DRY_RUN` restored | `step4_circle_damp_esp_20261211_203310.log` |

---

## 3. Remaining V1.0 Readiness Gates
1. Physical confirmation of `SLOW`-gear joystick direction polarity (`forward/back`, `strafe left/right`, `yaw left/right`) and dynamic stopping behavior.
2. App-to-PS5 control-source workflow check (`ai_sport` vs Unitree App).
3. Check independent ESP32 power, enclosure and wiring before the firmware freeze.
