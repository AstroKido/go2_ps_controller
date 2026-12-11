# GoSafe (`v1.0.0`) — Unitree Go2 Pro Safety-Critical PS5/SBUS Bridge & Robotics Systems Case Study

> **Status:** Frozen at **`v1.0.0`** (commit `3fafbab`, firmware `go2_ps_controller v1.0.0-gosafe`). Core bench, isolated-DDS, and physical Go2 Pro validation passed (`45/45` host tests, `17/17` on-device self-tests). Independent USB power-bank standalone operation is recorded as a pending routine hardware check (non-blocking).

**GoSafe** is a deterministic, safety-latched Bluetooth-to-SBUS hardware bridge (`PS5 DualSense / DualShock 4 → ESP32 DevKitC → Futaba SBUS → Unitree Go2 Pro`). Beyond delivering a safe daily-use remote controller, this repository documents an end-to-end systems engineering investigation of the Unitree Go2 Pro: diagnosing an intermittent startup posture failure to its actuator encoder-initialization root cause, mapping the stock `SBUS → sbus_handle → DDS → ai_sport` motion pipeline, validating real-time safety invariants on hardware, and extracting architectural lessons for custom state estimation, MPC, SysID, and perception stacks.

---

## Contents

1. [Go2 Pro Startup Anomaly Investigation](#1-go2-pro-startup-anomaly-investigation)
2. [Go2 Pro Motion Signal Architecture](#2-go2-pro-motion-signal-architecture)
3. [GoSafe Implementation (`v1.0.0`)](#3-gosafe-implementation-v100)
4. [Implications for Future Control and Perception Development](#4-implications-for-future-control-and-perception-development)
5. [Validation Reports & Repository Layout](#5-validation-reports--repository-layout)

---

## 1. Go2 Pro Startup Anomaly Investigation

### Problem & Diagnostic Scope
During bench bring-up, the Go2 Pro exhibited intermittent asymmetric standing failures at cold boot despite healthy actuator telemetry (`motor.error = 0`, `motor.lost = 0`, ~500 Hz motor updates, stable `28.3–30.2 V` bus voltage). Read-only inspection of cold-boot DDS captures (`rt/lowstate`, `rt/lowcmd`, `rt/sportmodestate`), onboard logs (`sport_runner`, `robot_state_service`), and `basic_service` joint initialization behavior isolated the failure to **single-turn rotor-encoder sector wrapping prior to motion-controller startup**.

### Confirmed Evidence vs. Inferred Root Cause

| Classification | Findings |
|---|---|
| **Confirmed Evidence** | - GO-M8010-6 actuators use a **single-turn magnetic encoder on the motor rotor** (pre-gearbox), not a multi-turn absolute output encoder.<br>- `basic_service` joint initialization (`Sectorcorrection`) applies exact gear ratios and single-turn output periods `T`:<br>&nbsp;&nbsp;• **Hip / Thigh** (`6.333:1`): `T = 0.9926 rad` (`56.87°`), half-turn ambiguity window `±0.4963 rad` (`±28.44°`).<br>&nbsp;&nbsp;• **Calf** (`12.13825:1`): `T = 0.5176 rad` (`29.66°`), half-turn ambiguity window `±0.2588 rad` (`±14.83°`).<br>- On the first valid motor packet after boot, `Sectorcorrection` resolves each joint's multi-turn sector once against hardcoded folded reference angles `RefQ` (calves `-2.8117 rad`, thighs `1.309–1.316 rad`, front hips `±0.0925 rad`, rear hips `±0.2548 rad`), then latches that integer rotor-turn multiplier permanently for the entire boot session across both `LowState` feedback and `LowCmd` targets.<br>- `sport_runner` executes a fixed-duration **`1.340 s`** two-stage joint PD ramp (`kp = 80, kd = 1`, observed on `rt/lowcmd`) and transitions unconditionally to `STAND` / `FREE_WALK` without checking posture convergence.<br>- **Ruled out:** early-boot motor kicks (joints stayed within `≤ 0.00021 rad = 0.012°` over 15–19 s pre-stand), actuator bus errors, bus voltage droop, and factory zero-offset (`demacatepar`) drift (tightly folded joints landed within `0.003–0.071 T` of `RefQ`). |
| **Inferred Root Cause** | Whenever a joint powers on outside `RefQ ± 0.5 T`—most sensitively a calf opening past **`-2.553 rad`** (`+14.8°` from tight fold) or a hip splaying past **`±0.404 rad` (front) / `±0.751 rad` (rear)**—`Sectorcorrection` permanently latches a `±1` rotor-turn offset (`±29.7°` calf, `±56.9°` hip/thigh). When `sport_runner` subsequently tracks its nominal standing trajectory under `kp = 80, kd = 1`, the corrupted joint coordinate drives an asymmetric standing collapse. |

### `Damping` vs. `StandDown` vs. Manual Tight Fold

| Pre-Boot Resting State | Measured Joint Angles (rad) | Margin to `Sectorcorrection` Wrap Cliff | Startup Risk |
|---|---|---|---|
| **`Damping` (`mode = 7`)** | Calves splay to `≈ -2.31..-2.53`; hips `≈ ±0.50..0.83` | **Negative** (joints cross wrap edge) | High probability of `±1 T` wrap |
| **`StandDown` (`mode = 5`, powered hold)** | `FR [-0.341, 1.350, -2.650]`, `FL [+0.347, 1.343, -2.647]`, `RR [-0.531, 1.339, -2.657]`, `RL [+0.523, 1.343, -2.660]` | Front hips: **`3.3°–3.6°`**; calves: **`5.4°`** | Marginal — weight settling at power-off can push joints past edge |
| **Manual Tight Fold (Mitigation)** | Calves `-2.822..-2.851`; all 12 joints within `≤ 0.091 T` of `RefQ` | Hips/thighs: **`25.7°–28.3°`**; calves: **`12.7°–13.3°`** | Safe operating margin |

### Experimentally Verified Mitigation (`3/3` Controlled Cold Boots)

| Cold-Boot Trial | `max \|q_init - RefQ\| / T` | Initial Calves `[FR, FL, RR, RL]` (rad) | `STANDING → STAND` | `RPY` at `STAND` (roll, pitch) | Peak Calf Torque (Nm) | Motor / Sport Errors | Outcome |
|---|---:|---|---:|---|---:|---:|---|
| **Trial 1** | `0.091 T` | `[-2.822, -2.841, -2.839, -2.844]` | `1.340 s` | `+0.67°, -3.29°` | `18.3–20.1` | `0 / 0` | **NORMAL** |
| **Trial 2** | `0.076 T` | `[-2.838, -2.851, -2.843, -2.840]` | `1.340 s` | `+0.80°, -3.84°` | `18.4–20.2` | `0 / 0` | **NORMAL** |
| **Trial 3** | `0.071 T` | `[-2.841, -2.849, -2.838, -2.844]` | `1.340 s` | `+0.52°, -3.89°` | `18.6–19.8` | `0 / 0` | **NORMAL** |

**Operational Protocol:** Use `StandDown` (`mode = 5`) as the normal resting state, never power-cycle directly from splayed `Damping`, and manually press all four shins firmly against the thighs (`≈ -2.84 rad`) with hips tucked straight before every cold boot. If an abnormal boot occurs, enter `Damping`, power off, re-fold tightly, and reboot. No hardware repair or factory zero-recalibration was required.

---

## 2. Go2 Pro Motion Signal Architecture

```mermaid
flowchart LR
    PS5["PS5 DualSense / DS4 (BT HID)"] --> ESP["ESP32 GoSafe (50 Hz FSM + SBUS TX)"]
    ESP -->|"100 kbps 8E2 Inverted TTL (GPIO17 -> Pin 3)"| UART["Go2 /dev/ttyS0"]
    UART --> SBUS["sbus_handle (always active)"]
    APP["Unitree App"] -->|"WebRTC"| WBR["webrtc_bridge"]

    SBUS -->|"rt/wirelesscontroller (on change / nonzero)"| DDS["CycloneDDS Domain 0"]
    SBUS -->|"rt/api/sport/request (1001, 1002, 1004, 1005...)"| DDS
    WBR -->|"rt/wirelesscontroller & rt/api/sport/request"| DDS

    MS["motion_switcher (ReleaseMode / SelectMode)"] -.->|"lifecycle gate"| SPORT["ai_sport (sport_runner)"]
    DDS --> SPORT
    SPORT -->|"rt/lowcmd (~220-500 Hz)"| BASIC["basic_service (MCU bridge + Sectorcorrection)"]
    BASIC -->|"rt/lowstate (~500 Hz)"| DDS
    SPORT -->|"rt/sportmodestate"| DDS
    BASIC <--> ACT["12x GO-M8010-6 Actuators + IMU"]
```

### Isolation Behavior After `MotionSwitcher::ReleaseMode()`
Verified experimentally during Steps 1, 2, and 3A ([step1_step2_validation_report.md](docs/step1_step2_validation_report.md), [step3a_isolated_dds_report.md](docs/step3a_isolated_dds_report.md)):
- **Stopped:** `ai_sport` (`sport_runner`), `sport_mode`, `advanced_sport`, and `obstacles_avoid` become inactive (`rt/api/sport/request` subscribers = `0`, `rt/lowcmd` publishers = `0`, `rt/sportmodestate` publishers = `0`).
- **Remains active:** `basic_service` continues publishing `rt/lowstate` (~500 Hz) and **`sbus_handle` continues reading `/dev/ttyS0` and publishing decoded `rt/wirelesscontroller` and `rt/api/sport/request` messages**. This allows full end-to-end protocol, decoding, and unintended-API verification with zero risk of physical actuation.

### Key Non-Obvious Architecture Findings

1. **`sbus_handle` ignores SBUS frame flags (`frame[23]`):** Frame validation checks `bytes == 25`, `frame[0] == 0x0F`, and `frame[24] == 0x00`, ignoring Futaba `failsafe (0x08)` and `lost_frame (0x04)` bits. Receiver-side safety cannot rely on `fs = 1` alone—GoSafe explicitly transmits a `DAMP` (`api_id = 1001`) channel pulse on stale HID, Bluetooth drop, or E-stop.
2. **8ch → 16ch auto-switch and boot-lock gate:** `sbus_handle` starts in 8ch mode, switches to 16ch when `CH14 != 0 && CH15 != 0`, and blocks all DDS output behind an internal boot-lock gate until `BalanceStand` (`api_id = 1002`) is triggered via **`500 <= CH5 <= 1500` + `CH13` rising `992 → >992`** (a `CH5 = 1792` high gate fails to unlock).
3. **Zero-suppression enables natural App ↔ PS5 coexistence:** `sbus_handle` publishes `rt/wirelesscontroller` only when stick axes change or are non-zero; upon returning to `0.0`, it emits one zero frame and stops publishing. Disabling or idling PS5 input (`DISCONNECTED_FAILSAFE`, `ESTOP_LATCHED`, or `ARMED_IDLE`) lets the Unitree App resume control naturally with `ai_sport` active—requiring **no `MotionSwitcher::ReleaseMode()` and no `SwitchJoystick` (`api_id = 1027`) switching logic**. *(Note: `api_id = 1031` is `FrontJump`, mapped to `CH16`, which GoSafe locks neutral at `992`; `SwitchJoystick` is `1027` and unused by `sbus_handle`.)*
4. **`CH8` is a stateful posture toggle, and `StandUp (1004)` locks walking:** `CH5 <= 499` + `CH8 > 1060` alternates `1004 (StandUp)` ↔ `1005 (StandDown)` via an internal un-synchronized flag. Moreover, `StandUp (1004)` places `ai_sport` in locked standing (`mode = 6`), where walking velocity is ignored until `BalanceStand (1002)` (`Options ×2`) restores walking-ready `mode = 9`.
5. **Idle `CH9` hazard:** Leaving `CH9` non-neutral during gear switching (`CH6`) can trigger unintended `Dance1 (1022)`. Holding `CH9 = 992` at idle eliminated all unintended API triggers (Step 3A).
6. **UART silence does not synthesize `Damp`:** On complete ESP32 power loss (`esp_power_loss`, Step 4), `/dev/ttyS0` receives no frames, `sbus_handle` emits no `1001` request, and a stationary robot remains standing (`mode = 9`). An independent operator stop path (Unitree remote / App / battery cut) remains mandatory for mid-motion receiver power failure.

---

## 3. GoSafe Implementation (`v1.0.0`)

### Hardware & Wiring

```mermaid
flowchart LR
    DS["PS5 DualSense / DS4"] -->|"Bluetooth HID (~310 Hz)"| ESP["ESP32 DevKitC WROOM-32D (Bluepad32 v4.1.0)"]
    PWR["Isolated 5V USB Supply"] -->|"5V / GND"| ESP
    ESP -->|"GPIO17 (UART2 TX, 100k 8E2 INV)"| P3["Go2 JST GH 1.25mm Pin 3 (SBUS)"]
    ESP -->|"GND"| P2["Go2 JST GH 1.25mm Pin 2 (GND)"]
```

| Go2 Pro Header (Under Rear Handle) | Pin | Connection | Verified Notes |
|---|---|---|---|
| **JST GH 1.25 mm, 3-pin** | Pin 1 | **NC** (leave disconnected) | Do not power ESP32 from header |
| **JST GH 1.25 mm, 3-pin** | Pin 2 | ESP32 `GND` | `0 Ω` continuity to Go2 reference `GND` |
| **JST GH 1.25 mm, 3-pin** | Pin 3 | ESP32 `GPIO17` (`UART2 TX`) | `100,000 bps`, `8E2`, inverted TTL (`TXD_INV = 1`) |

### Firmware Architecture & Safety State Machine
Firmware files (`v1.0.0`, tag `3fafbab`) are modular and host-testable:
- [config.h](config.h): `v1.0.0-gosafe`, `kSbusTxEnabledAtBoot = true`, `50 Hz` (`20,000 µs`), `75 ms` stale HID limit, conservative gear scaling (`SLOW = 0.35`, `NORMAL = 0.65`, `SPORT = 1.00`), slew limit `3.0 /s`.
- [periodic_scheduler.h](periodic_scheduler.h): Non-burst `micros()` periodic scheduler preventing short first-frame intervals and post-stall burst transmission.
- [ps_mapper.h](ps_mapper.h): Latched safety FSM, deadzone (`10%`), expo (`0.35`), slew limiter, stop-priority arbitration, LED/rumble feedback.
- [go2_sbus_mapper.h](go2_sbus_mapper.h) & [sbus_encoder.h](sbus_encoder.h): `GO2_STANDARD` 16-channel mapping and 25-byte Futaba SBUS codec (`192..992..1792`).
- [go2_transport.h](go2_transport.h) & [go2_ps_controller.ino](go2_ps_controller.ino): Inverted `UART2` hardware driver, Bluepad32 HID loop, non-blocking loopback validator, CLI, and 17-point on-device `selftest`.

```mermaid
stateDiagram-v2
    [*] --> DISCONNECTED_FAILSAFE: Boot (fs=1, CH5=192, sticks=992)
    DISCONNECTED_FAILSAFE --> ESTOP_LATCHED: Controller connects (zero auto-arm)
    ESTOP_LATCHED --> CONNECTED_DISARMED: Options #1 (sticks centered, no stop held)
    CONNECTED_DISARMED --> ARMED_IDLE: Options #2 (emits UNLOCK_START -> 1002)
    ARMED_IDLE --> ARMED_ACTIVE: Hold L1 deadman
    ARMED_ACTIVE --> ARMED_IDLE: Release L1 or press Cross (STOP_MOVE)
    ARMED_IDLE --> CONNECTED_DISARMED: Press Options
    ARMED_ACTIVE --> ESTOP_LATCHED: Circle or L1+R1 (emits DAMP 1001)
    ARMED_IDLE --> ESTOP_LATCHED: Circle or L1+R1 (emits DAMP 1001)
    CONNECTED_DISARMED --> ESTOP_LATCHED: Circle or L1+R1
    ARMED_ACTIVE --> DISCONNECTED_FAILSAFE: BT drop or stale HID (>75 ms, emits DAMP 1001)
    ARMED_IDLE --> DISCONNECTED_FAILSAFE: BT drop or stale HID (>75 ms, emits DAMP 1001)
    ESTOP_LATCHED --> DISCONNECTED_FAILSAFE: BT drop or stale HID (>75 ms)
```

### Controller Mapping (`GO2_STANDARD`)

| Input | Function | SBUS / Go2 Effect |
|---|---|---|
| **`Options` (×2)** | Unlatch → Arm + Unlock | #1 → `CONNECTED_DISARMED`; #2 → `ARMED_IDLE` + `UNLOCK_START` (`CH5=992, CH13=1792` → `api_id=1002 BalanceStand`, enters `mode=9`) |
| **`L1` (hold) + Sticks** | Deadman locomotion | Left stick `vx`/`vy` (`CH3`/`CH4`), Right stick `vyaw`/`pitch` (`CH1`/`CH2`); releasing `L1` zeroes sticks immediately |
| **`R1`** | Speed gear cycle | `SLOW` (`CH6=192`) → `NORMAL` (`992`) → `SPORT` (`1792`); `CH9=992` held idle |
| **`Cross`** | Zero-speed stop | `STOP_MOVE` (overrides sticks immediately) |
| **`Circle` or `L1+R1`** | Latched E-STOP / Damping | `ESTOP_LATCHED` + `DAMP` pulse (`CH5=192, CH6=992, CH9=1792` → `api_id=1001`) |
| **`D-pad Up`** | Posture toggle (`CH8`) | `POSTURE_TOGGLE` (`CH5=192, CH8=1792` → alternates `1004 StandUp` ↔ `1005 StandDown`); use `Options ×2` if standing in `mode=6` before walking |
| **`D-pad Down`** | Unassigned | Intentionally unused because `CH8` is a single stateful toggle |

### Key Implementation Pitfalls Caught & Resolved
- **Connector pinout reversal (`Pin 1 ↔ Pin 3`):** Caught in Step 1 (`524` TX frames vs. `ttyS0 rx = 0`) with `ai_sport` isolated before any motion occurred; fixing wiring immediately yielded `521/521` frames (`0` errors).
- **Scheduler first-frame anomaly & stall bursts:** Fixed via `PeriodicScheduler` (`first = 20,011 µs`, `P99 = 20,031 µs`, `max = 20,039 µs`, `0` missed over 6,000 frames).
- **Protocol mismatches vs. community assumptions:** `GO2_STANDARD` unlock required `CH5 = 992` (not `1792`), `DAMP` required `CH5=192, CH6=992, CH9=1792`, idle `CH9` had to be `992` to prevent `Dance1`, and `CH8` had to be consolidated to a single posture-toggle button.

### Representative Quantitative Hardware Validation Results

| Validation Stage | Commit / Report | Measured Hardware Results | Verdict |
|---|---|---|---|
| **Host & On-Device Regression** | `3fafbab` ([tests/test_sbus_and_fsm.cpp](tests/test_sbus_and_fsm.cpp)) | Host suite **`45/45` PASS**; ESP32 on-device `selftest` **`17/17` PASS** (`v1.0.0-gosafe`) | **PASS** |
| **120 s Concurrent BT + UART2 Loopback** | [go2_sbus_protocol.md](docs/go2_sbus_protocol.md) | **`6,000/6,000`** frames @ 50 Hz, `0` lost/corrupted/HW errs; `P99 = 20,031 µs`, `max = 20,039 µs`, `missed = 0`; DualSense `37,157` HID reports @ `309.6 Hz` (`max_age = 29 ms`) | **PASS** |
| **Step 1–2: Isolated `/dev/ttyS0` & DDS Decode** | `305668a` ([step1_step2_validation_report.md](docs/step1_step2_validation_report.md)) | `521` & `958` exact frames (`13,025` B & `23,950` B, `0` UART errs); `api_id = 1002`; `117` `wc` msgs (`104` nonzero, `13` zero-return); `rt/lowcmd = 0` | **PASS** |
| **Step 3A–3B: Actions & Physical Actuation** | `0d96ecb`, `0fb2dfc` ([step3a](docs/step3a_isolated_dds_report.md), [step3b](docs/step3b_button_actuation_report.md)) | Verified `1002`, `1004`/`1005`, `1001`, zero `Dance1` (`0` unintended APIs); verified physical `mode 7 → 9` (`bh = 0.312 m`), `mode 9 → 7` (`0.0685 m`), `mode 5` (`0.0682 m`) | **PASS** |
| **Step 4: Safety Faults & Stopping Latency** | `f59b5aa` ([step4_safety_validation_report.md](docs/step4_safety_validation_report.md)) | `stale_hid`: **`88.39 ms`** detect, **`102.1 ms`** to `api_id=1001`; `bt_disconnect`: **`146.0 ms`** to `1001`, `BT_RECONNECT_LATCHED=True`; `esp_power_loss`: calm standing (`mode=9, bh=0.3085 m`), `0` twitches; `Cross STOP_MOVE`: **`789.7 ms`** to `≤ 0.03 m/s`; `Circle DAMP`: **`121.0 ms`** to `1001` (`mode 9 → 7` `+292 ms`) | **PASS** |
| **Release `v1.0.0` Live & App Coexistence** | `3fafbab` | `12,001` frames (App ↔ PS5 natural handoff) + `6,056` frames (`Options ×2 → mode=9` walk, `D-pad Up → mode=6/5`, `Circle → mode=7`), **`0` new parity errors**, `missed_ticks = 0` | **PASS** |
| **Standalone USB Power-Bank Run** | `v1.0.0` | Pending routine hardware check (non-blocking) | **PENDING** |

### Reproduction Instructions

1. **Run host unit tests (no hardware required):**
   ```bash
   clang++ -std=c++17 -O2 -Wall -Wextra -I. tests/test_sbus_and_fsm.cpp -o /tmp/test_gosafe && /tmp/test_gosafe
   ```
2. **Compile & flash ESP32 DevKitC** (install `arduino-cli` + Bluepad32 board package declared in [sketch.yaml](sketch.yaml); **physically disconnect the Go2 SBUS wire before flashing** because `v1.0.0-gosafe` enables `kSbusTxEnabledAtBoot = true`):
   ```bash
   arduino-cli compile --profile esp32_devkitc_bluepad32 .
   arduino-cli upload --profile esp32_devkitc_bluepad32 -p /dev/cu.usbserial-0001 .
   ```
3. **Verify safe boot before wiring to Go2:** Open `115200` baud serial, confirm `go2_ps_controller v1.0.0-gosafe`, `DISCONNECTED_FAILSAFE` (`fs=1, CH5=192, sticks=992`), run `selftest` (`17/17` PASS), and pair the PS5 controller (`PS + Create` for pairing mode) to confirm it lands in `ESTOP_LATCHED`.
4. **Connect & operate:** Tightly fold all four Go2 legs before cold boot, connect `GPIO17 → Pin 3` and `GND → Pin 2`, power ESP32 from an isolated 5 V USB supply, and use `Options ×2` → `L1 + sticks` (`SLOW` default) → `D-pad Up` (`StandDown`) / `Circle` (`DAMP`).

---

## 4. Implications for Future Control and Perception Development

### Control Systems (ESKF, MPC, SysID, Custom Locomotion)

| Category | Engineering Takeaway |
|---|---|
| **Directly Reusable (Validated)** | - **Decoupled high-level command input:** After `MotionSwitcher::ReleaseMode()`, `basic_service` (`rt/lowstate` ~500 Hz) and `sbus_handle` (`rt/wirelesscontroller` + `rt/api/sport/request`) stay alive while `ai_sport` stops publishing `rt/lowcmd`. Custom MPC / RL controllers can consume GoSafe's latched `rt/wirelesscontroller` and `DAMP (1001)` commands over DDS with zero on-robot Bluetooth complexity.<br>- **Known actuator reduction & startup ramp constants:** Exact `basic_service` ratios (`6.333:1` hip/thigh, `12.13825:1` calf) and observed stock stand PD gains (`kp=80, kd=1` over `1.340 s`) provide grounded sanity bounds for low-level bring-up.<br>- **Deterministic safety pattern:** Boot-latched non-motion, `≤ 100 ms` stale-input cutoff, stop-over-motion arbitration, and zero auto-rearm on reconnect transfer directly into custom controller wrappers. |
| **Must Be Revalidated** | - **Real-time C++ DDS timing & `LowCmd` latency:** Python subscribers multiplexing three 500 Hz topics saturated at ~220–350 Hz; custom ESKF/MPC loops must be benchmarked in C++ with CycloneDDS / Iceoryx (`iox-roudi`) under real-time scheduling.<br>- **Actuator dynamics for SysID / MPC:** Rotor reflected inertia, joint friction, torque saturation, and thermal derating must be identified experimentally rather than copied from nominal URDF defaults. |
| **Pitfalls to Avoid** | - **Blindly trusting `LowState.q` at startup:** A `±29.7°` calf `Sectorcorrection` wrap silently corrupts forward kinematics, foot-contact Jacobians, ESKF leg odometry, and SysID regressions. Custom controllers must add a **startup kinematic sanity check** (joint-angle symmetry + IMU gravity/foot-plane consistency) before enabling torque.<br>- **Assuming UART/command silence triggers damping:** Unlike a hardware relay, stock `sbus_handle` holds state on receiver power loss. Any custom low-level `rt/lowcmd` controller must enforce a strict watchdog (`e.g., 50–100 ms`) transitioning smoothly to pure damping (`kp = 0, kd > 0`).<br>- **Dual `LowCmd` publishers:** Never publish `rt/lowcmd` before confirming `MotionSwitcher::ReleaseMode()` and `lowcmd_pubs == 0`. |

### Perception & State Estimation Integration

| Category | Engineering Takeaway |
|---|---|
| **Directly Reusable (Validated)** | - **Independent onboard service topology:** `master_service` (`mscli`) supervises `unitree_lidar`, `unitree_lidar_slam`, `video_hub`, `obstacles_avoid`, `basic_service`, and `sbus_handle` independently of `ai_sport`, allowing selective isolation of motion control without losing sensor daemons.<br>- **Baseline DDS traffic hygiene:** Stock background read-only polls (`rt/api/sport/request 1034`, `rt/api/obstacles_avoid/request 1002`) remain active on Domain 0 and must be filtered/ignored in diagnostic monitors and custom command arbitrators. |
| **Must Be Revalidated** | - **Clock-domain synchronization:** `LowState.tick` (MCU tick), `SportModeState` (`sec`/`nsec` wall clock), LiDAR scan timestamps, and camera frames originate in distinct clock domains; tightly coupled ESKF/LIO/VIO requires measured clock-offset estimation or hardware/PTP synchronization.<br>- **Sensor-to-base extrinsics & frame conventions:** IMU orientation, LiDAR/camera-to-trunk transforms, and leg-odometry contact frames must be calibrated and verified on the physical chassis rather than assumed from stock models. |
| **Pitfalls to Avoid** | - **Hidden planners competing for velocity:** Verify `obstacles_avoid` and stock high-level behaviors are explicitly disabled (`enable = 0` or ignored) when running custom perception-driven local planners so command authority remains strictly single-owner.<br>- **Coupling perception drops into unlatched motion:** Perception/odometry dropouts must degrade cleanly into zero-velocity stop or latched damping rather than allowing stale velocity targets to persist. |

---

## 5. Validation Reports & Repository Layout

- **Firmware (`v1.0.0`, frozen at `3fafbab`):** [go2_ps_controller.ino](go2_ps_controller.ino), [config.h](config.h), [ps_mapper.h](ps_mapper.h), [go2_command.h](go2_command.h), [go2_sbus_mapper.h](go2_sbus_mapper.h), [sbus_encoder.h](sbus_encoder.h), [periodic_scheduler.h](periodic_scheduler.h), [go2_transport.h](go2_transport.h), [sketch.yaml](sketch.yaml).
- **Host Regression Tests:** [tests/test_sbus_and_fsm.cpp](tests/test_sbus_and_fsm.cpp) (`45/45` PASS).
- **Experimental Reports (`docs/`):**
  - [docs/go2_sbus_protocol.md](docs/go2_sbus_protocol.md) — Electrical/connector audit, configuration table, and bench integration procedure.
  - [docs/step1_step2_validation_report.md](docs/step1_step2_validation_report.md) — Physical `/dev/ttyS0` reception, `sbus_handle` behavioral findings, and isolated DDS decode archive.
  - [docs/step3a_isolated_dds_report.md](docs/step3a_isolated_dds_report.md) — Isolated DDS action verification (`1002`/`1004`/`1005`/`1001`, zero `Dance1`) and `CH8` toggle limitation.
  - [docs/step3b_button_actuation_report.md](docs/step3b_button_actuation_report.md) — Single-action physical actuation validation with `ai_sport` active.
  - [docs/step4_safety_validation_report.md](docs/step4_safety_validation_report.md) — Static fault injection (`stale_hid`, `bt_disconnect`, `esp_power_loss`) and `SLOW`-gear dynamic stopping latencies.
- **Validation Harnesses (`tools/`):** Serial loopback, concurrent validation, isolated DDS, and Step 3–4 safety test runners (configurable via `GO2_HOST`, `GO2_USER`, `GO2_SSH_KEY`, `GO2_DDS_TAP`).
