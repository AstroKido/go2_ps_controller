# Unitree Go2 Pro — Final Safety Audit, Configuration Table & First Integration Procedure

> **Current Gate**: `SBUS_DRY_RUN` active at boot (`kSbusTxEnabledAtBoot = false`). Live UART2 SBUS transmission is blocked unless an operator explicitly enters `sbus tx on AUTHORIZED` while disarmed/latched.

---

## 1. Consolidated Configuration & Verification Status Table

| Category | Parameter | Configured Value | Status | Verification Evidence / Unverified Risk |
| :--- | :--- | :--- | :--- | :--- |
| **Target MCU** | Board / Package | ESP32 DevKitC WROOM-32D (`esp32-bluepad32:esp32:esp32`, v4.1.0) | **VERIFIED** | `esptool` chip ID (`ESP32-D0WD-V3 rev 3.1`, 4 MB flash) |
| **Controller** | Bluetooth HID | PS5 DualSense (`VID=0x054c`, `PID=0x0ce6`), Bluepad32 BTstack | **VERIFIED** | 120 s concurrent run: `37,157` reports @ `309.6 Hz`, `max_age=29 ms` |
| **Control Loop** | Scheduler & Cadence | `50 Hz` (`20,000 µs`), non-burst `PeriodicScheduler` | **VERIFIED** | 120 s ESP32 `micros()`: `N=5999`, `first=20011 µs`, `P99=20031 µs`, `max=20039 µs`, `missed=0` |
| **SBUS UART** | Port / Pins | `Serial2` (`UART2`), `TX=GPIO17`, `RX=GPIO16` (loopback only) | **VERIFIED** | Silicon register audit + `GPIO17→GPIO16` loopback (`6000/6000` frames, `0` HW errs) |
| **SBUS Wire** | Baud / Framing / Polarity | `100,000 bps` (`CLKDIV=800.0`), `8E2` (`DL1_EN=1`), `TXD_INV=1` | **VERIFIED** | Same-clock loopback (`0` parity/frame errs) + negative control (`TXD_INV=0` → `0/5` valid); external scope timing **UNVERIFIED** |
| **SBUS Codec** | Frame Format | 25-byte Futaba (`0x0F` ... 16×11-bit ... flags ... `0x00`), `192..992..1792` | **VERIFIED** | Host unit tests (`26/26`) + on-device loopback (`0` byte/channel errors) |
| **Safety FSM** | Boot / Reset / Disconnect / Stale | `DISCONNECTED_FAILSAFE` / `ESTOP_LATCHED` (`estop_=true`), stale `75 ms` | **VERIFIED (SW)** | Host + on-device fault injection (`74.41 ms` stale detect, physical power-off, reconnect, `SW_RESET`); physical robot stop **UNVERIFIED** |
| **Safety Gates** | CLI & Diagnostic Guards | `SBUS_DRY_RUN` default; `sbus tx on AUTHORIZED`; diagnostics blocked when armed/live | **VERIFIED (SW)** | Firmware CLI enforces disarmed + `SBUS_DRY_RUN` for diagnostics/profile changes |
| **Go2 Header** | Physical Connector | **JST GH 1.25 mm, 3-pin** (`Pin 1: NC`, `Pin 2: GND`, `Pin 3: SBUS`) | **VERIFIED (CONNECTOR & GND)** | Physical unit accepted **JST GH 1.25 mm 3-pin** (resolves GH vs PicoBlade); `Pin 2 ↔ GND = 0 Ω`; `Pin 1` left `NC` |
| **Electrical** | Signal Logic Compatibility | ESP32 `3.3 V` CMOS (`GPIO 17`) → Go2 `Pin 3 (SBUS)` (Mac USB powered) | **HAZARD-CHECKED / MARGIN UNVERIFIED** | `Pin 3 ↔ Pin 2`: `OL` Ω, diode `1.6 V` / `0.8 V`, powered static `0 V`, harness `OL`, `GPIO17 ↔ GND = OL`; `V_IH` margin unverified without active TX |
| **Stick Axes** | `CH1..CH4` Neutral & Span | `992` center (`vx=vy=vyaw=pitch=0`), scaled to `192..1792` | **HYPOTHESIS (UNVERIFIED)** | Proportional center `992` is Futaba standard, but axis-to-channel order (`GO2_STANDARD` vs `GO2_UNLEASHED`) and sign polarity are unverified on target Go2 Pro |
| **Aux / Modes** | `CH5..CH16` Action & Idle Values | `CH5=192/992/1792`, `CH6=192/992/1792`, `CH9=992` idle (`1792` DAMP), `CH8=1792` toggle, `CH13=1792` unlock, `CH14..16=992` | **VERIFIED ON DDS (`Step 3A`)** | Isolated DDS verified `UNLOCK_START` (`1002`), `DAMP` (`1001`), `CH9=992` idle (`0 Dance1`), and `CH8` (`CH5<=499`) as a **stateful posture toggle (`1004 <-> 1005`)** rather than deterministic StandUp/StandDown |

---

## 2. Evidence Audit: Go2 Pro Connector & Channel Profiles

- **Reliable Evidence**:
  - Unitree official documentation specifies an unpowered 3-pin SBUS port (`NC / GND / SBUS`, left-to-right) on **Go2 EDU**, and states that **Go2 Pro / Go2 Air** do not officially support external expansion ports.
  - Futaba SBUS wire specification (`100,000 bps`, `8E2`, inverted TTL, 25-byte frame, `failsafe=0x08`, `lost_frame=0x04`) and ESP32 UART2 hardware encoding are verified.
- **Moderate / Indirect Evidence (Not Proof for Target Robot)**:
  - Multiple community projects (`mechzrobotics/Unitree_GO2_SBUS`, `BenCaunt/go2-sbus-unleashed`, `note.com` Go2 Pro/Air builds) report an internal 3-pin `GH 1.25` SBUS header beneath the rear handle on consumer Go2 units, with no return telemetry.
  - Community projects disagree on stick channel order (`GO2_STANDARD`: `CH1=Rx, CH2=Ry, CH3=Ly, CH4=Lx` vs. `GO2_UNLEASHED`: `CH1=Lx, CH2=Ly, CH3=Ry, CH4=Rx`), and auxiliary channel meanings (`CH5..CH13`, `1690`/`154`) vary across firmware revisions and have not been tested on this robot.
- **Finalized Button & Shutdown Design (`CH8` Single Posture Toggle)**:
  - Stock `sbus_handle` `16ch` decoding implements `CH5 <= 499` + `CH8 rising > 1060` as a **single stateful posture toggle** (internal toggle flag alternating `api_id=1004 StandUp <-> 1005 StandDown`) rather than two deterministic StandUp / StandDown commands.
  - Because `sbus_handle` does not resynchronize its internal toggle bit after app/boot/`BalanceStand`/SDK posture changes, the controller exposes **only `D-pad Up` as `POSTURE_TOGGLE` (`CH5=192, CH8=1792`)** with `D-pad Down` unassigned, requiring visual posture observation.
  - **`StandDown` (`api_id=1005`, `mode=5`)** is the designated normal resting and pre-shutdown state.

---

## 3. First Hardware Integration Test Procedure (Suspended / Bench Only)

**Precondition**: Keep `SBUS_DRY_RUN` active. Do **not** enable `sbus tx on AUTHORIZED` until every gate below passes.

### Step A — Electrical & Pinout Verification (ESP32 Disconnected from Robot)
1. Remove the temporary `GPIO17 ↔ GPIO16` loopback jumper from the ESP32 DevKitC.
2. Open the Go2 Pro rear handle cover (robot **OFF**) and confirm the 3-pin `GH 1.25` header is populated and undamaged.
3. **Power-OFF continuity**: Confirm `Pin 2` has `< 1 Ω` to Go2 chassis/battery `GND`, and confirm `Pin 1` is not shorted to `VBAT` or `GND`.
4. **Power-ON gross-hazard & logic compatibility check** (ESP32 still disconnected):
   - Measure DC voltage from `Pin 2 (GND)` to `Pin 1` and `Pin 3`. Abort immediately if `> 5.5 V` (e.g., battery rail).
   - **Do NOT treat `< 5 V` static voltage as proof of 3.3 V compatibility**: check pull-up/pull-down stiffness (e.g., via `10 kΩ` resistor to `GND` / `3.3 V`) and verify logic `V_IH`/`V_IL` compatibility (insert a 3.3 V↔5 V unidirectional buffer/level-shifter if `Pin 3` pulls up to `5 V` or requires `> 3.0 V` high threshold).
5. Power the ESP32 from an **isolated 5 V supply** (USB power bank or dedicated 5 V BEC; never `Pin 1`). Connect only `ESP32 GND ↔ Pin 2` and `ESP32 GPIO 17 ↔ Pin 3` (recommended `220 Ω` series resistor).

### Step B — Mechanical Restraint & Pre-TX Checks
6. Place the Go2 Pro **lying down on a padded mat or rigidly suspended on a test stand with all 4 feet clear of the floor** and a **2 m clear safety perimeter**. Keep the official Unitree handheld remote / App E-STOP immediately at hand.
7. Boot the ESP32 and verify via USB Serial:
   - `Transport: SBUS_DRY_RUN`
   - `state=DISCONNECTED_FAILSAFE`, `fs=1`, `ch1..4=992`
   - Connect DualSense (`[BP32] CONNECTED`) and verify it latches in `ESTOP_LATCHED` (`armed=0`, Red lightbar, zero motion). Do **not** unlatch yet.

### Step C — Explicit Human Authorization & First Observation (Zero Motion)
8. **Explicit Human Authorization Gate**: Only after Steps 1–7 are verified safe and the human operator verbally/explicitly authorizes live SBUS output, enter:
   ```text
   sbus tx on AUTHORIZED
   ```
9. Observe the suspended Go2 Pro for **10 seconds** while staying in `ESTOP_LATCHED` (`fs=0`, `ch1..4=992`, `ch5=192`, `ch6=192`, `ch8=192`). Confirm **zero unexpected joint movement or twitching**.
   - If *any* unexpected movement occurs, immediately enter `sbus tx off`, cut robot power / trigger Unitree E-STOP, and disconnect.
10. Test **disconnect failsafe (`bt disconnect` or PS 10 s power-off)** while still suspended and verify the robot does not enter motion.
11. Only after zero-motion idle & failsafe behavior are confirmed safe on the stand, test `Options` (ack latch → `CONNECTED_DISARMED`) and verify channel-profile response in `SLOW` gear with the robot still suspended off the ground.
