# Step 3A Isolated DDS Action Verification Report

**Date / Commit**: `2026-12-11` / firmware commit `db4cac8` (`go2_ps_controller v0.3.0-preint`, `GO2_STANDARD`, `SBUS_DRY_RUN` boot default)  
**Motion State**: Stock motion services released (`MotionSwitcher ReleaseMode -> (0, '')`, `CheckMode -> {"form":"0","name":""}`); `sport_runner` inactive, `ai_sport`/`sport_mode`/`advanced_sport`/`obstacles_avoid` `status:1, enable:0`, `sport_req_subs=0`, `lowcmd_pubs=0`, `sm_pubs=0`.  
**Logs**: `logs/step3a_esp_20261211_163957.log`, `logs/step3a_dds_20261211_163957.jsonl` (not committed raw due to size; 49 MB).

---

## 1. Validated DualSense Sequence -> ESP32 SBUS -> Decoded Go2 DDS Requests

| Step | DualSense Input | ESP32 State / Action / Channels | Go2 `rt/api/sport/request` (`tm`) | Result |
|---|---|---|---|---|
| 1 | `Options` (#1) | `CONNECTED_DISARMED`, `STOP_MOVE`, `CH5=992, CH6=192, CH8=192, CH9=992` | None | **PASS** |
| 2 | `Options` (#2) | `ARMED_IDLE`, `UNLOCK_START`, `CH5=992, CH10=154, CH13=1792` | `api_id=1002` (`BalanceStand`) at `6.236 s` | **PASS** |
| 3 | `R1` x3 (x2 cycles) | `SLOW (192) -> NORMAL (992) -> SPORT (1792) -> SLOW`, `CH9=992` | None (**zero `Dance1` `1022`**) | **PASS** |
| 4a | `D-pad Up` | `ARMED_IDLE`, `STAND_UP`, `CH5=192, CH8=1792, CH9=992` | `api_id=1004` (`StandUp`) at `29.282 s` | **PASS** |
| 4b | `D-pad Down` | `ARMED_IDLE`, `STAND_DOWN`, `CH5=192, CH8=1792, CH9=992` | `api_id=1005` (`StandDown`) at `31.087 s` | **PASS** |
| 5 | `Cross` (centered sticks) | `ARMED_IDLE`, `STOP_MOVE`, `CH1..4=992, CH5=1792, CH8=192, CH9=992` | None (`WC_NONZERO=0`) | **PASS** |
| 6 | `Circle` | `ESTOP_LATCHED`, `DAMP`, `CH5=192, CH6=992, CH8=992, CH9=1792` | `api_id=1001` (`Damp`) at `38.838 s` | **PASS** |

- **DDS Totals**: `ls=47988`, `lc=0`, `sm=0`, `wc=0` (`WC_NONZERO=0`), `api=484`.
- **API Hygiene**: Aside from the 4 expected command requests (`1002`, `1004`, `1005`, `1001`), the only other DDS API traffic observed were background read-only polls already active before SBUS TX started: `rt/api/sport/request` `api_id=1034` (`GetState`) and `rt/api/obstacles_avoid/request` `api_id=1002` (`SwitchGet`, `288` polls). Zero unintended actuation/motion/mode API requests (`Dance1` `1022`, `RecoveryStand` `1006`, `ClassicWalk`, `SwitchGait`, `VUI`, `SwitchJoystick`) occurred.
- *(Script note: `run_step3a_isolated_dds.py` printed `STEP3A_RESULT: FAIL` solely because its summary check did not whitelist those `1034` / `obstacles_avoid 1002` baseline polls; every controller validation criterion passed.)*

---

## 2. Recorded Design Limitation: `CH8` Posture Toggle (`16ch` Mode)

- In `sbus_handle` `16ch` mode, `CH8` (`CH5 <= 499 && CH8 rising > 1060`) is a **single stateful toggle** (internal toggle flag alternating `StandUp (1004)` <-> `StandDown (1005)`), **not** two deterministic commands for standing up vs. lying down.
- Because `sbus_handle` tracks that toggle state internally and does not synchronize it with `ai_sport` transitions initiated by boot auto-stand, the Unitree mobile app, or SDK RPCs:
  - Pressing `D-pad Up` and `D-pad Down` emits the identical SBUS pulse (`CH5=192, CH8=1792`), so the robot toggles rather than enforcing a guaranteed absolute `StandUp` or `StandDown` state.
  - **Implication for final button design**: Treat the `CH8` control explicitly as a single **Posture Toggle (`StandUp / StandDown`)** button (or document both D-pad Up/Down as invoking the same toggle with physical visual confirmation before use), rather than labeling them as independent deterministic Up/Down buttons.

---

## 3. Teardown Verification

- ESP32 automatically disabled TX (`sbus tx off`, `TX frames: 4500` -> restored `SBUS_DRY_RUN`, `estop`).
- `/unitree/sbin/mscli restartservice sbus_handle`: PID changed `83768 -> 119007`, `status:0, enable:1`, `fd3 -> /dev/ttyS0`.
- Post-teardown `2.5 s` DDS check: `ls=1224, lc=0, sm=0, wc=0, sport_req=0` (excluding `1034` polling); `ai_sport`, `sport_mode`, `advanced_sport`, `obstacles_avoid` remained `status:1, enable:0` (`sport_runner` inactive).
