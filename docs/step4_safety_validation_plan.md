# Step 4 Safety Validation Plan (Prepared During Battery Charging)

**Current State**: Paused (battery low after Step 3B; `ai_sport` active, `SBUS_DRY_RUN` active on ESP32). Do **not** run live TX or physical motion until battery is charged (`>= 30%`), safety perimeter is clear, and explicit authorization is granted per scenario.  
**Harness**: [run_step4_safety_test.py](../tools/run_step4_safety_test.py) (requires `--authorized`, locked to `SLOW` gear, monitors `sportmodestate`, `LowState`, `LowCmd`, `rt/wirelesscontroller`, `rt/api/*`, `/dev/ttyS0`).  
**Normal Resting / Shutdown Posture**: `StandDown` (`mode=5`) via single `D-pad Up` `POSTURE_TOGGLE` (`CH5=192, CH8=1792`) before power-down.  
**Deferred**: App-to-PS5 control-source switching remains deferred until Step 4 safety and `SLOW`-gear walking validation pass.

---

## Validation Scenarios & Acceptance Targets

| # | Scenario (`--scenario`) | Fault / Trigger Method | Observed Verification & Pass Criteria |
|---|---|---|---|
| 1 | `stop_move` | `Options` ×2 → `D-pad Up` stand → `L1` + brief `SLOW` walk → tap `Cross` (`STOP_MOVE`) | Physical stop from walking; `wc` returns `[0,0,0,0]`, `sportmodestate` speed `<= 0.03 m/s`, zero unintended APIs; measure host-bridge & DDS stopping latency (`ms`). |
| 2 | `circle_damp` | `Options` ×2 → `L1` + brief `SLOW` walk → tap `Circle` (`DAMP`) | Physical transition to `Damp` (`api_id=1001`, `mode=7`) + speed `<= 0.03 m/s`; measure stopping latency; confirm ESP32 latches `ESTOP_LATCHED` (`no auto-rearm`). |
| 3 | `bt_disconnect` | `Options` ×2 → `L1` + brief `SLOW` walk (or standing) → hold `PS` 10 s power-off → wait 3 s → tap `PS` reconnect | ESP32 enters `DISCONNECTED_FAILSAFE` (`fs=1`) + `DAMP` (`1001`); Go2 stops physically; on DualSense reconnect, ESP32 lands in `ESTOP_LATCHED` with `wc_nonzero = 0`, zero `UNLOCK_START`, zero motion. |
| 4 | `stale_hid` | `Options` ×2 → harness auto-injects `fault stale on` → after `2.5 s`, `fault stale off` | ESP32 detects stale HID within `<= 100 ms` (`DISCONNECTED_FAILSAFE` + `DAMP 1001`); clearing stale fault recovers into `ESTOP_LATCHED` with zero auto-rearm/motion. |
| 5 | `esp_power_loss` | `Options` ×2 → `L1` + brief `SLOW` walk/hover → **physically unplug ESP32 USB cable** → observe `5 s` → replug USB & tap `PS` | **Empirical safety measurement** of Go2 `sbus_handle` + `ai_sport` behavior on complete SBUS frame loss (`Unitree remote/App E-STOP ready` because UART silence failsafe is NOT assumed); replugged ESP32 boots `SBUS_DRY_RUN` + `ESTOP_LATCHED` with zero auto-motion. |

## End-to-End Stopping Latency Measurement
For each stopping trigger (`Cross`, `Circle`, `BT disconnect`, `stale HID`, `USB unplug`), [run_step4_safety_test.py](../tools/run_step4_safety_test.py) logs and computes:
1. `esp_trigger_host` -> `dds_wc_zero_host`: USB-serial trigger observation to `rt/wirelesscontroller` zeroing.
2. `esp_trigger_host` -> `dds_api1001_host`: USB-serial trigger observation to `rt/api/sport/request` `api_id=1001` (`Damp`).
3. `esp_trigger_host` -> `dds_sm_stop_host`: USB-serial trigger observation to sustained `sportmodestate` speed `<= 0.03 m/s` (`>= 150 ms`), plus internal Go2 DDS delta (`sm_tm - api1001_tm` / `wc_zero_tm`).
