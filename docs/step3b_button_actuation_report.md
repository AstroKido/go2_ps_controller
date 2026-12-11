# Step 3B Physical Button Actuation Report (`ai_sport` Active, Zero Walking)

**Baseline Firmware**: Commit `0d96ecb` (`go2_ps_controller v0.3.0-preint`, `GO2_STANDARD`, `SBUS_DRY_RUN` boot default)  
**Harness Commit**: `accff7a` (+ `obstacles_avoid/response` poll classification fix in [run_step3a_isolated_dds.py](../tools/run_step3a_isolated_dds.py))  
**Scope**: Single-action physical validation with `ai_sport` active (`sport_runner` PID `133232`, `sbus_handle` PID `119007`). Zero walking commands (`WC_COUNT=0` across all runs). Emergency-stop and disconnect protection remain deferred to separate dedicated safety tests.

---

## 1. Controlled Restoration of `ai_sport` (`SBUS_DRY_RUN`)
- `SelectMode("ai")` initially returned `7002` (`switcher is busy` stuck in `motion_switcher_service` from an earlier malformed `{name:ai}` RPC JSON parse error `7001`). Restored cleanly via `mscli startservice ai_sport` + `mscli restartservice motion_switcher`; verified `CheckMode -> (0, '{"form":"0","name":"ai"}')`.
- Go2 Pro automatically stood from folded lying posture (`mode=0, bh=0.071 m`) to standing (`mode=9, gait=1, bh=0.311 m`), verified visually before Action 1.

---

## 2. Single-Action Physical Validation Summary

| Action Stage | Button Sequence & ESP32 Channels | `rt/api/sport/request` | Telemetry (`sportmodestate` / `LowState`) | Observed Physical Behavior | Log Files |
|---|---|---|---|---|---|
| **1. `balance_unlock`** | `Options` x2 -> `UNLOCK_START` (`CH5=992, CH13=1792`) | `api_id=1002` (`BalanceStand` at `38.93 s`, `40.03 s`) | `mode=9`, `bh=0.3114 m`, `vel=[0,0,0]` (`MAX_SM_SPEED=0.0682`), `soc=11%` | Remained standing still cleanly | `step3b_balance_unlock_esp_20261211_165737.log` |
| **2. `stop_move`** | `Options` x2 -> `Cross` (`STOP_MOVE`, `CH5=1792, CH8=192, CH1..4=992`) | `1002` on arm (`7.94 s`); zero motion/API on `Cross` | `mode=9`, `bh=0.3115 m`, `vel=[-0.0,0,-0.0]`, `WC=0`, `soc=10%` | Remained standing still cleanly | `step3b_stop_move_esp_20261211_170017.log` |
| **3. `damp`** | `Options` x2 -> `Circle` (`DAMP`, `CH5=192, CH6=992, CH9=1792`) | `1002` on arm (`5.81 s`); `api_id=1001` (`Damp` at `14.43 s`) | `mode=9 -> mode=7`, `bh=0.3110 -> 0.0685 m`, `soc=9%` | Settled safely on ground *(actuation only)* | `step3b_damp_esp_20261211_170234.log` |
| **4. `posture_toggle`** | `Options` x2 -> `D-pad Up` x2 (`CH5=192, CH8=1792`) | `1002` (`4.60 s`), `1004` (`StandUp`, `12.84 s`), `1005` (`StandDown`, `13.98 s`) | `mode=7 -> 9` (`bh=0.0665 -> 0.312 m`) on `1002`; `bh=0.3291 -> 0.0682 m` (`mode=5`) on `1005`, `soc=8%` | Stood up on 2nd `Options`, stayed standing on 1st `D-pad Up`, smoothly laid down on 2nd `D-pad Up` | `step3b_posture_toggle_esp_20261211_170714.log` |

- **UART2 / `ttyS0` Accounting**: Every TX frame reached `/dev/ttyS0` (`180750 -> 233250` `+2100*25`; `-> 255225` `+879*25`; `-> 275675` `+818*25`; `-> 296325` `+826*25`).
- **Safety / Command Hygiene**: `ABORT=None`, `UNEXPECTED_APIS=[]`, `WC_COUNT=0` across all 4 active Step 3B stages. `SBUS_DRY_RUN` automatically restored after each stage.

---

## 3. Confirmed `CH8` & `UNLOCK_START` Operational Notes
- **Stateful `CH8` toggle**: Confirmed physically in Action 4 that `sbus_handle` `CH8` (`CH5<=499, CH8>1060`) alternates its internal toggle flag (`1004 <-> 1005`) without synchronizing against `BalanceStand` (`1002`), App, or boot auto-stand transitions. Treat D-pad Up/Down strictly as a **Posture Toggle** with visual posture confirmation.
- **Stand from Damping on Unlock**: Calling `Options` x2 (`UNLOCK_START` -> `BalanceStand 1002`) while Go2 is damped (`mode=7`) automatically stands the robot up (`0.0665 m -> 0.312 m`).
- **Battery State**: Ended Step 3B resting cleanly (`mode=5`, `bh=0.068 m`) at **`soc=8%` (`27.07 V`)** — recharge before proceeding.

---

## 4. Remaining Deferred Safety & Control Tests (Pre-App-Switch)
1. Recharge Go2 Pro battery (`8%` at end of Step 3B).
2. Dedicated physical emergency-stop / `Circle DAMP` interruption test.
3. Dedicated physical Bluetooth disconnect / stale-HID failsafe test (`DISCONNECTED_FAILSAFE`).
4. `SLOW`-gear deadman (`L1`) + joystick axis polarity/scaling walking verification.
5. Only after items 2–4 pass: App-to-PS5 control-source workflow review.
