# Unitree Go2 Pro — Step 1 & Step 2 Validation Archive & Step 3 Readiness

## 1. Frozen Physical & Serial Interface
- **ESP32**: DevKitC WROOM-32D (`ESP32-D0WD-V3 rev 3.1`), `esp32-bluepad32:esp32:esp32` v4.1.0, firmware `v0.3.0-preint`, Mac USB powered only (XT30 & LM2596 disconnected).
- **Wiring**: **JST GH 1.25 mm 3-pin** (`Pin 1: NC`, `Pin 2: GND`, `Pin 3: SBUS`), `ESP32 GPIO17 (TX2) -> Pin 3`, `ESP32 GND -> Pin 2`.
- **UART2 (`Serial2`)**: `100,000 bps` (`CLKDIV=800.0`), `8E2` (`DL1_EN=1`), `TXD_INV=1`.
- **Default Safety Gate**: `SBUS_DRY_RUN` (`kSbusTxEnabledAtBoot = false`).

---

## 2. Step 1 Evidence — Physical `/dev/ttyS0` Reception (`ESTOP_LATCHED`)
- **Initial failure (diagnostic catch)**: `logs/sbus_rx_test_esp_20261211_151703.log` (`524` TX frames, Go2 `ttyS0 rx:0`) — traced to physical `Pin 1 <-> Pin 3` reversal on connector.
- **Verified pass (wiring fixed)**:
  - ESP32 log: `logs/sbus_rx_test_esp_20261211_153711.log` (`sha256: d9b4c7f642cf5020f72aa0c50da82ab41ea6baf16062f4fa93902b14d21eafc4`)
  - DDS log: `logs/sbus_rx_test_dds_20261211_153711.jsonl` (`sha256: 21820bc753fa82e1a00b84a913ac957fa49d67ef4d6e45dfa676fe9ca0720c1e`)
  - Result: **`521` TX frames** (`13,025` bytes received on Go2 `/dev/ttyS0`: `rx: 0 -> 13025`, `0` errors), `lc=0`, `sm=0`, `wc=0`, `ai_sport` `status:1, enable:0`, restored `SBUS_DRY_RUN`.

---

## 3. Go2 `sbus_handle` Binary Findings (`/unitree/module/sbus_handle/sbus_handle`)
Read-only behavioral analysis of the stock `sbus_handle` service established:
1. **Frame Validation (`sbus_receive`)**: Reads `25` bytes from `/dev/ttyS0` (`100000 8E2`); requires `bytes_read == 25`, `frame[0] == 0x0F`, `frame[24] == 0x00`; ignores `frame[23]` flags byte.
2. **8ch vs 16ch Mode**: Starts in `8ch` mode. When `CH14 != 0 && CH15 != 0`, switches to `16ch` mode (logs `channel_16ch: 1`, which is discarded to `/dev/null` under `master_service`).
3. **Boot Lock Gate**: Motion forwarding returns immediately while the internal boot-lock gate is set. It is cleared only by `BalanceStand` (`rt/api/sport/request` `api_id=1002`), which in `16ch` mode requires **`500 <= CH5 <= 1500`** while **`CH13` transitions `prev == 992 -> >992`**. Once cleared, the gate remains open until `sbus_handle` restarts.
4. **Stick Decoding (`CH1..CH4`) & Zero Suppression (`JoystickWirelessControl`)**:
   - Valid `[100, 2000]`, deadband `[792, 1192] -> 0.0f`, `16ch` divisor `520.0`, quantized to `0.01`.
   - `WirelessController_` layout: `lx = CH4`, `ly = CH3`, `rx = CH1`, `ry = CH2`, `keys = 0`.
   - Zero-value frames (`[0,0,0,0]`) are published once on return to neutral, then suppressed while unchanged at zero.
5. **16ch Discrete Action Requirements (`channel_command`)**:
   - `BalanceStand + Unlock` (`userCmd=5`, `api_id=1002`): `CH5` Mid (`500..1500`), `CH13: 992 -> >992` (**fixed in `go2_sbus_mapper.h` for `GO2_STANDARD` `UNLOCK_START`**).
   - `Damp` (`userCmd=3`, `api_id=1001`): `CH5 <= 499`, `CH6` Mid (`500..1500`), `CH9` rising `> 1060` (note: current `GO2_STANDARD` `DAMP` sends `CH5=192, CH6=192, CH9=992`, which zeros sticks `CH1..4=992` cleanly but does not fire `api_id=1001`).
   - `StandDown` / `StandUp` (`userCmd=1/2`, `api_id=1005/1004` toggle): `CH5 <= 499`, `CH8` rising `> 1060` (note: current `go2_sbus_mapper.h` pulses `CH7` while `CH5=1792`; `CH7` is unused in `16ch` `RobotControl`).
   - `RecoveryStand` (`userCmd=4`, `api_id=1006`): `CH5 > 1500`, `CH10` rising `> 1060`.

---

## 4. Step 2 Evidence — Bounded SBUS Decoding & Teardown
- **Pre-fix firmware fix & tests**:
  - `go2_sbus_mapper.h`: Set `CH5 = 992` (`kGo2Mid`) during `GO2_STANDARD` `UNLOCK_START` (`CH13 = 1792`); expired finished `STOP_MOVE`/`DAMP` pulses before new-action latching.
  - Host unit tests (`tests/test_sbus_and_fsm.cpp`): **`30 passed, 0 failed`**.
  - On-device self-test (`go2_ps_controller.ino`): **`11 passed, 0 failed`**.
- **Authorized decoding test (`tools/run_sbus_decode_test.py --authorized`)**:
  - ESP32 log: `logs/sbus_decode_test_esp_20261211_160808.log` (`sha256: f5ae6ba350d3f69672a2ef551a42c80728b70293508a772fa86d2ec1a5071d7a`)
  - DDS log: `logs/sbus_decode_test_dds_20261211_160808.jsonl` (`sha256: 5a6d756e020ef5f9396414f5c3d53fe1fff76f431354cccfe3c123d44bd0ef2a`)
  - Archived raw DDS bundle: `logs/step1_step2_dds_archive.tar.gz` (`4.1 MB`, contains all 4 `.jsonl` captures from Step 1 & Step 2)
  - Results:
    - **`958` TX frames** -> Go2 `ttyS0` `rx: 44300 -> 68250` (`23,950` bytes = `958 × 25` exact, `0` UART errors).
    - `UNLOCK_START` (`CH5=992, CH13=1792`) -> **`rt/api/sport/request` `api_id=1002`** at `tm=9.336 s`.
    - `rt/wirelesscontroller`: **`117` messages** (`104` nonzero up to `ly=+0.14`, `lx=+0.15`; **`13` zero-value return messages** `[0.0, 0.0, 0.0, 0.0]` on release/centering).
    - `rt/lowcmd = 0`, `rt/sportmodestate = 0`, `ai_sport` remained `status:1, enable:0`, `SBUS_DRY_RUN` restored.
- **Teardown (`tools/run_sbus_decode_test.py --teardown-reset-lock --prev-pid 81085`)**:
  - ESP32 confirmed in `SBUS_DRY_RUN` (`TX frames: 0`), `DISCONNECTED_FAILSAFE`.
  - `/unitree/sbin/mscli restartservice sbus_handle` -> new `PID 83768` (`status:0, enable:1`, `fd3 -> /dev/ttyS0`).
  - `2.5 s` DDS check: `ls=1231, lc=0, sm=0, wc=0, sport_req=0` (excluding background `1034`); `ai_sport` still `status:1, enable:0`.
