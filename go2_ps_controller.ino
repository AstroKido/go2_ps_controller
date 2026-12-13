#include <Bluepad32.h>
#include <Arduino.h>
#include <bt/uni_bt.h>
#include <esp_system.h>

#include "config.h"
#include "go2_command.h"
#include "go2_sbus_mapper.h"
#include "go2_transport.h"
#include "periodic_scheduler.h"
#include "ps_mapper.h"
#include "sbus_encoder.h"

namespace {

ControllerPtr gActiveController = nullptr;
PsGo2Mapper gMapper;
SbusGo2Transport gTransport;
PeriodicScheduler gControlSched;

Go2Command gLastCmd{};
PsInputSnapshot gLatestInput{};

bool gRawDumpEnabled = false;
bool gPairingEnabled = true;
bool gFaultStaleInjected = false;
uint32_t gFaultStaleStartUs = 0;
bool gFaultStaleReported = false;

// Non-blocking Bluetooth pairing recovery & scan-gating state
enum class BtRecoveryStage : uint8_t {
    IDLE = 0,
    STOP_SCAN_AND_DISCONNECT = 1,
    FORGET_KEYS = 2,
    START_SCAN = 3,
};

BtRecoveryStage gBtRecoveryStage = BtRecoveryStage::IDLE;
bool gBtRecoveryClearKeys = false;
uint32_t gBtRecoveryNextMs = 0;
bool gPairingRecoveryIndicator = false;
uint32_t gPairingRecoveryUntilMs = 0;
bool gScanPausePending = false;
bool gScanResumePending = false;

// Runtime BOOT button (GPIO0, active-LOW) debounced long-press detector
bool gBootIgnoreUntilRelease = false;
bool gBootDebouncedLow = false;
bool gBootLastRawLow = false;
uint32_t gBootLastEdgeMs = 0;
uint32_t gBootPressStartMs = 0;
bool gBootLongPressFired = false;

uint32_t gLastRawDumpMs = 0;
uint32_t gLastLedBlinkMs = 0;
bool gLedState = false;
String gSerialLine;

void startPairingRecovery(bool clearKeys, const char* reason, uint32_t nowMs) {
    // Always enforce non-motion safety before touching Bluetooth links/keys
    gMapper.triggerExternalEstop();
    gMapper.resetToSafe(true);
    gScanPausePending = false;
    gScanResumePending = false;

    gBtRecoveryClearKeys = clearKeys;
    gBtRecoveryStage = BtRecoveryStage::STOP_SCAN_AND_DISCONNECT;
    gBtRecoveryNextMs = nowMs;
    gPairingRecoveryIndicator = true;
    gPairingRecoveryUntilMs = nowMs + go2cfg::kPairingRecoveryWindowMs;

    Serial.printf("[BT:RECOVERY] Triggered (%s) | clear_keys=%s -> ESTOP/FAILSAFE & fresh discovery\n",
                  reason, clearKeys ? "YES" : "NO");
}

void serviceBluetoothRecovery(uint32_t nowMs) {
    if (gPairingRecoveryIndicator &&
        static_cast<int32_t>(nowMs - gPairingRecoveryUntilMs) >= 0) {
        gPairingRecoveryIndicator = false;
        Serial.println("[BT:RECOVERY] Pairing indicator window elapsed (discovery remains ready).");
    }

    if (gBtRecoveryStage != BtRecoveryStage::IDLE) {
        if (static_cast<int32_t>(nowMs - gBtRecoveryNextMs) < 0) {
            return;
        }
        switch (gBtRecoveryStage) {
            case BtRecoveryStage::STOP_SCAN_AND_DISCONNECT:
                if (gActiveController && gActiveController->isConnected()) {
                    gActiveController->disconnect();
                }
                gPairingEnabled = false;
                BP32.enableNewBluetoothConnections(false);
                gBtRecoveryStage = gBtRecoveryClearKeys
                                       ? BtRecoveryStage::FORGET_KEYS
                                       : BtRecoveryStage::START_SCAN;
                gBtRecoveryNextMs = nowMs + 200;
                break;

            case BtRecoveryStage::FORGET_KEYS:
                BP32.forgetBluetoothKeys();
                Serial.println("[BT:RECOVERY] Cleared stored Bluetooth link keys.");
                gBtRecoveryStage = BtRecoveryStage::START_SCAN;
                gBtRecoveryNextMs = nowMs + 250;
                break;

            case BtRecoveryStage::START_SCAN:
                gPairingEnabled = true;
                BP32.enableNewBluetoothConnections(true);
                gBtRecoveryStage = BtRecoveryStage::IDLE;
                Serial.println("[BT:RECOVERY] Discovery restarted. Pair DualSense: OFF -> hold PS+Circle (Slot 2) or PS+Create >5s.");
                break;

            default:
                gBtRecoveryStage = BtRecoveryStage::IDLE;
                break;
        }
        return;
    }

    if (gScanPausePending) {
        gScanPausePending = false;
        gPairingEnabled = false;
        BP32.enableNewBluetoothConnections(false);
    } else if (gScanResumePending) {
        gScanResumePending = false;
        gPairingEnabled = true;
        BP32.enableNewBluetoothConnections(true);
    }
}

void pollBootRecoveryButton(uint32_t nowMs) {
    const bool rawLow = (digitalRead(go2cfg::kBootButtonPin) == LOW);
    if (rawLow != gBootLastRawLow) {
        gBootLastRawLow = rawLow;
        gBootLastEdgeMs = nowMs;
    }
    if ((nowMs - gBootLastEdgeMs) < go2cfg::kBootDebounceMs) {
        return;
    }
    if (rawLow != gBootDebouncedLow) {
        gBootDebouncedLow = rawLow;
        if (gBootDebouncedLow) {
            if (!gBootIgnoreUntilRelease) {
                gBootPressStartMs = nowMs;
                gBootLongPressFired = false;
            }
        } else {
            gBootIgnoreUntilRelease = false;
            gBootLongPressFired = false;
        }
    }

    if (gBootDebouncedLow && !gBootIgnoreUntilRelease && !gBootLongPressFired) {
        if ((nowMs - gBootPressStartMs) >= go2cfg::kBootLongPressMs) {
            gBootLongPressFired = true;
            startPairingRecovery(true, "BOOT GPIO0 3s long-press", nowMs);
        }
    }
}

const char* resetReasonToString(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON:  return "POWERON";
        case ESP_RST_EXT:      return "EXT_PIN";
        case ESP_RST_SW:       return "SW_RESET";
        case ESP_RST_PANIC:    return "PANIC";
        case ESP_RST_INT_WDT:  return "INT_WDT";
        case ESP_RST_TASK_WDT: return "TASK_WDT";
        case ESP_RST_WDT:      return "OTHER_WDT";
        case ESP_RST_BROWNOUT: return "BROWNOUT";
        default:               return "OTHER";
    }
}

void applyControllerFeedback(ControllerPtr ctl, const FeedbackRequest& fb) {
    if (!ctl || !ctl->isConnected()) {
        return;
    }
    if (fb.updateLed) {
        ctl->setColorLED(fb.r, fb.g, fb.b);
    }
    if (fb.rumble) {
        ctl->playDualRumble(0, fb.rumbleDurationMs, fb.rumbleWeak, fb.rumbleStrong);
    }
}

void onConnectedController(ControllerPtr ctl) {
    if (gActiveController != nullptr) {
        Serial.printf("[BP32] Ignoring extra controller idx=%d (already have active controller)\n",
                      ctl->index());
        return;
    }

    gActiveController = ctl;
    gPairingRecoveryIndicator = false;
    gScanResumePending = false;
    gScanPausePending = true;  // Pause inquiry scan while connected; resumes cleanly on disconnect
    gMapper.resetToSafe(true);  // Always latch ESTOP_LATCHED on connect; requires explicit Options ack
    gLatestInput = PsInputSnapshot{};
    gLatestInput.connected = true;
    gLatestInput.lastUpdateMs = millis();

    ControllerProperties props = ctl->getProperties();
    Serial.printf(
        "[BP32] CONNECTED: idx=%d model=\"%s\" VID=0x%04x PID=0x%04x BT=%02X:%02X:%02X:%02X:%02X:%02X\n",
        ctl->index(),
        ctl->getModelName().c_str(),
        props.vendor_id,
        props.product_id,
        props.btaddr[0], props.btaddr[1], props.btaddr[2],
        props.btaddr[3], props.btaddr[4], props.btaddr[5]);

    ctl->setPlayerLEDs(0x01);
    ctl->setColorLED(255, 140, 0);
    ctl->playDualRumble(0, 140, 0x70, 0x30);
}

void onDisconnectedController(ControllerPtr ctl) {
    if (gActiveController == ctl) {
        Serial.printf("[BP32] DISCONNECTED: idx=%d -> FAILSAFE DAMP\n", ctl->index());
        gActiveController = nullptr;
        gLatestInput.connected = false;
        gScanPausePending = false;
        if (gBtRecoveryStage == BtRecoveryStage::IDLE) {
            gScanResumePending = true;  // Force clean false->true inquiry scan restart on disconnect
        }
        gTransport.validator().resetHidTimingOnDisconnect();
    } else {
        Serial.printf("[BP32] Disconnected non-active controller idx=%d\n", ctl->index());
    }
}

void snapshotFromBluepad(ControllerPtr ctl, uint32_t nowMs) {
    gLatestInput.connected = true;
    gLatestInput.axisLX = ctl->axisX();
    gLatestInput.axisLY = ctl->axisY();
    gLatestInput.axisRX = ctl->axisRX();
    gLatestInput.axisRY = ctl->axisRY();
    gLatestInput.l2Analog = ctl->brake();
    gLatestInput.r2Analog = ctl->throttle();
    gLatestInput.dpad = ctl->dpad();
    gLatestInput.buttons = ctl->buttons();
    gLatestInput.miscButtons = ctl->miscButtons();
    gLatestInput.battery = ctl->battery();
    gLatestInput.lastUpdateMs = nowMs;
}

void dumpRawGamepad(ControllerPtr ctl) {
    Serial.printf(
        "[RAW] idx=%d bat=%u dpad=0x%02x btn=0x%04x misc=0x%02x "
        "L=(%4ld,%4ld) R=(%4ld,%4ld) L2=%4ld R2=%4ld\n",
        ctl->index(),
        ctl->battery(),
        ctl->dpad(),
        ctl->buttons(),
        ctl->miscButtons(),
        static_cast<long>(ctl->axisX()),
        static_cast<long>(ctl->axisY()),
        static_cast<long>(ctl->axisRX()),
        static_cast<long>(ctl->axisRY()),
        static_cast<long>(ctl->brake()),
        static_cast<long>(ctl->throttle()));
}

void printBanner() {
    const uint8_t* addr = BP32.localBdAddress();
    const esp_reset_reason_t rr = esp_reset_reason();
    Serial.println();
    Serial.println("============================================================");
    Serial.printf("  %s v%s (%s)\n",
                  go2cfg::kFirmwareName,
                  go2cfg::kFirmwareVersion,
                  BP32.firmwareVersion());
    Serial.printf("  Reset:     %s (%d) | Chip: %s rev %d @ %lu MHz | Heap: %lu B\n",
                  resetReasonToString(rr),
                  static_cast<int>(rr),
                  ESP.getChipModel(),
                  ESP.getChipRevision(),
                  static_cast<unsigned long>(ESP.getCpuFreqMHz()),
                  static_cast<unsigned long>(ESP.getFreeHeap()));
    Serial.printf("  Transport: %s | UART2 TX=GPIO%d RX=GPIO%d (100000 8E2 INV)\n",
                  gTransport.name(),
                  go2cfg::kSbusTxPin,
                  go2cfg::kSbusRxPin);
    Serial.printf("  Profile:   %s | Hardware SBUS TX: %s | Stale limit: %lu ms\n",
                  sbusProfileToString(gTransport.profile()),
                  gTransport.txEnabled() ? "LIVE" : "GATED OFF (SBUS_DRY_RUN)",
                  static_cast<unsigned long>(go2cfg::kFailsafeTimeoutMs));
    Serial.printf("  BT Addr:   %02X:%02X:%02X:%02X:%02X:%02X | Discovery: %s | Recovery: %s\n",
                  addr[0], addr[1], addr[2], addr[3], addr[4], addr[5],
                  uni_bt_enable_new_connections_is_enabled() ? "ON" : "OFF",
                  gPairingRecoveryIndicator ? "ACTIVE" : "OFF");
    Serial.println("  Supports DualSense & DualShock 4. Type 'help' for CLI commands.");
    Serial.println("============================================================");
}

void printHelp() {
    Serial.println("Serial CLI commands:");
    Serial.println("  help                    - Show commands & PlayStation -> Go2 mapping");
    Serial.println("  status                  - Show system, Bluetooth, controller, FSM & SBUS state");
    Serial.println("  validate start [sec]    - Non-blocking concurrent 50 Hz SBUS loopback (default 120s)");
    Serial.println("  validate stop           - Stop active validation early and print report");
    Serial.println("  sbus check              - Verify UART2 100k 8E2 INV registers & polarity negative test");
    Serial.println("  sbus tx on AUTHORIZED   - Enable live UART2 TX (requires disarmed + explicit token)");
    Serial.println("  sbus tx off             - Disable physical UART2 SBUS output (SBUS_DRY_RUN)");
    Serial.println("  sbus hex on|off         - Toggle 10 Hz raw 25-byte SBUS hex dump");
    Serial.println("  sbus profile standard   - Select GO2_STANDARD channel layout (unverified on robot)");
    Serial.println("  sbus profile unleashed  - Select GO2_UNLEASHED channel layout (unverified on robot)");
    Serial.println("  fault stale on|off      - Inject/clear stale HID report fault (test <=100ms timeout)");
    Serial.println("  bt disconnect           - Force disconnect active Bluetooth controller");
    Serial.println("  reboot                  - Clean software restart of ESP32");
    Serial.println("  stream on|off           - Toggle 10 Hz human telemetry");
    Serial.println("  json on|off             - Toggle 10 Hz NDJSON telemetry");
    Serial.println("  raw on|off              - Toggle 10 Hz raw Bluepad32 controller dump");
    Serial.println("  pair on|off             - Restart/disable Bluetooth pairing discovery (keeps keys)");
    Serial.println("  forget                  - Clear BT keys, disconnect & restart fresh pairing discovery");
    Serial.println("  keys                    - List stored Bluepad32 Bluetooth link keys");
    Serial.println("  BOOT button (hold 3s)   - Standalone pairing recovery (E-STOP + clear keys + discovery)");
    Serial.println("  estop                   - Trigger software E-STOP / DAMP immediately");
    Serial.println("  selftest                - Run on-device scheduler, FSM & SBUS self-test");
    Serial.println("PlayStation -> Go2 Pro Button Design (GO2_STANDARD):");
    Serial.println("  Options (x2)            - Unlatch E-STOP -> Arm + UNLOCK_START (BalanceStand 1002)");
    Serial.println("  L1 (hold) + Sticks      - Deadman walk/yaw/pitch (release L1 -> zero velocity)");
    Serial.println("  R1                      - Cycle gear SLOW -> NORMAL -> SPORT");
    Serial.println("  Cross                   - Zero-speed STOP_MOVE");
    Serial.println("  Circle or L1+R1         - Latched ESTOP / DAMP (1001)");
    Serial.println("  D-pad Up                - Single CH8 POSTURE_TOGGLE (StandUp 1004 <-> StandDown 1005)");
    Serial.println("  D-pad Down              - Unassigned (use D-pad Up toggle to reach StandDown rest/shutdown)");
}

void printStatus() {
    const uint8_t* addr = BP32.localBdAddress();
    const esp_reset_reason_t rr = esp_reset_reason();
    Serial.println("--- STATUS ---");
    Serial.printf("Firmware:   %s v%s | %s\n",
                  go2cfg::kFirmwareName, go2cfg::kFirmwareVersion, BP32.firmwareVersion());
    Serial.printf("System:     uptime=%lu ms | reset=%s | heap=%lu B | missed_ticks=%lu\n",
                  static_cast<unsigned long>(millis()),
                  resetReasonToString(rr),
                  static_cast<unsigned long>(ESP.getFreeHeap()),
                  static_cast<unsigned long>(gControlSched.missedDeadlines()));
    Serial.printf("Transport:  %s | Profile: %s | TX frames: %lu | stale_fault=%s\n",
                  gTransport.name(),
                  sbusProfileToString(gTransport.profile()),
                  static_cast<unsigned long>(gTransport.txFrameCount()),
                  gFaultStaleInjected ? "INJECTED" : "OFF");
    Serial.printf("BT Addr:    %02X:%02X:%02X:%02X:%02X:%02X | Discovery: %s | Recovery: %s\n",
                  addr[0], addr[1], addr[2], addr[3], addr[4], addr[5],
                  uni_bt_enable_new_connections_is_enabled() ? "ON" : "OFF",
                  gPairingRecoveryIndicator ? "ACTIVE" : "OFF");
    if (gActiveController && gActiveController->isConnected()) {
        const uint32_t ageMs = millis() - gLatestInput.lastUpdateMs;
        Serial.printf("Controller: CONNECTED (%s, idx=%d, bat=%u/255, age=%lu ms)\n",
                      gActiveController->getModelName().c_str(),
                      gActiveController->index(),
                      gActiveController->battery(),
                      static_cast<unsigned long>(ageMs));
    } else {
        Serial.println("Controller: NONE (waiting for DualSense / DualShock 4)");
    }
    SbusGo2Transport::printHuman(gLastCmd, gTransport.lastFrame(), gTransport.txEnabled(), "STATE");
    SbusGo2Transport::printSbusHex(gTransport.lastPacket(), gTransport.lastFrame());
}

void runSelfTest() {
    Serial.println("[SELFTEST] Starting Scheduler + Safety FSM + SBUS codec self-test...");
    int passed = 0;
    int failed = 0;
    auto check = [&](const char* label, bool cond) {
        if (cond) {
            passed++;
            Serial.printf("  [PASS] %s\n", label);
        } else {
            failed++;
            Serial.printf("  [FAIL] %s\n", label);
        }
    };

    // 1. PeriodicScheduler first-frame & anti-burst check
    PeriodicScheduler sc;
    sc.start(100000, 20000, true);
    uint32_t iv = 0;
    bool hasIv = false;
    bool f0 = sc.poll(100780, &iv, &hasIv);  // Delayed 780 us after start()
    bool tooEarly = sc.poll(120000, &iv, &hasIv);  // Would fire early if buggy!
    bool f1 = sc.poll(120780, &iv, &hasIv);        // Exactly +20,000 us after f0
    check("Scheduler eliminates short first-frame interval", f0 && !tooEarly && f1 && hasIv && iv == 20000);

    // Missed deadline anti-burst check (stall by 65 ms -> only 1 fire, no burst!)
    bool f2 = sc.poll(185780, &iv, &hasIv);
    bool burst = sc.poll(185790, &iv, &hasIv);
    check("Scheduler prevents burst after missed deadline",
          f2 && !burst && sc.missedDeadlines() >= 2);

    // 2. SBUS 25-byte codec round-trip
    sbus::Frame tx{};
    tx.setAllNeutral();
    for (size_t i = 0; i < 16; ++i) tx.ch[i] = static_cast<uint16_t>((i * 131 + 192) & 0x07FF);
    tx.failsafe = true;
    tx.lostFrame = true;
    uint8_t pkt[sbus::kFrameSize];
    sbus::encode(tx, pkt);
    sbus::Frame rx{};
    bool rtOk = sbus::decode(pkt, rx) && rx.failsafe && rx.lostFrame;
    for (size_t i = 0; i < 16 && rtOk; ++i) {
        if (rx.ch[i] != tx.ch[i]) rtOk = false;
    }
    check("SBUS 25-byte encode/decode round-trip", rtOk);

    // 3. Stale input detection <= 100 ms, latched non-motion recovery, and stop override
    PsGo2Mapper m;
    m.resetToSafe(true);
    PsInputSnapshot in{};
    in.connected = true;
    in.lastUpdateMs = 1000;
    Go2Command c = m.update(in, 1000);
    check("Boot/connect enters ESTOP_LATCHED (latched non-motion)",
          c.state == SafetyState::ESTOP_LATCHED && !c.armed && c.normVx == 0.0f);

    // Ack latch -> CONNECTED_DISARMED (still disarmed), then second Options -> ARMED_IDLE
    in.miscButtons = PsInputSnapshot::kMiscOptions;
    in.lastUpdateMs = 1020;
    c = m.update(in, 1020);
    check("First Options acks latch into CONNECTED_DISARMED",
          c.state == SafetyState::CONNECTED_DISARMED && !c.armed);

    in.miscButtons = 0;
    in.lastUpdateMs = 1040;
    m.update(in, 1040);
    in.miscButtons = PsInputSnapshot::kMiscOptions;
    in.lastUpdateMs = 1060;
    c = m.update(in, 1060);
    Go2SbusMapper sm;
    sbus::Frame uf = sm.buildFrame(c);
    check("Second Options arms into ARMED_IDLE with GO2_STANDARD CH5=992, CH13=1792",
          c.state == SafetyState::ARMED_IDLE && c.action == Go2Action::UNLOCK_START &&
          uf.ch[4] == 992 && uf.ch[12] == 1792 && uf.ch[13] == 992 && uf.ch[14] == 992);
    in.miscButtons = 0;
    in.lastUpdateMs = 1380;
    c = m.update(in, 1380);
    uf = sm.buildFrame(c);
    check("After 300ms unlock pulse expires: CH5=1792, CH13=992, CH9=992",
          uf.ch[4] == 1792 && uf.ch[12] == 992 && uf.ch[8] == 992);

    in.miscButtons = 0;
    in.buttons = PsInputSnapshot::kBtnL1;
    in.axisLY = -512;
    in.lastUpdateMs = 1080;
    c = m.update(in, 1080);
    check("Active motion with L1", c.state == SafetyState::ARMED_ACTIVE && c.normVx > 0.0f);

    // Conflicting motion + Cross STOP_MOVE -> stop wins immediately
    in.buttons = PsInputSnapshot::kBtnL1 | PsInputSnapshot::kBtnCross;
    in.lastUpdateMs = 1100;
    c = m.update(in, 1100);
    check("Conflicting motion + Cross STOP_MOVE -> zero velocity immediately",
          c.normVx == 0.0f && c.action == Go2Action::STOP_MOVE);

    // Clear Cross -> back to active, then freeze lastUpdateMs -> detected within 100 ms!
    in.buttons = PsInputSnapshot::kBtnL1;
    in.lastUpdateMs = 1120;
    m.update(in, 1120);
    c = m.update(in, 1200);  // 80 ms stale (>= 75 ms limit, <= 100 ms acceptance)
    check("Stale HID input detected within 100 ms -> DISCONNECTED_FAILSAFE + latched",
          c.state == SafetyState::DISCONNECTED_FAILSAFE && c.failsafe && c.estop && c.normVx == 0.0f);

    // Fresh packets resume -> MUST land in ESTOP_LATCHED (never auto-rearms, never auto-clears)
    in.lastUpdateMs = 1220;
    c = m.update(in, 1220);
    check("Recovery from stale input enters ESTOP_LATCHED (no auto-rearm/unlatch)",
          c.state == SafetyState::ESTOP_LATCHED && !c.armed && c.normVx == 0.0f);

    // Clear stale DAMP pulse -> re-unlatch + re-arm for GO2_STANDARD action channel checks
    in.buttons = 0;
    in.miscButtons = 0;
    in.dpad = 0;
    in.axisLY = 0;
    in.lastUpdateMs = 1540;
    c = m.update(in, 1540);
    uf = sm.buildFrame(c);
    check("Settled ESTOP_LATCHED has CH5=192, CH6=192, CH8=192, CH9=992",
          uf.ch[4] == 192 && uf.ch[5] == 192 && uf.ch[7] == 192 && uf.ch[8] == 992);

    in.miscButtons = PsInputSnapshot::kMiscOptions;
    in.lastUpdateMs = 1560;
    c = m.update(in, 1560);
    sm.buildFrame(c);
    in.miscButtons = 0;
    in.lastUpdateMs = 1900;
    c = m.update(in, 1900);
    sm.buildFrame(c);  // Expire unlatch STOP_MOVE pulse cleanly
    in.miscButtons = PsInputSnapshot::kMiscOptions;
    in.lastUpdateMs = 1920;
    c = m.update(in, 1920);
    sm.buildFrame(c);
    in.miscButtons = 0;
    in.lastUpdateMs = 2260;
    m.update(in, 2260);

    // R1 -> NORMAL gear MUST keep CH9=992 (no unintended Dance1)
    in.buttons = PsInputSnapshot::kBtnR1;
    in.lastUpdateMs = 2280;
    c = m.update(in, 2280);
    uf = sm.buildFrame(c);
    check("NORMAL gear armed idle keeps CH6=992, CH9=992 (no Dance1)",
          c.state == SafetyState::ARMED_IDLE && uf.ch[5] == 992 && uf.ch[8] == 992);
    in.buttons = 0;

    // D-pad Up single CH8 POSTURE_TOGGLE -> CH5=192, CH8=1792; D-pad Down intentionally unassigned
    in.dpad = PsInputSnapshot::kDpadUp;
    in.lastUpdateMs = 2300;
    c = m.update(in, 2300);
    uf = sm.buildFrame(c);
    check("D-pad Up POSTURE_TOGGLE emits CH5=192, CH8=1792, CH9=992",
          c.action == Go2Action::POSTURE_TOGGLE && uf.ch[4] == 192 && uf.ch[7] == 1792 && uf.ch[8] == 992);

    in.dpad = 0;
    in.lastUpdateMs = 2640;
    c = m.update(in, 2640);
    uf = sm.buildFrame(c);
    in.dpad = PsInputSnapshot::kDpadDown;
    in.lastUpdateMs = 2660;
    c = m.update(in, 2660);
    uf = sm.buildFrame(c);
    check("D-pad Down is unassigned (stays NONE, CH5=1792, CH8=992)",
          c.action == Go2Action::NONE && uf.ch[4] == 1792 && uf.ch[7] == 992 && uf.ch[8] == 992);

    // Circle DAMP -> CH5=192, CH6=992, CH8=992, CH9=1792 then settles CH6=192, CH9=992
    in.dpad = 0;
    in.buttons = PsInputSnapshot::kBtnCircle;
    in.lastUpdateMs = 2700;
    c = m.update(in, 2700);
    uf = sm.buildFrame(c);
    check("Circle DAMP emits CH5=192, CH6=992, CH8=992, CH9=1792",
          c.state == SafetyState::ESTOP_LATCHED && c.action == Go2Action::DAMP &&
          uf.ch[4] == 192 && uf.ch[5] == 992 && uf.ch[7] == 992 && uf.ch[8] == 1792);

    in.buttons = 0;
    in.lastUpdateMs = 3040;
    c = m.update(in, 3040);
    uf = sm.buildFrame(c);
    check("Circle DAMP settles to CH5=192, CH6=192, CH8=192, CH9=992",
          uf.ch[4] == 192 && uf.ch[5] == 192 && uf.ch[7] == 192 && uf.ch[8] == 992);

    Serial.printf("[SELFTEST] Complete: %d passed, %d failed\n", passed, failed);
}

void handleSerialCommand(String line) {
    line.trim();
    if (line.isEmpty()) {
        return;
    }

    String lower = line;
    lower.toLowerCase();

    if (lower == "help" || lower == "?") {
        printHelp();
    } else if (lower == "status") {
        printStatus();
    } else if (lower == "sbus check") {
        if (gMapper.isArmed() || gTransport.txEnabled() || gTransport.validator().isActive()) {
            Serial.println("[CLI] REFUSED: 'sbus check' requires SBUS_DRY_RUN and disarmed state.");
        } else {
            gTransport.verifyUart2ConfigAndPolarity();
        }
    } else if (lower == "validate start" || lower.startsWith("validate start ")) {
        if (gMapper.isArmed() || gTransport.txEnabled()) {
            Serial.println("[CLI] REFUSED: 'validate start' requires SBUS_DRY_RUN and disarmed state.");
            return;
        }
        uint32_t sec = 120;
        if (lower.startsWith("validate start ")) {
            String arg = lower.substring(15);
            arg.trim();
            const long v = arg.toInt();
            if (v > 0) sec = static_cast<uint32_t>(v);
        }
        if (gTransport.verifyUart2ConfigAndPolarity() &&
            gTransport.validator().start(sec, micros(), &gTransport.hwErrors())) {
            const uint32_t schedStartUs = micros();
            gControlSched.start(schedStartUs, go2cfg::kControlLoopPeriodUs, true);
            gTransport.validator().resetStartTime(schedStartUs);
            gTransport.validator().setMissedDeadlinesBaseline(gControlSched.missedDeadlines());
        }
    } else if (lower == "validate stop") {
        gTransport.validator().stopNow(micros(), gControlSched.missedDeadlines());
        gTransport.setTxEnabled(false);
        Serial.println("[CLI] Validation stopped; restored SBUS_DRY_RUN.");
    } else if (lower == "fault stale on") {
        gFaultStaleInjected = true;
        gFaultStaleStartUs = micros();
        gFaultStaleReported = false;
        Serial.printf("[FAULT] Stale HID fault INJECTED at t=%lu ms (freezing input timestamp)\n",
                      static_cast<unsigned long>(millis()));
    } else if (lower == "fault stale off") {
        gFaultStaleInjected = false;
        gFaultStaleReported = false;
        Serial.printf("[FAULT] Stale HID fault CLEARED at t=%lu ms\n",
                      static_cast<unsigned long>(millis()));
    } else if (lower == "bt disconnect") {
        if (gActiveController && gActiveController->isConnected()) {
            Serial.println("[FAULT] Forcing Bluetooth disconnect of active controller...");
            gActiveController->disconnect();
        } else {
            Serial.println("[FAULT] No active Bluetooth controller to disconnect.");
        }
    } else if (lower == "reboot") {
        Serial.println("[CLI] Rebooting ESP32 cleanly...");
        Serial.flush();
        delay(50);
        ESP.restart();
    } else if (lower == "stream on") {
        gTransport.setHumanStream(true);
        Serial.println("[CLI] Human telemetry stream: ON");
    } else if (lower == "stream off") {
        gTransport.setHumanStream(false);
        Serial.println("[CLI] Human telemetry stream: OFF");
    } else if (lower == "json on") {
        gTransport.setJsonStream(true);
        Serial.println("[CLI] NDJSON telemetry stream: ON");
    } else if (lower == "json off") {
        gTransport.setJsonStream(false);
        Serial.println("[CLI] NDJSON telemetry stream: OFF");
    } else if (lower == "sbus hex on") {
        gTransport.setSbusHexStream(true);
        Serial.println("[CLI] Raw 25-byte SBUS hex stream: ON");
    } else if (lower == "sbus hex off") {
        gTransport.setSbusHexStream(false);
        Serial.println("[CLI] Raw 25-byte SBUS hex stream: OFF");
    } else if (lower == "sbus tx on authorized") {
        if (gMapper.isArmed() || gTransport.validator().isActive()) {
            Serial.println("[CLI] REFUSED: Enable SBUS TX only while disarmed/latched and idle.");
        } else {
            gTransport.setTxEnabled(true);
            Serial.printf("[CLI] AUTHORIZED: Physical UART2 SBUS TX on GPIO%d ENABLED\n", go2cfg::kSbusTxPin);
        }
    } else if (lower == "sbus tx on") {
        Serial.println("[CLI] REFUSED: Explicit human authorization required ('sbus tx on AUTHORIZED'). Staying in SBUS_DRY_RUN.");
    } else if (lower == "sbus tx off") {
        gTransport.setTxEnabled(false);
        Serial.println("[CLI] Physical UART2 SBUS TX: DISABLED (SBUS_DRY_RUN)");
    } else if (lower == "sbus profile standard") {
        if (gMapper.isArmed() || gTransport.txEnabled()) {
            Serial.println("[CLI] REFUSED: Change SBUS profile only while disarmed in SBUS_DRY_RUN.");
        } else {
            gTransport.setProfile(SbusChannelProfile::GO2_STANDARD);
            Serial.println("[CLI] SBUS profile set to GO2_STANDARD");
        }
    } else if (lower == "sbus profile unleashed") {
        if (gMapper.isArmed() || gTransport.txEnabled()) {
            Serial.println("[CLI] REFUSED: Change SBUS profile only while disarmed in SBUS_DRY_RUN.");
        } else {
            gTransport.setProfile(SbusChannelProfile::GO2_UNLEASHED);
            Serial.println("[CLI] SBUS profile set to GO2_UNLEASHED");
        }
    } else if (lower == "raw on") {
        gRawDumpEnabled = true;
        Serial.println("[CLI] Raw Bluepad32 dump: ON");
    } else if (lower == "raw off") {
        gRawDumpEnabled = false;
        Serial.println("[CLI] Raw Bluepad32 dump: OFF");
    } else if (lower == "pair on") {
        startPairingRecovery(false, "CLI pair on", millis());
    } else if (lower == "pair off") {
        gBtRecoveryStage = BtRecoveryStage::IDLE;
        gPairingRecoveryIndicator = false;
        gScanResumePending = false;
        gPairingEnabled = false;
        BP32.enableNewBluetoothConnections(false);
        Serial.println("[CLI] Bluetooth pairing discovery: OFF");
    } else if (lower == "forget") {
        startPairingRecovery(true, "CLI forget", millis());
    } else if (lower == "keys") {
        Serial.println("[CLI] Requesting stored Bluepad32 link keys...");
        uni_bt_list_keys_safe();
    } else if (lower == "estop") {
        gMapper.triggerExternalEstop();
        Serial.println("[CLI] Software E-STOP triggered -> ESTOP_LATCHED / DAMP");
    } else if (lower == "selftest") {
        runSelfTest();
    } else {
        Serial.printf("[CLI] Unknown command: '%s' (type 'help')\n", line.c_str());
    }
}

void pollSerialCli() {
    while (Serial.available() > 0) {
        const char ch = static_cast<char>(Serial.read());
        if (ch == '\r' || ch == '\n') {
            if (!gSerialLine.isEmpty()) {
                handleSerialCommand(gSerialLine);
                gSerialLine = "";
            }
        } else if (gSerialLine.length() < 96) {
            gSerialLine += ch;
        }
    }
}

void updateStatusLed(uint32_t nowMs) {
    // 1. Immediate tactile feedback while BOOT button is held toward 3s long-press
    if (gBootDebouncedLow && !gBootIgnoreUntilRelease && !gBootLongPressFired &&
        (nowMs - gBootPressStartMs) >= 150) {
        const bool on = ((nowMs / 50) % 2) == 0;
        digitalWrite(go2cfg::kStatusLedPin, on ? HIGH : LOW);
        return;
    }

    // 2. Armed states: solid ON
    if (gLastCmd.state == SafetyState::ARMED_ACTIVE ||
        gLastCmd.state == SafetyState::ARMED_IDLE) {
        digitalWrite(go2cfg::kStatusLedPin, HIGH);
        return;
    }

    // 3. Disconnected pairing recovery mode: double-blink every 1000 ms
    //    (ON 100ms, OFF 100ms, ON 100ms, OFF 700ms)
    if (gLastCmd.state == SafetyState::DISCONNECTED_FAILSAFE && gPairingRecoveryIndicator) {
        const uint32_t phase = nowMs % 1000;
        const bool on = (phase < 100) || (phase >= 200 && phase < 300);
        digitalWrite(go2cfg::kStatusLedPin, on ? HIGH : LOW);
        return;
    }

    // 4. Normal disconnected reconnect wait: slow heartbeat (ON 200ms / OFF 1300ms)
    if (gLastCmd.state == SafetyState::DISCONNECTED_FAILSAFE) {
        const bool on = (nowMs % 1500) < 200;
        digitalWrite(go2cfg::kStatusLedPin, on ? HIGH : LOW);
        return;
    }

    // 5. Connected non-armed states: ESTOP_LATCHED fast (125ms), DISARMED medium (400ms)
    const uint32_t periodMs = (gLastCmd.state == SafetyState::ESTOP_LATCHED) ? 125 : 400;
    if (nowMs - gLastLedBlinkMs >= periodMs) {
        gLastLedBlinkMs = nowMs;
        gLedState = !gLedState;
        digitalWrite(go2cfg::kStatusLedPin, gLedState ? HIGH : LOW);
    }
}

}  // namespace

void setup() {
    pinMode(go2cfg::kStatusLedPin, OUTPUT);
    digitalWrite(go2cfg::kStatusLedPin, LOW);
    pinMode(go2cfg::kBootButtonPin, INPUT_PULLUP);
    gBootIgnoreUntilRelease = (digitalRead(go2cfg::kBootButtonPin) == LOW);
    gBootDebouncedLow = gBootIgnoreUntilRelease;
    gBootLastRawLow = gBootIgnoreUntilRelease;

    Serial.begin(go2cfg::kSerialBaud);
    delay(300);

    gTransport.begin();

    BP32.setup(&onConnectedController, &onDisconnectedController);
    BP32.enableVirtualDevice(false);
    BP32.enableNewBluetoothConnections(true);

    gMapper.resetToSafe(true);
    gLastCmd = gMapper.update(gLatestInput, millis());
    gTransport.sendCommand(gLastCmd);
    gControlSched.start(micros(), go2cfg::kControlLoopPeriodUs, true);
    printBanner();
}

void loop() {
    pollSerialCli();

    const uint32_t nowUs = micros();
    const uint32_t nowMs = millis();

    pollBootRecoveryButton(nowMs);
    serviceBluetoothRecovery(nowMs);

    // Non-blocking RX loopback verification during concurrent validation
    if (gTransport.validator().pollRx(nowUs, gControlSched.missedDeadlines())) {
        // Validation finished: guarantee SBUS_DRY_RUN is restored
        gTransport.setTxEnabled(false);
        Serial.println("[VAL] Restored SBUS_DRY_RUN (hardware SBUS TX gated OFF).");
    }

    // Fetch latest Bluepad32 controller HID updates.
    // IMPORTANT: lastUpdateMs is updated ONLY when genuine fresh HID data arrives!
    const bool dataUpdated = BP32.update();
    if (gActiveController && gActiveController->isConnected()) {
        gLatestInput.connected = true;
        if (dataUpdated && gActiveController->isGamepad() && gActiveController->hasData()) {
            if (!gFaultStaleInjected) {
                snapshotFromBluepad(gActiveController, nowMs);
                gTransport.validator().recordHidReport(nowUs);
                if (gRawDumpEnabled && (nowMs - gLastRawDumpMs >= go2cfg::kTelemetryPeriodMs)) {
                    gLastRawDumpMs = nowMs;
                    dumpRawGamepad(gActiveController);
                }
            }
        }
    } else {
        gLatestInput.connected = false;
    }

    // Fixed 50 Hz production Safety FSM + SBUS TX tick via PeriodicScheduler
    uint32_t intervalUs = 0;
    bool hasInterval = false;
    const uint32_t tickNowUs = micros();
    if (gControlSched.poll(tickNowUs, &intervalUs, &hasInterval)) {
        const uint32_t tickNowMs = millis();
        const uint32_t freshnessMs = gLatestInput.connected
                                         ? (tickNowMs - gLatestInput.lastUpdateMs)
                                         : 0;

        FeedbackRequest fb{};
        gLastCmd = gMapper.update(gLatestInput, tickNowMs, &fb);

        // Log exact stale-fault detection latency when fault injection triggers failsafe
        if (gFaultStaleInjected && !gFaultStaleReported &&
            gLastCmd.state == SafetyState::DISCONNECTED_FAILSAFE) {
            gFaultStaleReported = true;
            const uint32_t detectUs = micros() - gFaultStaleStartUs;
            Serial.printf("[FAULT:DETECTED] Stale HID -> DISCONNECTED_FAILSAFE in %.2f ms (freshness=%lu ms, fs=1)\n",
                          static_cast<double>(detectUs) / 1000.0,
                          static_cast<unsigned long>(freshnessMs));
        }

        applyControllerFeedback(gActiveController, fb);
        gTransport.sendCommandTimed(gLastCmd, tickNowUs, hasInterval, intervalUs,
                                    gLatestInput.connected, freshnessMs);
    }

    updateStatusLed(nowMs);

    // Yield to FreeRTOS / Bluetooth tasks when > 2.5 ms remain before next 50 Hz tick;
    // avoid sleeping across the tick deadline so P99 stays tightly within 19..21 ms.
    const int32_t remUs = gControlSched.remainingUs(micros());
    if (remUs > 2500) {
        vTaskDelay(1);
    } else if (remUs > 100) {
        delayMicroseconds(50);
    }
}
