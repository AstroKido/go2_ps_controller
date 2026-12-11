#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../config.h"
#include "../go2_command.h"
#include "../go2_sbus_mapper.h"
#include "../periodic_scheduler.h"
#include "../ps_mapper.h"
#include "../sbus_encoder.h"

static int gPassed = 0;
static int gFailed = 0;

#define CHECK(name, cond)                                              \
    do {                                                               \
        if (cond) {                                                    \
            gPassed++;                                                 \
            printf("  [PASS] %s\n", name);                             \
        } else {                                                       \
            gFailed++;                                                 \
            printf("  [FAIL] %s (%s:%d)\n", name, __FILE__, __LINE__); \
        }                                                              \
    } while (0)

static void testSbusBitPacking() {
    printf("[Suite 1] Futaba 25-byte SBUS Codec\n");

    sbus::Frame f{};
    f.setAllNeutral();
    uint8_t pkt[sbus::kFrameSize];
    sbus::encode(f, pkt);
    sbus::Frame dec{};
    bool ok = sbus::decode(pkt, dec);
    CHECK("Header 0x0F and footer 0x00 valid", pkt[0] == 0x0F && pkt[24] == 0x00 && ok);
    bool allNeutral = true;
    for (size_t i = 0; i < 16; ++i) {
        if (dec.ch[i] != 992) allNeutral = false;
    }
    CHECK("All 16 channels round-trip at exact neutral 992", allNeutral && !dec.failsafe && !dec.lostFrame);

    const uint16_t vals[16] = {
        0, 1, 172, 192, 511, 512, 992, 1023,
        1024, 1500, 1690, 154, 1792, 1811, 2046, 2047
    };
    for (size_t i = 0; i < 16; ++i) f.ch[i] = vals[i];
    f.ch17 = true;
    f.ch18 = true;
    f.lostFrame = true;
    f.failsafe = true;
    sbus::encode(f, pkt);
    ok = sbus::decode(pkt, dec);
    bool match = ok && dec.ch17 && dec.ch18 && dec.lostFrame && dec.failsafe && (pkt[23] == 0x0F);
    for (size_t i = 0; i < 16 && match; ++i) {
        if (dec.ch[i] != vals[i]) match = false;
    }
    CHECK("All 16 channels boundary values (0..2047) & flag bits round-trip exactly", match);

    pkt[0] = 0xFF;
    CHECK("Corrupt header rejected by decoder", !sbus::decode(pkt, dec));

    CHECK("normalizedToGo2Channel(-1.0) == 192", sbus::normalizedToGo2Channel(-1.0f) == 192);
    CHECK("normalizedToGo2Channel( 0.0) == 992", sbus::normalizedToGo2Channel(0.0f) == 992);
    CHECK("normalizedToGo2Channel(+1.0) == 1792", sbus::normalizedToGo2Channel(1.0f) == 1792);
    CHECK("normalizedToGo2Channel clamps overflow", sbus::normalizedToGo2Channel(5.0f) == 1792 &&
                                                        sbus::normalizedToGo2Channel(-5.0f) == 192);
}

static void testPeriodicSchedulerRegression() {
    printf("[Suite 2] PeriodicScheduler First-Frame & Anti-Burst Regression\n");

    PeriodicScheduler sched;
    sched.start(1000000UL, go2cfg::kControlLoopPeriodUs, true);

    uint32_t intervalUs = 0;
    bool hasInterval = false;
    const bool f0 = sched.poll(1000950UL, &intervalUs, &hasInterval);
    CHECK("Frame 0 fires without bogus interval", f0 && !hasInterval);

    CHECK("Does not fire early at 19050 us after delayed frame 0", !sched.poll(1020000UL, &intervalUs, &hasInterval));
    const bool f1 = sched.poll(1020950UL, &intervalUs, &hasInterval);
    CHECK("Frame 1 fires at exact 20000 us after frame 0", f1 && hasInterval && intervalUs == 20000UL);

    const bool stalledFire = sched.poll(1105950UL, &intervalUs, &hasInterval);
    CHECK("Stalled tick fires once and records missed deadlines",
          stalledFire && hasInterval && intervalUs == 85000UL && sched.missedDeadlines() >= 3);
    bool burstOccurred = false;
    for (uint32_t dt = 50; dt < 19900; dt += 200) {
        if (sched.poll(1105950UL + dt, &intervalUs, &hasInterval)) {
            burstOccurred = true;
            break;
        }
    }
    CHECK("Zero burst frames emitted while recovering from missed deadlines", !burstOccurred);
    const bool recovered = sched.poll(1125950UL, &intervalUs, &hasInterval);
    CHECK("Resumes exact 20000 us cadence after missed deadline", recovered && intervalUs == 20000UL);

    sched.start(5000000UL, go2cfg::kControlLoopPeriodUs, true);
    uint32_t fired = 0;
    uint32_t minIv = 0xFFFFFFFFUL, maxIv = 0;
    for (uint32_t k = 0; k < 6000; ++k) {
        const uint32_t jitter = (k % 7) * 50;
        const uint32_t t = 5000000UL + k * 20000UL + jitter;
        if (sched.poll(t, &intervalUs, &hasInterval)) {
            fired++;
            if (hasInterval) {
                if (intervalUs < minIv) minIv = intervalUs;
                if (intervalUs > maxIv) maxIv = intervalUs;
            }
        }
    }
    CHECK("6000-frame 50 Hz regression: 0 missed, bounds in [19700, 20300] us",
          fired == 6000 && sched.missedDeadlines() == 0 && minIv >= 19700 && maxIv <= 20300);
}

static void testSafetyStateMachineAndFaults() {
    printf("[Suite 3] Latched Safety FSM, Stop Priority & Fault Injection\n");

    PsGo2Mapper fsm;
    Go2SbusMapper sbusMap;
    fsm.resetToSafe(true);
    sbusMap.reset();

    // 1. Boot/reset disconnected -> DISCONNECTED_FAILSAFE + estop latched
    PsInputSnapshot in{};
    in.connected = false;
    Go2Command cmd = fsm.update(in, 100);
    sbus::Frame frame = sbusMap.buildFrame(cmd);
    CHECK("Boot disconnected -> DISCONNECTED_FAILSAFE, estop=1, failsafe=1, CH1..4=992, CH6=192",
          cmd.state == SafetyState::DISCONNECTED_FAILSAFE && cmd.estop && frame.failsafe &&
          frame.lostFrame && frame.ch[0] == 992 && frame.ch[1] == 992 &&
          frame.ch[2] == 992 && frame.ch[3] == 992 && frame.ch[5] == 192);

    // 2. First connect -> MUST enter ESTOP_LATCHED (latched non-motion, NOT CONNECTED_DISARMED)
    in.connected = true;
    in.lastUpdateMs = 120;
    cmd = fsm.update(in, 120);
    frame = sbusMap.buildFrame(cmd);
    CHECK("First connect enters latched non-motion ESTOP_LATCHED, CH1..4=992, CH6=192",
          cmd.state == SafetyState::ESTOP_LATCHED && !cmd.armed && cmd.estop &&
          frame.ch[0] == 992 && frame.ch[1] == 992 && frame.ch[2] == 992 &&
          frame.ch[3] == 992 && frame.ch[5] == 192);

    // 3. Deflected stick rejects latch clear / arming
    in.axisLY = -250;
    in.miscButtons = PsInputSnapshot::kMiscOptions;
    in.lastUpdateMs = 140;
    cmd = fsm.update(in, 140);
    CHECK("Non-neutral joystick rejects unlatch", cmd.state == SafetyState::ESTOP_LATCHED && !cmd.armed);

    // 4. Held Cross stop rejects unlatch
    in.axisLY = 0;
    in.miscButtons = 0;
    in.lastUpdateMs = 160;
    fsm.update(in, 160);
    in.buttons = PsInputSnapshot::kBtnCross;
    in.miscButtons = PsInputSnapshot::kMiscOptions;
    in.lastUpdateMs = 180;
    cmd = fsm.update(in, 180);
    CHECK("Stop button held rejects unlatch", cmd.state == SafetyState::ESTOP_LATCHED && !cmd.armed);

    // 5. Explicit Options (centered, no shoulders/stop) clears latch -> CONNECTED_DISARMED (still disarmed)
    in.buttons = 0;
    in.miscButtons = 0;
    in.lastUpdateMs = 200;
    fsm.update(in, 200);
    in.miscButtons = PsInputSnapshot::kMiscOptions;
    in.lastUpdateMs = 220;
    cmd = fsm.update(in, 220);
    CHECK("First Options acks latch into CONNECTED_DISARMED (still disarmed)",
          cmd.state == SafetyState::CONNECTED_DISARMED && !cmd.armed && !cmd.estop);

    // 6. Second Options (centered, no shoulders/stop) arms -> ARMED_IDLE
    in.miscButtons = 0;
    in.lastUpdateMs = 240;
    fsm.update(in, 240);
    in.miscButtons = PsInputSnapshot::kMiscOptions;
    in.lastUpdateMs = 260;
    cmd = fsm.update(in, 260);
    frame = sbusMap.buildFrame(cmd);
    CHECK("Second Options arms into ARMED_IDLE with CH5=992 Mid, CH13=1792, CH14..15=992",
          cmd.state == SafetyState::ARMED_IDLE && cmd.action == Go2Action::UNLOCK_START &&
          frame.ch[0] == 992 && frame.ch[1] == 992 && frame.ch[2] == 992 && frame.ch[3] == 992 &&
          frame.ch[4] == 992 && frame.ch[12] == 1792 && frame.ch[13] == 992 && frame.ch[14] == 992);

    // Hold ARMED_IDLE during pulse (200 ms later): CH5 stays 992, CH13 stays 1792, sticks 992
    in.miscButtons = 0;
    in.lastUpdateMs = 460;
    cmd = fsm.update(in, 460);
    frame = sbusMap.buildFrame(cmd);
    CHECK("During 300ms UNLOCK_START pulse: CH5 stays 992, CH13 stays 1792, sticks 992",
          cmd.state == SafetyState::ARMED_IDLE && cmd.action == Go2Action::NONE &&
          frame.ch[4] == 992 && frame.ch[12] == 1792 &&
          frame.ch[0] == 992 && frame.ch[2] == 992);

    // After 300ms UNLOCK_START pulse expires (>= 560ms): CH5 transitions to 1792, CH13 returns 992
    in.lastUpdateMs = 560;
    cmd = fsm.update(in, 560);
    frame = sbusMap.buildFrame(cmd);
    CHECK("After UNLOCK_START pulse expires: CH5=1792, CH13=992, sticks=992",
          cmd.state == SafetyState::ARMED_IDLE && frame.ch[4] == 1792 && frame.ch[12] == 992 &&
          frame.ch[0] == 992 && frame.ch[2] == 992);

    // E-STOP (Circle) or STOP_MOVE (Cross) immediately overrides active UNLOCK_START pulse
    {
        PsGo2Mapper fsmOv;
        Go2SbusMapper sbusOv;
        fsmOv.resetToSafe(true);
        sbusOv.reset();
        PsInputSnapshot ovIn{};
        ovIn.connected = true;
        ovIn.lastUpdateMs = 100;
        fsmOv.update(ovIn, 100);  // ESTOP_LATCHED
        ovIn.miscButtons = PsInputSnapshot::kMiscOptions;
        ovIn.lastUpdateMs = 120;
        fsmOv.update(ovIn, 120);  // CONNECTED_DISARMED
        ovIn.miscButtons = 0;
        ovIn.lastUpdateMs = 140;
        fsmOv.update(ovIn, 140);
        ovIn.miscButtons = PsInputSnapshot::kMiscOptions;
        ovIn.lastUpdateMs = 160;
        Go2Command ovCmd = fsmOv.update(ovIn, 160);
        sbus::Frame ovFrame = sbusOv.buildFrame(ovCmd);
        const bool unlockStarted = (ovFrame.ch[4] == 992 && ovFrame.ch[12] == 1792);

        // Interrupt mid-pulse with Cross (STOP_MOVE)
        ovIn.miscButtons = 0;
        ovIn.buttons = PsInputSnapshot::kBtnCross;
        ovIn.lastUpdateMs = 180;
        ovCmd = fsmOv.update(ovIn, 180);
        ovFrame = sbusOv.buildFrame(ovCmd);
        const bool stopOverrideOk = (ovCmd.action == Go2Action::STOP_MOVE && ovFrame.ch[12] == 992 &&
                                     ovFrame.ch[7] == 192 && ovFrame.ch[4] == 1792);

        // Wait >300ms for STOP_MOVE pulse to clear, disarm, re-arm -> interrupt mid-pulse with Circle (DAMP / ESTOP_LATCHED)
        ovIn.buttons = 0;
        ovIn.lastUpdateMs = 520;
        fsmOv.update(ovIn, 520);
        ovIn.miscButtons = PsInputSnapshot::kMiscOptions;
        ovIn.lastUpdateMs = 540;
        fsmOv.update(ovIn, 540);  // Disarm -> CONNECTED_DISARMED (triggers STOP_MOVE)
        ovIn.miscButtons = 0;
        ovIn.lastUpdateMs = 860;
        fsmOv.update(ovIn, 860);  // Wait past 300ms STOP_MOVE pulse before re-arming
        ovIn.miscButtons = PsInputSnapshot::kMiscOptions;
        ovIn.lastUpdateMs = 880;
        ovCmd = fsmOv.update(ovIn, 880);  // Re-arm -> UNLOCK_START
        ovFrame = sbusOv.buildFrame(ovCmd);
        const bool rearmStarted = (ovCmd.action == Go2Action::UNLOCK_START &&
                                   ovFrame.ch[4] == 992 && ovFrame.ch[12] == 1792);
        ovIn.miscButtons = 0;
        ovIn.buttons = PsInputSnapshot::kBtnCircle;
        ovIn.lastUpdateMs = 900;
        ovCmd = fsmOv.update(ovIn, 900);
        ovFrame = sbusOv.buildFrame(ovCmd);
        const bool estopOverrideOk = (ovCmd.state == SafetyState::ESTOP_LATCHED && ovFrame.ch[4] == 192 &&
                                      ovFrame.ch[12] == 992);

        // GO2_UNLEASHED profile still preserves CH5=1792 during UNLOCK_START
        Go2SbusMapper unlMap;
        unlMap.setProfile(SbusChannelProfile::GO2_UNLEASHED);
        Go2Command unlCmd{};
        unlCmd.state = SafetyState::ARMED_IDLE;
        unlCmd.armed = true;
        unlCmd.failsafe = false;
        unlCmd.timestampMs = 100;
        unlCmd.action = Go2Action::UNLOCK_START;
        sbus::Frame unlFrame = unlMap.buildFrame(unlCmd);
        CHECK("UNLOCK_START started & cancelled immediately by Cross/Circle",
              unlockStarted && stopOverrideOk && rearmStarted && estopOverrideOk);
        CHECK("GO2_UNLEASHED profile preserves CH5=1792, CH13=1792 during UNLOCK_START",
              unlFrame.ch[4] == 1792 && unlFrame.ch[12] == 1792);
    }

    // 7. Slew-limited forward driving with L1 deadman in SLOW gear (35% -> 1272)
    in.miscButtons = 0;
    in.axisLY = -512;
    in.buttons = PsInputSnapshot::kBtnL1;
    uint32_t t = 580;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);
    const float firstVal = cmd.normVx;
    for (int i = 0; i < 15; ++i) {
        t += 20;
        in.lastUpdateMs = t;
        cmd = fsm.update(in, t);
    }
    frame = sbusMap.buildFrame(cmd);
    CHECK("Slew-limited forward ramp reaches SLOW CH3=1272",
          cmd.state == SafetyState::ARMED_ACTIVE && firstVal > 0.0f && firstVal < 0.10f &&
          frame.ch[2] == 1272);

    // 8. Conflicting motion (L1 + full stick) + Cross STOP_MOVE -> zero velocity + CH1..4=992 during pulse
    t += 20;
    in.lastUpdateMs = t;
    in.buttons = PsInputSnapshot::kBtnL1 | PsInputSnapshot::kBtnCross;
    cmd = fsm.update(in, t);
    frame = sbusMap.buildFrame(cmd);
    CHECK("Conflicting L1+stick + Cross STOP_MOVE -> immediate CH1..4=992",
          cmd.state == SafetyState::ARMED_IDLE && cmd.action == Go2Action::STOP_MOVE &&
          frame.ch[0] == 992 && frame.ch[1] == 992 && frame.ch[2] == 992 && frame.ch[3] == 992);

    // Release Cross immediately while still holding L1 -> sticks remain clamped to 992 for 300ms STOP_MOVE pulse
    t += 20;
    in.lastUpdateMs = t;
    in.buttons = PsInputSnapshot::kBtnL1;
    cmd = fsm.update(in, t);
    frame = sbusMap.buildFrame(cmd);
    CHECK("Active STOP_MOVE pulse keeps CH1..4=992 even when Cross released under L1",
          frame.ch[0] == 992 && frame.ch[1] == 992 && frame.ch[2] == 992 && frame.ch[3] == 992);

    // 9. Stale controller input detected within <= 100 ms -> DISCONNECTED_FAILSAFE + latched
    t += 400;  // Clear STOP_MOVE pulse while updating input
    in.lastUpdateMs = t;
    fsm.update(in, t);
    cmd = fsm.update(in, t + 80);  // 80 ms stale
    frame = sbusMap.buildFrame(cmd);
    CHECK("Stale input detected within 100 ms -> DISCONNECTED_FAILSAFE + latched",
          cmd.state == SafetyState::DISCONNECTED_FAILSAFE && cmd.estop && frame.failsafe && frame.ch[2] == 992);

    // 10. Communication recovery MUST enter ESTOP_LATCHED (never CONNECTED_DISARMED, never auto-rearms)
    in.lastUpdateMs = t + 100;
    cmd = fsm.update(in, t + 100);
    frame = sbusMap.buildFrame(cmd);
    CHECK("Communication recovery enters ESTOP_LATCHED (zero auto-unlatch/rearm)",
          cmd.state == SafetyState::ESTOP_LATCHED && !cmd.armed && cmd.estop && frame.ch[2] == 992);
}

void testGo2StandardActionMappings() {
    printf("\n=== Suite 4: GO2_STANDARD Action Mappings & Unintended-API Regression ===\n");
    PsGo2Mapper fsm;
    Go2SbusMapper sbusMap;  // Default profile is GO2_STANDARD
    PsInputSnapshot in{};
    uint32_t t = 0;

    // 1. Boot disconnected -> DISCONNECTED_FAILSAFE (activeAction=NONE), CH5=192, CH6=192, CH9=992
    Go2Command cmd = fsm.update(in, t);
    sbus::Frame f = sbusMap.buildFrame(cmd);
    CHECK("Boot DISCONNECTED_FAILSAFE keeps CH5=192, CH6=192, CH9=992",
          cmd.state == SafetyState::DISCONNECTED_FAILSAFE && f.failsafe &&
          f.ch[4] == 192 && f.ch[5] == 192 && f.ch[8] == 992 &&
          f.ch[0] == 992 && f.ch[1] == 992 && f.ch[2] == 992 && f.ch[3] == 992);

    // 2. First connect -> ESTOP_LATCHED -> Options unlatch -> Options arm
    t = 100;
    in.connected = true;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);
    f = sbusMap.buildFrame(cmd);
    CHECK("First connect latched state has CH5=192, CH6=192, CH8=192, CH9=992",
          cmd.state == SafetyState::ESTOP_LATCHED && f.ch[4] == 192 && f.ch[5] == 192 &&
          f.ch[7] == 192 && f.ch[8] == 992);

    t += 20;
    in.miscButtons = PsInputSnapshot::kMiscOptions;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);  // unlatch -> CONNECTED_DISARMED
    f = sbusMap.buildFrame(cmd);
    CHECK("Options unlatch emits STOP_MOVE with CH5=992, CH6=192, CH8=192, CH9=992",
          cmd.state == SafetyState::CONNECTED_DISARMED && f.ch[4] == 992 && f.ch[5] == 192 &&
          f.ch[7] == 192 && f.ch[8] == 992);

    t += 20;
    in.miscButtons = 0;
    in.lastUpdateMs = t;
    fsm.update(in, t);

    // Wait past 300ms unlatch STOP_MOVE pulse before arming
    t += 320;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);
    sbusMap.buildFrame(cmd);

    t += 20;
    in.miscButtons = PsInputSnapshot::kMiscOptions;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);  // arm -> UNLOCK_START
    f = sbusMap.buildFrame(cmd);
    CHECK("Arm UNLOCK_START emits CH5=992, CH13=1792, CH9=992",
          cmd.state == SafetyState::ARMED_IDLE && cmd.action == Go2Action::UNLOCK_START &&
          f.ch[4] == 992 && f.ch[12] == 1792 && f.ch[8] == 992);

    // Release Options and wait past 300ms unlock pulse
    t += 340;
    in.miscButtons = 0;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);
    f = sbusMap.buildFrame(cmd);
    CHECK("Armed idle (SLOW) keeps CH5=1792, CH6=192, CH8=992, CH9=992, CH13=992",
          f.ch[4] == 1792 && f.ch[5] == 192 && f.ch[7] == 992 && f.ch[8] == 992 && f.ch[12] == 992);

    // 3. Speed gears SLOW -> NORMAL -> SPORT -> SLOW via R1 MUST keep CH9=992 (no Dance1 userCmd=14)
    auto tapButton = [&](uint16_t btn) {
        t += 20;
        in.buttons = btn;
        in.lastUpdateMs = t;
        cmd = fsm.update(in, t);
        f = sbusMap.buildFrame(cmd);
        t += 20;
        in.buttons = 0;
        in.lastUpdateMs = t;
        fsm.update(in, t);
    };
    tapButton(PsInputSnapshot::kBtnR1);  // NORMAL
    const sbus::Frame normalF = f;
    tapButton(PsInputSnapshot::kBtnR1);  // SPORT
    const sbus::Frame sportF = f;
    tapButton(PsInputSnapshot::kBtnR1);  // SLOW
    const sbus::Frame slowF = f;
    CHECK("All armed gears (SLOW/NORMAL/SPORT) keep CH9=992 (zero Dance1 risk)",
          normalF.ch[5] == 992 && normalF.ch[8] == 992 && normalF.ch[7] == 992 &&
          sportF.ch[5] == 1792 && sportF.ch[8] == 992 && sportF.ch[7] == 992 &&
          slowF.ch[5] == 192 && slowF.ch[8] == 992 && slowF.ch[7] == 992);

    // 4. Single D-pad Up POSTURE_TOGGLE emits CH5=192, CH8=1792 then recovers CH5=1792, CH8=992; D-pad Down is inert
    t += 20;
    in.dpad = PsInputSnapshot::kDpadUp;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);
    f = sbusMap.buildFrame(cmd);
    CHECK("POSTURE_TOGGLE (1st D-pad Up) emits CH5=192, CH8=1792, CH9=992, CH1..4=992",
          cmd.action == Go2Action::POSTURE_TOGGLE && f.ch[4] == 192 && f.ch[7] == 1792 &&
          f.ch[8] == 992 && f.ch[0] == 992 && f.ch[1] == 992 && f.ch[2] == 992 && f.ch[3] == 992);

    t += 340;
    in.dpad = 0;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);
    f = sbusMap.buildFrame(cmd);
    CHECK("After POSTURE_TOGGLE pulse expires: CH5=1792, CH8=992",
          f.ch[4] == 1792 && f.ch[7] == 992 && f.ch[8] == 992);

    // D-pad Down intentionally unassigned (no deterministic separate StandDown button)
    t += 20;
    in.dpad = PsInputSnapshot::kDpadDown;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);
    f = sbusMap.buildFrame(cmd);
    CHECK("D-pad Down is unassigned (NONE, CH5=1792, CH8=992)",
          cmd.action == Go2Action::NONE && f.ch[4] == 1792 && f.ch[7] == 992 && f.ch[8] == 992);

    t += 20;
    in.dpad = 0;
    in.lastUpdateMs = t;
    fsm.update(in, t);
    t += 20;
    in.dpad = PsInputSnapshot::kDpadUp;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);
    f = sbusMap.buildFrame(cmd);
    CHECK("Second D-pad Up re-emits POSTURE_TOGGLE CH5=192, CH8=1792, CH9=992, CH1..4=992",
          cmd.action == Go2Action::POSTURE_TOGGLE && f.ch[4] == 192 && f.ch[7] == 1792 &&
          f.ch[8] == 992 && f.ch[0] == 992 && f.ch[1] == 992 && f.ch[2] == 992 && f.ch[3] == 992);

    // Interrupt mid-pulse POSTURE_TOGGLE immediately with Circle DAMP -> DAMP overrides CH8=992 and asserts CH9=1792
    t += 40;
    in.dpad = 0;
    in.buttons = PsInputSnapshot::kBtnCircle;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);
    f = sbusMap.buildFrame(cmd);
    CHECK("Circle DAMP interrupts POSTURE_TOGGLE pulse -> CH5=192, CH6=992, CH8=992, CH9=1792",
          cmd.state == SafetyState::ESTOP_LATCHED && cmd.action == Go2Action::DAMP &&
          f.ch[4] == 192 && f.ch[5] == 992 && f.ch[7] == 992 && f.ch[8] == 1792 &&
          f.ch[0] == 992 && f.ch[1] == 992 && f.ch[2] == 992 && f.ch[3] == 992);

    // Wait past 300ms DAMP pulse -> settles safely in ESTOP_LATCHED
    t += 340;
    in.buttons = 0;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);
    f = sbusMap.buildFrame(cmd);
    CHECK("After DAMP pulse expires in ESTOP_LATCHED: settles to CH5=192, CH6=192, CH8=192, CH9=992",
          cmd.state == SafetyState::ESTOP_LATCHED &&
          f.ch[4] == 192 && f.ch[5] == 192 && f.ch[7] == 192 && f.ch[8] == 992);

    // Repeated Circle while already ESTOP_LATCHED re-triggers DAMP pulse
    t += 20;
    in.buttons = PsInputSnapshot::kBtnCircle;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);
    f = sbusMap.buildFrame(cmd);
    CHECK("Repeated Circle in ESTOP_LATCHED re-emits DAMP pulse CH5=192, CH6=992, CH9=1792",
          cmd.state == SafetyState::ESTOP_LATCHED && cmd.action == Go2Action::DAMP &&
          f.ch[4] == 192 && f.ch[5] == 992 && f.ch[7] == 992 && f.ch[8] == 1792);

    // 5. Re-arm, then disconnect while armed -> DISCONNECTED_FAILSAFE emits 300ms DAMP pulse then settles
    t += 340;
    in.buttons = 0;
    in.lastUpdateMs = t;
    fsm.update(in, t);  // settle
    auto tapOptions = [&]() {
        t += 20;
        in.miscButtons = PsInputSnapshot::kMiscOptions;
        in.lastUpdateMs = t;
        cmd = fsm.update(in, t);
        t += 20;
        in.miscButtons = 0;
        in.lastUpdateMs = t;
        fsm.update(in, t);
    };
    tapOptions();  // unlatch
    tapOptions();  // arm
    t += 340;
    in.lastUpdateMs = t;
    fsm.update(in, t);  // finish unlock pulse

    // Disconnect while armed
    t += 20;
    in.connected = false;
    in.lastUpdateMs = t;
    cmd = fsm.update(in, t);
    f = sbusMap.buildFrame(cmd);
    CHECK("Disconnect while armed -> DISCONNECTED_FAILSAFE emits DAMP pulse CH5=192, CH6=992, CH9=1792",
          cmd.state == SafetyState::DISCONNECTED_FAILSAFE && f.failsafe &&
          f.ch[4] == 192 && f.ch[5] == 992 && f.ch[8] == 1792 &&
          f.ch[0] == 992 && f.ch[1] == 992 && f.ch[2] == 992 && f.ch[3] == 992);

    t += 340;
    cmd = fsm.update(in, t);
    f = sbusMap.buildFrame(cmd);
    CHECK("After disconnect DAMP pulse expires -> failsafe settles CH5=192, CH6=192, CH9=992",
          cmd.state == SafetyState::DISCONNECTED_FAILSAFE && f.failsafe &&
          f.ch[4] == 192 && f.ch[5] == 192 && f.ch[8] == 992);
}

int main() {
    testSbusBitPacking();
    testPeriodicSchedulerRegression();
    testSafetyStateMachineAndFaults();
    testGo2StandardActionMappings();
    printf("\nTOTAL: %d passed, %d failed\n", gPassed, gFailed);
    return gFailed == 0 ? 0 : 1;
}
