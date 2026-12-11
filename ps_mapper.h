#pragma once

#include <math.h>
#include <stdint.h>

#include "config.h"
#include "go2_command.h"

// Hardware-agnostic snapshot of PlayStation (DualShock 4 / DualSense) controller inputs.
// Enables deterministic unit & safety-state-machine testing on both host and ESP32.
struct PsInputSnapshot {
    bool connected = false;
    int32_t axisLX = 0;    // -511..512 (+right)
    int32_t axisLY = 0;    // -511..512 (+down)
    int32_t axisRX = 0;    // -511..512 (+right)
    int32_t axisRY = 0;    // -511..512 (+down)
    int32_t l2Analog = 0;  // 0..1023
    int32_t r2Analog = 0;  // 0..1023
    uint8_t dpad = 0;
    uint16_t buttons = 0;
    uint16_t miscButtons = 0;
    uint8_t battery = 0;
    uint32_t lastUpdateMs = 0;

    bool cross() const    { return (buttons & kBtnCross) != 0; }
    bool circle() const   { return (buttons & kBtnCircle) != 0; }
    bool square() const   { return (buttons & kBtnSquare) != 0; }
    bool triangle() const { return (buttons & kBtnTriangle) != 0; }
    bool l1() const       { return (buttons & kBtnL1) != 0; }
    bool r1() const       { return (buttons & kBtnR1) != 0; }
    bool options() const  { return (miscButtons & kMiscOptions) != 0; }
    bool share() const    { return (miscButtons & kMiscShare) != 0; }
    bool psButton() const { return (miscButtons & kMiscPs) != 0; }

    bool dpadUp() const    { return (dpad & kDpadUp) != 0; }
    bool dpadDown() const  { return (dpad & kDpadDown) != 0; }
    bool dpadLeft() const  { return (dpad & kDpadLeft) != 0; }
    bool dpadRight() const { return (dpad & kDpadRight) != 0; }

    // Bitmask constants matching Bluepad32 uni_gamepad.h
    static constexpr uint8_t kDpadUp    = 0x01;
    static constexpr uint8_t kDpadDown  = 0x02;
    static constexpr uint8_t kDpadRight = 0x04;
    static constexpr uint8_t kDpadLeft  = 0x08;

    static constexpr uint16_t kBtnCross    = 0x0001;  // BUTTON_A
    static constexpr uint16_t kBtnCircle   = 0x0002;  // BUTTON_B
    static constexpr uint16_t kBtnSquare   = 0x0004;  // BUTTON_X
    static constexpr uint16_t kBtnTriangle = 0x0008;  // BUTTON_Y
    static constexpr uint16_t kBtnL1       = 0x0010;  // BUTTON_SHOULDER_L
    static constexpr uint16_t kBtnR1       = 0x0020;  // BUTTON_SHOULDER_R

    static constexpr uint16_t kMiscPs      = 0x0001;  // MISC_BUTTON_SYSTEM
    static constexpr uint16_t kMiscShare   = 0x0002;  // MISC_BUTTON_SELECT
    static constexpr uint16_t kMiscOptions = 0x0004;  // MISC_BUTTON_START
};

struct FeedbackRequest {
    bool updateLed = false;
    uint8_t r = 0;
    uint8_t g = 0;
    uint8_t b = 0;
    bool rumble = false;
    uint16_t rumbleDurationMs = 0;
    uint8_t rumbleWeak = 0;
    uint8_t rumbleStrong = 0;
};

class PsGo2Mapper {
   public:
    void resetToSafe(bool setEstop = true) {
        state_ = setEstop ? SafetyState::ESTOP_LATCHED : SafetyState::DISCONNECTED_FAILSAFE;
        armed_ = false;
        estop_ = setEstop;
        failsafe_ = true;
        pendingDamp_ = false;
        gear_ = Go2SpeedGear::SLOW;
        prevButtons_ = 0;
        prevDpad_ = 0;
        prevMisc_ = 0;
        prevDeadman_ = false;
        lastLedState_ = 0xFF;
        lastTickMs_ = 0;
        zeroSmoothedAxes();
    }

    void triggerExternalEstop() {
        armed_ = false;
        estop_ = true;
        pendingDamp_ = true;
        state_ = SafetyState::ESTOP_LATCHED;
        zeroSmoothedAxes();
    }

    SafetyState state() const { return state_; }
    bool isArmed() const { return armed_; }
    bool isEstop() const { return estop_; }
    Go2SpeedGear gear() const { return gear_; }

    static float normalizeAxis(int32_t raw, bool invert) {
        float v = static_cast<float>(raw) / go2cfg::kStickMaxRaw;
        if (invert) {
            v = -v;
        }
        if (v > 1.0f) v = 1.0f;
        if (v < -1.0f) v = -1.0f;

        const float mag = fabsf(v);
        if (mag < go2cfg::kStickDeadzone) {
            return 0.0f;
        }
        const float scaled = (mag - go2cfg::kStickDeadzone) / (1.0f - go2cfg::kStickDeadzone);
        const float shaped = (1.0f - go2cfg::kStickExpo) * scaled +
                             go2cfg::kStickExpo * scaled * scaled * scaled;
        return (v >= 0.0f) ? shaped : -shaped;
    }

    Go2Command update(const PsInputSnapshot& in, uint32_t nowMs, FeedbackRequest* fbOut = nullptr) {
        Go2Command cmd{};
        cmd.seq = ++seq_;
        cmd.timestampMs = nowMs;
        cmd.controllerConnected = in.connected;

        float dtSec = static_cast<float>(go2cfg::kControlLoopPeriodMs) / 1000.0f;
        if (lastTickMs_ != 0 && nowMs > lastTickMs_) {
            const uint32_t dtMs = nowMs - lastTickMs_;
            if (dtMs <= 200) {
                dtSec = static_cast<float>(dtMs) / 1000.0f;
            }
        }
        lastTickMs_ = nowMs;

        FeedbackRequest fb{};

        // 1. Failsafe check: disconnected or stale packet (<= 75 ms threshold -> < 100 ms detection)
        // Every disconnection or stale-input event latches estop_ = true so recovery enters
        // ESTOP_LATCHED (latched non-motion) and requires explicit operator acknowledgement.
        const bool timedOut = in.connected &&
                              (nowMs >= in.lastUpdateMs) &&
                              ((nowMs - in.lastUpdateMs) >= go2cfg::kFailsafeTimeoutMs);
        if (!in.connected || timedOut) {
            const bool emitDamp = armed_ || !failsafe_ || !estop_ || pendingDamp_;
            armed_ = false;
            estop_ = true;
            failsafe_ = true;
            pendingDamp_ = false;
            state_ = SafetyState::DISCONNECTED_FAILSAFE;
            zeroSmoothedAxes();
            cmd.state = state_;
            cmd.armed = false;
            cmd.estop = true;
            cmd.failsafe = true;
            cmd.gear = gear_;
            cmd.action = emitDamp ? Go2Action::DAMP : Go2Action::NONE;
            prevButtons_ = 0;
            prevDpad_ = 0;
            prevMisc_ = 0;
            prevDeadman_ = false;
            if (fbOut) *fbOut = fb;
            return cmd;
        }

        // Controller link is alive
        failsafe_ = false;
        if (pendingDamp_) {
            pendingDamp_ = false;
            cmd.action = Go2Action::DAMP;
        }

        const uint16_t btnRise = in.buttons & ~prevButtons_;
        const uint8_t dpadRise = in.dpad & ~prevDpad_;
        const uint16_t miscRise = in.miscButtons & ~prevMisc_;

        // Go2 body frame: +vx forward, +vy left, +vyaw CCW, +pitch nose up
        const float rawVx = normalizeAxis(in.axisLY, true);
        const float rawVy = normalizeAxis(in.axisLX, true);
        const float rawVyaw = normalizeAxis(in.axisRX, true);
        const float rawPitch = normalizeAxis(in.axisRY, true);

        const bool sticksCentered =
            (fabsf(static_cast<float>(in.axisLX) / go2cfg::kStickMaxRaw) < go2cfg::kArmCenterTolerance) &&
            (fabsf(static_cast<float>(in.axisLY) / go2cfg::kStickMaxRaw) < go2cfg::kArmCenterTolerance) &&
            (fabsf(static_cast<float>(in.axisRX) / go2cfg::kStickMaxRaw) < go2cfg::kArmCenterTolerance) &&
            (fabsf(static_cast<float>(in.axisRY) / go2cfg::kStickMaxRaw) < go2cfg::kArmCenterTolerance);

        // 2. Highest priority: E-STOP / DAMP (Circle OR L1+R1 chord)
        const bool estopChord = in.l1() && in.r1();
        const bool estopCircle = in.circle();
        if (estopChord || estopCircle) {
            const bool newEstop = !estop_ || armed_;
            armed_ = false;
            estop_ = true;
            zeroSmoothedAxes();
            if (newEstop || (btnRise & (PsInputSnapshot::kBtnCircle | PsInputSnapshot::kBtnL1 | PsInputSnapshot::kBtnR1)) != 0) {
                cmd.action = Go2Action::DAMP;
            }
            fb.rumble = (btnRise & (PsInputSnapshot::kBtnCircle | PsInputSnapshot::kBtnL1 | PsInputSnapshot::kBtnR1)) != 0;
            fb.rumbleDurationMs = 350;
            fb.rumbleWeak = 0xFF;
            fb.rumbleStrong = 0xFF;
        } else if (in.cross()) {
            // 2b. Stop request (Cross) unconditionally overrides motion, arming, and action triggers
            zeroSmoothedAxes();
            if ((btnRise & PsInputSnapshot::kBtnCross) != 0) {
                cmd.action = Go2Action::STOP_MOVE;
            }
        } else {
            // 3. Latch acknowledgement & Arm / Disarm toggle via Options button
            if ((miscRise & PsInputSnapshot::kMiscOptions) != 0) {
                if (armed_) {
                    armed_ = false;
                    zeroSmoothedAxes();
                    cmd.action = Go2Action::STOP_MOVE;
                    fb.rumble = true;
                    fb.rumbleDurationMs = 120;
                    fb.rumbleWeak = 0x50;
                    fb.rumbleStrong = 0x00;
                } else if (estop_) {
                    // Step 1: Explicitly acknowledge/clear latched fault into CONNECTED_DISARMED (still disarmed)
                    if (sticksCentered && !in.l1() && !in.r1()) {
                        estop_ = false;
                        zeroSmoothedAxes();
                        cmd.action = Go2Action::STOP_MOVE;
                        fb.rumble = true;
                        fb.rumbleDurationMs = 100;
                        fb.rumbleWeak = 0x60;
                        fb.rumbleStrong = 0x20;
                    } else {
                        fb.rumble = true;
                        fb.rumbleDurationMs = 200;
                        fb.rumbleWeak = 0xC0;
                        fb.rumbleStrong = 0xC0;
                    }
                } else if (sticksCentered && !in.l1() && !in.r1()) {
                    // Step 2: Arm from CONNECTED_DISARMED into ARMED_IDLE
                    armed_ = true;
                    zeroSmoothedAxes();
                    cmd.action = Go2Action::UNLOCK_START;
                    fb.rumble = true;
                    fb.rumbleDurationMs = 150;
                    fb.rumbleWeak = 0x90;
                    fb.rumbleStrong = 0x40;
                } else {
                    // Reject arming when sticks are deflected or shoulder buttons are held
                    fb.rumble = true;
                    fb.rumbleDurationMs = 200;
                    fb.rumbleWeak = 0xC0;
                    fb.rumbleStrong = 0xC0;
                }
            }

            // 4. Speed gear cycle via R1 (when L1 is not held)
            if (!in.l1() && ((btnRise & PsInputSnapshot::kBtnR1) != 0)) {
                gear_ = static_cast<Go2SpeedGear>((static_cast<uint8_t>(gear_) + 1) % 3);
                fb.rumble = true;
                fb.rumbleDurationMs = 80;
                fb.rumbleWeak = 0x60;
                fb.rumbleStrong = 0x20;
            }

            // 5. Discrete Go2 actions when armed (never during stop or estop)
            // D-pad Up is the single CH8 stateful Posture Toggle (StandUp <-> StandDown);
            // D-pad Down is intentionally unassigned so no misleading deterministic Down button exists.
            if (armed_ && !estop_) {
                if ((dpadRise & PsInputSnapshot::kDpadUp) != 0) {
                    cmd.action = Go2Action::POSTURE_TOGGLE;
                } else if ((dpadRise & PsInputSnapshot::kDpadLeft) != 0) {
                    cmd.action = Go2Action::RECOVERY_STAND;
                } else if ((dpadRise & PsInputSnapshot::kDpadRight) != 0) {
                    cmd.action = Go2Action::BALANCE_STAND;
                } else if ((btnRise & PsInputSnapshot::kBtnTriangle) != 0) {
                    cmd.action = Go2Action::SIT;
                } else if ((btnRise & PsInputSnapshot::kBtnSquare) != 0 && sticksCentered) {
                    cmd.action = Go2Action::HELLO;
                }
            }
        }

        // 6. Safety State Machine transition & deadman-gated velocity output
        // Stop requests (Cross / Circle / L1+R1 / E-STOP) unconditionally take priority over motion.
        const bool stopRequested = in.cross() || in.circle() || estop_;
        const bool deadman = armed_ && !stopRequested && in.l1() && !in.r1();
        if (estop_) {
            state_ = SafetyState::ESTOP_LATCHED;
        } else if (!armed_) {
            state_ = SafetyState::CONNECTED_DISARMED;
        } else if (deadman) {
            state_ = SafetyState::ARMED_ACTIVE;
        } else {
            state_ = SafetyState::ARMED_IDLE;
        }

        const auto& prof = go2cfg::kSpeedProfiles[static_cast<uint8_t>(gear_)];
        if (state_ == SafetyState::ARMED_ACTIVE) {
            const float maxStep = go2cfg::kAxisSlewRatePerSec * dtSec;
            smoothVx_ = slewToward(smoothVx_, rawVx * prof.sbusScale, maxStep);
            smoothVy_ = slewToward(smoothVy_, rawVy * prof.sbusScale, maxStep);
            smoothVyaw_ = slewToward(smoothVyaw_, rawVyaw * prof.sbusScale, maxStep);
            smoothPitch_ = slewToward(smoothPitch_, rawPitch * prof.sbusScale, maxStep);

            cmd.normVx = smoothVx_;
            cmd.normVy = smoothVy_;
            cmd.normVyaw = smoothVyaw_;
            cmd.normPitch = smoothPitch_;

            const float invScale = (prof.sbusScale > 0.0f) ? (1.0f / prof.sbusScale) : 0.0f;
            cmd.vx = (smoothVx_ * invScale) * prof.maxVx;
            cmd.vy = (smoothVy_ * invScale) * prof.maxVy;
            cmd.vyaw = (smoothVyaw_ * invScale) * prof.maxVyaw;
            cmd.bodyPitch = (smoothPitch_ * invScale) * prof.maxPitch;
        } else {
            // Instantaneous zeroing on deadman release, disarm, or E-STOP
            zeroSmoothedAxes();
            cmd.normVx = 0.0f;
            cmd.normVy = 0.0f;
            cmd.normVyaw = 0.0f;
            cmd.normPitch = 0.0f;
            cmd.vx = 0.0f;
            cmd.vy = 0.0f;
            cmd.vyaw = 0.0f;
            cmd.bodyPitch = 0.0f;
            if (prevDeadman_ && cmd.action == Go2Action::NONE) {
                cmd.action = Go2Action::STOP_MOVE;
            }
        }

        cmd.state = state_;
        cmd.armed = armed_;
        cmd.deadmanHeld = deadman;
        cmd.estop = estop_;
        cmd.failsafe = false;
        cmd.gear = gear_;

        // 7. PlayStation DualShock 4 / DualSense lightbar status feedback
        uint8_t ledState = 0;
        uint8_t r = 0, g = 0, b = 0;
        if (state_ == SafetyState::ESTOP_LATCHED) {
            ledState = 1; r = 255; g = 0; b = 0;        // Red: E-STOP
        } else if (state_ == SafetyState::CONNECTED_DISARMED) {
            ledState = 2; r = 255; g = 140; b = 0;      // Amber: Safe idle
        } else if (state_ == SafetyState::ARMED_ACTIVE) {
            ledState = 3; r = 0; g = 255; b = 60;       // Bright green: Live motion
        } else {
            switch (gear_) {
                case Go2SpeedGear::SLOW:   ledState = 4; r = 0;   g = 80;  b = 255; break;
                case Go2SpeedGear::NORMAL: ledState = 5; r = 0;   g = 220; b = 220; break;
                case Go2SpeedGear::SPORT:  ledState = 6; r = 200; g = 0;   b = 255; break;
            }
        }
        if (ledState != lastLedState_) {
            lastLedState_ = ledState;
            fb.updateLed = true;
            fb.r = r;
            fb.g = g;
            fb.b = b;
        }

        prevButtons_ = in.buttons;
        prevDpad_ = in.dpad;
        prevMisc_ = in.miscButtons;
        prevDeadman_ = deadman;

        if (fbOut) *fbOut = fb;
        return cmd;
    }

   private:
    static float slewToward(float current, float target, float maxStep) {
        const float delta = target - current;
        if (delta > maxStep) return current + maxStep;
        if (delta < -maxStep) return current - maxStep;
        return target;
    }

    void zeroSmoothedAxes() {
        smoothVx_ = 0.0f;
        smoothVy_ = 0.0f;
        smoothVyaw_ = 0.0f;
        smoothPitch_ = 0.0f;
    }

    uint32_t seq_ = 0;
    uint32_t lastTickMs_ = 0;
    SafetyState state_ = SafetyState::DISCONNECTED_FAILSAFE;
    bool armed_ = false;
    bool estop_ = true;
    bool failsafe_ = true;
    bool pendingDamp_ = false;
    Go2SpeedGear gear_ = Go2SpeedGear::SLOW;
    uint16_t prevButtons_ = 0;
    uint8_t prevDpad_ = 0;
    uint16_t prevMisc_ = 0;
    bool prevDeadman_ = false;
    uint8_t lastLedState_ = 0xFF;

    float smoothVx_ = 0.0f;
    float smoothVy_ = 0.0f;
    float smoothVyaw_ = 0.0f;
    float smoothPitch_ = 0.0f;
};
