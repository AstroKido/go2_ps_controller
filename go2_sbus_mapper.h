#pragma once

#include <stdint.h>

#include "config.h"
#include "go2_command.h"
#include "sbus_encoder.h"

// Translates a safety-gated Go2Command into a 16-channel Unitree Go2 SBUS frame
// with deterministic timed pulses for discrete actions and strict safety clamping.
class Go2SbusMapper {
   public:
    void reset() {
        activeAction_ = Go2Action::NONE;
        actionExpiresMs_ = 0;
    }

    void setProfile(SbusChannelProfile profile) { profile_ = profile; }
    SbusChannelProfile profile() const { return profile_; }

    sbus::Frame buildFrame(const Go2Command& cmd) {
        sbus::Frame frame{};
        frame.setAllNeutral();

        // NOTE: 992 is proportional center for stick channels CH1..CH4 ONLY.
        // Do NOT assume 992 is an inactive/safe value for auxiliary channels CH5..CH16
        // on an unverified Go2 Pro receiver; CH5..CH16 semantics remain UNVERIFIED_ON_ROBOT.

        // Expire finished pulses first so an already-elapsed STOP_MOVE/DAMP does not drop a later action
        if (activeAction_ != Go2Action::NONE &&
            static_cast<int32_t>(cmd.timestampMs - actionExpiresMs_) >= 0) {
            activeAction_ = Go2Action::NONE;
        }

        // Latch new discrete actions for kActionPulseMs, except DAMP/STOP_MOVE always override
        if (cmd.action == Go2Action::DAMP || cmd.action == Go2Action::STOP_MOVE) {
            activeAction_ = cmd.action;
            actionExpiresMs_ = cmd.timestampMs + go2cfg::kActionPulseMs;
        } else if (cmd.action != Go2Action::NONE &&
                   activeAction_ != Go2Action::DAMP &&
                   activeAction_ != Go2Action::STOP_MOVE) {
            activeAction_ = cmd.action;
            actionExpiresMs_ = cmd.timestampMs + go2cfg::kActionPulseMs;
        }

        // 1. Disconnected / timeout failsafe: stick neutral (992) + SBUS failsafe & lost-frame flags
        // Auxiliary channels: CH5=192, CH6=192 settled; during GO2_STANDARD DAMP pulse, CH6=992, CH9=1792
        if (cmd.state == SafetyState::DISCONNECTED_FAILSAFE || cmd.failsafe) {
            frame.failsafe = true;
            frame.lostFrame = true;
            frame.ch[4] = sbus::kGo2Min;
            frame.ch[5] = sbus::kGo2Min;
            if (profile_ == SbusChannelProfile::GO2_STANDARD &&
                activeAction_ == Go2Action::DAMP) {
                // Verified sbus_handle 16ch disassembly: CH5<=499, CH6 in [500..1500], CH9>1500 -> userCmd=3 (Damp, api_id=1001)
                frame.ch[5] = sbus::kGo2Mid;
                frame.ch[8] = sbus::kGo2Max;
            }
            return frame;
        }

        // 2. E-STOP / fault latched: stick neutral (992), clear armed flags, emit bounded DAMP pulse when triggered
        if (cmd.state == SafetyState::ESTOP_LATCHED || cmd.estop) {
            frame.failsafe = false;
            frame.lostFrame = false;
            frame.ch[4] = sbus::kGo2Min;  // CH5 Low
            if (profile_ == SbusChannelProfile::GO2_STANDARD &&
                activeAction_ == Go2Action::DAMP) {
                frame.ch[5] = sbus::kGo2Mid;  // CH6 Mid during DAMP pulse
                frame.ch[7] = sbus::kGo2Mid;  // CH8 Neutral (avoid toggle edge)
                frame.ch[8] = sbus::kGo2Max;  // CH9 High -> userCmd=3 (Damp, api_id=1001)
            } else {
                frame.ch[5] = sbus::kGo2Min;  // Keep gear at SLOW when settled
                frame.ch[7] = sbus::kGo2Min;  // Settled non-toggle CH8 Low
            }
            return frame;
        }

        // 3. Stick channels (strictly neutral 992 unless ARMED_ACTIVE and no stop pulse active)
        const bool stopPulseActive = (activeAction_ == Go2Action::STOP_MOVE || activeAction_ == Go2Action::DAMP);
        const bool motionAllowed = (cmd.state == SafetyState::ARMED_ACTIVE) && !stopPulseActive;
        const float chVx = motionAllowed ? cmd.normVx : 0.0f;
        const float chVy = motionAllowed ? cmd.normVy : 0.0f;
        const float chVyaw = motionAllowed ? cmd.normVyaw : 0.0f;
        const float chPitch = motionAllowed ? cmd.normPitch : 0.0f;

        // Convert Go2 ROS body axes (+vy left, +vyaw CCW) to RC stick right-positive convention
        const uint16_t sbusRx = sbus::normalizedToGo2Channel(-chVyaw);   // +right = CW turn
        const uint16_t sbusRy = sbus::normalizedToGo2Channel(chPitch);   // +up = nose up
        const uint16_t sbusLy = sbus::normalizedToGo2Channel(chVx);      // +up = forward
        const uint16_t sbusLx = sbus::normalizedToGo2Channel(-chVy);     // +right = strafe right

        if (profile_ == SbusChannelProfile::GO2_STANDARD) {
            // Verified mechzrobotics/Unitree_GO2_SBUS & note.com layout
            frame.ch[0] = sbusRx;  // CH1: Rx (Yaw)
            frame.ch[1] = sbusRy;  // CH2: Ry (Pitch)
            frame.ch[2] = sbusLy;  // CH3: Ly (Forward/Back)
            frame.ch[3] = sbusLx;  // CH4: Lx (Lateral Strafe)
        } else {
            // BenCaunt/go2-sbus-unleashed AETR layout
            frame.ch[0] = sbusLx;  // CH1: Strafe
            frame.ch[1] = sbusLy;  // CH2: Forward/Back
            frame.ch[2] = sbusRy;  // CH3: Pitch / Throttle
            frame.ch[3] = sbusRx;  // CH4: Yaw / Turn
        }

        // 4. Auxiliary mode & gear switches (CH5, CH6)
        frame.ch[4] = cmd.armed ? sbus::kGo2Max : sbus::kGo2Mid;
        switch (cmd.gear) {
            case Go2SpeedGear::SLOW:   frame.ch[5] = sbus::kGo2Min; break;
            case Go2SpeedGear::NORMAL: frame.ch[5] = sbus::kGo2Mid; break;
            case Go2SpeedGear::SPORT:  frame.ch[5] = sbus::kGo2Max; break;
        }

        // 5. Go2 observed auxiliary signature channel when armed (CH10); keep CH9 neutral (992) during idle
        // so CH9>1500 in NORMAL gear cannot trigger Dance1 (userCmd=14, api_id=1022).
        if (profile_ == SbusChannelProfile::GO2_STANDARD && cmd.armed) {
            frame.ch[9] = sbus::kGo2AuxCh10Armed;  // CH10 = 154
        }

        // 6. Discrete timed action pulses (CH5/CH7/CH8/CH9/CH11/CH12/CH13)
        switch (activeAction_) {
            case Go2Action::POSTURE_TOGGLE:
                if (profile_ == SbusChannelProfile::GO2_STANDARD) {
                    // Verified sbus_handle 16ch disassembly: CH5<=499 + CH8 rising >1060 toggles StandUp(1004) <-> StandDown(1005).
                    frame.ch[4] = sbus::kGo2Min;   // CH5 Low
                    frame.ch[7] = sbus::kGo2Max;   // CH8 High (single stateful CH8 posture toggle)
                } else {
                    frame.ch[6] = sbus::kGo2Max;   // Fallback for GO2_UNLEASHED
                }
                break;
            case Go2Action::STAND_UP:
                if (profile_ == SbusChannelProfile::GO2_STANDARD) {
                    frame.ch[4] = sbus::kGo2Min;   // CH5 Low
                    frame.ch[7] = sbus::kGo2Max;   // CH8 High (stateful Go2 16ch posture toggle)
                } else {
                    frame.ch[6] = sbus::kGo2Max;   // CH7 High
                }
                break;
            case Go2Action::STAND_DOWN:
                if (profile_ == SbusChannelProfile::GO2_STANDARD) {
                    frame.ch[4] = sbus::kGo2Min;   // CH5 Low
                    frame.ch[7] = sbus::kGo2Max;   // CH8 High (stateful Go2 16ch posture toggle)
                } else {
                    frame.ch[6] = sbus::kGo2Min;   // CH7 Low
                }
                break;
            case Go2Action::SIT:
                frame.ch[6] = sbus::kGo2Min;       // CH7 Low
                break;
            case Go2Action::BALANCE_STAND:
                frame.ch[7] = sbus::kGo2Max;       // CH8 High
                break;
            case Go2Action::STOP_MOVE:
                frame.ch[7] = sbus::kGo2Min;       // CH8 Low
                break;
            case Go2Action::RECOVERY_STAND:
                frame.ch[10] = sbus::kGo2Max;      // CH11 High
                break;
            case Go2Action::UNLOCK_START:
                if (profile_ == SbusChannelProfile::GO2_STANDARD) {
                    // Verified sbus_handle 16ch disassembly (channel_command):
                    // userCmd = 5 (BalanceStand + clear boot lock [SbusHandle+56]) requires
                    // CH5 in Mid [500..1500] while CH13 transitions from prev == 992 to > 992.
                    frame.ch[4] = sbus::kGo2Mid;   // CH5 Mid (992) during unlock pulse
                }
                frame.ch[12] = sbus::kGo2Max;      // CH13 Start/Unlock pulse
                break;
            case Go2Action::DAMP:
                frame.ch[4] = sbus::kGo2Min;       // CH5 Low
                if (profile_ == SbusChannelProfile::GO2_STANDARD) {
                    frame.ch[5] = sbus::kGo2Mid;   // CH6 Mid
                    frame.ch[8] = sbus::kGo2Max;   // CH9 High -> userCmd=3 (Damp, api_id=1001)
                }
                break;
            case Go2Action::HELLO:
                frame.ch[11] = sbus::kGo2Max;      // CH12 Select/Trick pulse
                break;
            case Go2Action::NONE:
                break;
        }

        return frame;
    }

   private:
    SbusChannelProfile profile_ = SbusChannelProfile::GO2_STANDARD;
    Go2Action activeAction_ = Go2Action::NONE;
    uint32_t actionExpiresMs_ = 0;
};
