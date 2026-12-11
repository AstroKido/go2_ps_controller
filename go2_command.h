#pragma once

#include <stdint.h>

enum class SafetyState : uint8_t {
    DISCONNECTED_FAILSAFE = 0,  // No active controller or timeout -> sticks 992 + SBUS failsafe
    CONNECTED_DISARMED = 1,     // Controller paired, safe idle -> sticks 992
    ARMED_IDLE = 2,             // Armed, L1 deadman released -> sticks 992, actions allowed
    ARMED_ACTIVE = 3,           // Armed + L1 deadman held -> scaled slew-limited stick motion
    ESTOP_LATCHED = 4,          // Emergency stop -> sticks 992, DAMP, requires Options w/ centered sticks
};

enum class Go2SpeedGear : uint8_t {
    SLOW = 0,
    NORMAL = 1,
    SPORT = 2,
};

enum class Go2Action : uint8_t {
    NONE = 0,
    DAMP,
    UNLOCK_START,
    BALANCE_STAND,
    STOP_MOVE,
    POSTURE_TOGGLE,
    STAND_UP,
    STAND_DOWN,
    RECOVERY_STAND,
    SIT,
    HELLO,
};

enum class SbusChannelProfile : uint8_t {
    GO2_STANDARD = 0,   // mechzrobotics/Unitree_GO2_SBUS & note.com layout (CH1=Rx, CH2=Ry, CH3=Ly, CH4=Lx)
    GO2_UNLEASHED = 1,  // BenCaunt/go2-sbus-unleashed AETR layout (CH1=Lx, CH2=Ly, CH3=Ry, CH4=Rx)
};

struct Go2Command {
    uint32_t seq = 0;
    uint32_t timestampMs = 0;
    SafetyState state = SafetyState::DISCONNECTED_FAILSAFE;
    bool controllerConnected = false;
    bool armed = false;
    bool deadmanHeld = false;
    bool estop = false;
    bool failsafe = true;
    Go2SpeedGear gear = Go2SpeedGear::SLOW;

    // Slew-limited normalized axes in [-1.0, +1.0] (already scaled by gear sbusScale)
    float normVx = 0.0f;     // +forward
    float normVy = 0.0f;     // +left
    float normVyaw = 0.0f;   // +CCW
    float normPitch = 0.0f;  // +nose up

    // Physical reference units for human telemetry
    float vx = 0.0f;         // +forward (m/s)
    float vy = 0.0f;         // +left (m/s)
    float vyaw = 0.0f;       // +CCW (rad/s)
    float bodyPitch = 0.0f;  // +nose up (rad)

    Go2Action action = Go2Action::NONE;
};

inline const char* safetyStateToString(SafetyState state) {
    switch (state) {
        case SafetyState::DISCONNECTED_FAILSAFE: return "DISCONNECTED_FAILSAFE";
        case SafetyState::CONNECTED_DISARMED:    return "CONNECTED_DISARMED";
        case SafetyState::ARMED_IDLE:            return "ARMED_IDLE";
        case SafetyState::ARMED_ACTIVE:          return "ARMED_ACTIVE";
        case SafetyState::ESTOP_LATCHED:         return "ESTOP_LATCHED";
    }
    return "UNKNOWN";
}

inline const char* go2ActionToString(Go2Action action) {
    switch (action) {
        case Go2Action::NONE:           return "NONE";
        case Go2Action::DAMP:           return "DAMP";
        case Go2Action::UNLOCK_START:   return "UNLOCK_START";
        case Go2Action::BALANCE_STAND:  return "BALANCE_STAND";
        case Go2Action::STOP_MOVE:      return "STOP_MOVE";
        case Go2Action::POSTURE_TOGGLE: return "POSTURE_TOGGLE";
        case Go2Action::STAND_UP:       return "STAND_UP";
        case Go2Action::STAND_DOWN:     return "STAND_DOWN";
        case Go2Action::RECOVERY_STAND: return "RECOVERY_STAND";
        case Go2Action::SIT:            return "SIT";
        case Go2Action::HELLO:          return "HELLO";
    }
    return "UNKNOWN";
}

inline const char* go2GearToString(Go2SpeedGear gear) {
    switch (gear) {
        case Go2SpeedGear::SLOW:   return "SLOW";
        case Go2SpeedGear::NORMAL: return "NORMAL";
        case Go2SpeedGear::SPORT:  return "SPORT";
    }
    return "UNKNOWN";
}

inline const char* sbusProfileToString(SbusChannelProfile profile) {
    switch (profile) {
        case SbusChannelProfile::GO2_STANDARD:  return "GO2_STANDARD";
        case SbusChannelProfile::GO2_UNLEASHED: return "GO2_UNLEASHED";
    }
    return "UNKNOWN";
}
