#pragma once

#include <stdint.h>

namespace go2cfg {

// Firmware identity
constexpr const char* kFirmwareName = "go2_ps_controller";
constexpr const char* kFirmwareVersion = "1.0.1-gosafe";

// Standalone GoSafe V1.0 operation: UART2 SBUS TX starts enabled at boot,
// transmitting DISCONNECTED_FAILSAFE (CH5=192 locked, fs=1, neutral sticks)
// until a controller pairs and is explicitly unlatched & armed (Options x2).
constexpr bool kSbusTxEnabledAtBoot = true;

// Serial console configuration
constexpr uint32_t kSerialBaud = 115200;

// Hardware SBUS UART2 pins on ESP32 DevKitC WROOM-32D (100000 baud, 8E2, inverted)
constexpr uint32_t kSbusBaud = 100000;
constexpr int kSbusRxPin = 16;  // UART2 RX (used for GPIO17->GPIO16 loopback validation)
constexpr int kSbusTxPin = 17;  // UART2 TX -> Go2 SBUS signal (inverted TTL)

// Onboard status LED and BOOT button on ESP32 DevKitC (WROOM-32D)
// GPIO0 is a boot strapping pin (HIGH = SPI flash boot, LOW = ROM download),
// safe as runtime INPUT_PULLUP after boot for standalone pairing recovery.
constexpr int kStatusLedPin = 2;
constexpr int kBootButtonPin = 0;
constexpr uint32_t kBootDebounceMs = 40;
constexpr uint32_t kBootLongPressMs = 3000;
constexpr uint32_t kPairingRecoveryWindowMs = 60000;

// Loop and telemetry timing
constexpr uint32_t kControlLoopPeriodMs = 20;      // 50 Hz control & SBUS frame cadence
constexpr uint32_t kControlLoopPeriodUs = 20000;   // Exact 20,000 us period
constexpr uint32_t kTelemetryPeriodMs = 100;       // 10 Hz streaming telemetry
// Stale controller input threshold: 75 ms so detection + next 20 ms tick is guaranteed <= 100 ms.
constexpr uint32_t kFailsafeTimeoutMs = 75;
constexpr uint32_t kActionPulseMs = 300;           // 15 SBUS frames @ 50 Hz for discrete actions

// Analog stick normalization (Bluepad32 axes range: -511..512)
constexpr float kStickMaxRaw = 512.0f;
constexpr float kStickDeadzone = 0.10f;            // 10% deadzone
constexpr float kStickExpo = 0.35f;                // Cubic/linear blend for low-speed precision
constexpr float kArmCenterTolerance = 0.08f;       // Sticks must be centered to arm

// Normalized axis slew rate limit (units/sec, 0..1 scale) during active driving.
// Full 0 -> 1.0 ramp takes ~0.33 s; releasing L1 / Stop / E-STOP zeroes instantaneously.
constexpr float kAxisSlewRatePerSec = 3.0f;

// Conservative Go2 Pro velocity & SBUS amplitude scale per gear
struct SpeedProfile {
    const char* name;
    float sbusScale;  // Fraction of +/-800 SBUS stick span (0.0..1.0)
    float maxVx;      // Reference m/s (telemetry)
    float maxVy;      // Reference m/s (telemetry)
    float maxVyaw;    // Reference rad/s (telemetry)
    float maxPitch;   // Reference rad (telemetry)
};

constexpr SpeedProfile kSpeedProfiles[3] = {
    {"SLOW",   0.35f, 0.35f, 0.20f, 0.50f, 0.15f},
    {"NORMAL", 0.65f, 0.80f, 0.45f, 1.00f, 0.25f},
    {"SPORT",  1.00f, 1.30f, 0.65f, 1.50f, 0.30f},
};

}  // namespace go2cfg
