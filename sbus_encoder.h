#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace sbus {

constexpr size_t kFrameSize = 25;
constexpr size_t kNumChannels = 16;
constexpr uint8_t kHeaderByte = 0x0F;
constexpr uint8_t kFooterByte = 0x00;

constexpr uint8_t kFlagCh17 = 0x01;
constexpr uint8_t kFlagCh18 = 0x02;
constexpr uint8_t kFlagLostFrame = 0x04;
constexpr uint8_t kFlagFailsafe = 0x08;

// Standard Futaba & Unitree Go2 SBUS raw 11-bit limits
constexpr uint16_t kRawMin = 0;
constexpr uint16_t kRawMax = 2047;
constexpr uint16_t kFutabaMin = 172;
constexpr uint16_t kFutabaMax = 1811;

// Conservative Go2 SBUS channel range (verified across Go2 SBUS bridges)
constexpr uint16_t kGo2Min = 192;
constexpr uint16_t kGo2Mid = 992;
constexpr uint16_t kGo2Max = 1792;
constexpr uint16_t kGo2HalfSpan = 800;  // 992 +/- 800 -> [192, 1792]

// Go2 observed auxiliary signature constants when armed (mechzrobotics / note.com)
constexpr uint16_t kGo2AuxCh9Armed = 1690;
constexpr uint16_t kGo2AuxCh10Armed = 154;

struct Frame {
    uint16_t ch[kNumChannels];
    bool ch17 = false;
    bool ch18 = false;
    bool lostFrame = false;
    bool failsafe = false;

    void setAllNeutral() {
        for (size_t i = 0; i < kNumChannels; ++i) {
            ch[i] = kGo2Mid;
        }
        ch17 = false;
        ch18 = false;
        lostFrame = false;
        failsafe = false;
    }
};

inline uint16_t clamp11Bit(int32_t value) {
    if (value < static_cast<int32_t>(kRawMin)) return kRawMin;
    if (value > static_cast<int32_t>(kRawMax)) return kRawMax;
    return static_cast<uint16_t>(value);
}

inline uint16_t normalizedToGo2Channel(float normalized) {
    if (normalized > 1.0f) normalized = 1.0f;
    if (normalized < -1.0f) normalized = -1.0f;
    const float raw = static_cast<float>(kGo2Mid) + normalized * static_cast<float>(kGo2HalfSpan);
    int32_t rounded = static_cast<int32_t>(raw >= 0.0f ? (raw + 0.5f) : (raw - 0.5f));
    if (rounded < static_cast<int32_t>(kGo2Min)) rounded = kGo2Min;
    if (rounded > static_cast<int32_t>(kGo2Max)) rounded = kGo2Max;
    return static_cast<uint16_t>(rounded);
}

// Bit-exact Futaba SBUS 25-byte LSB-first packing (16 x 11-bit channels).
inline void encode(const Frame& frame, uint8_t out[kFrameSize]) {
    uint16_t c[kNumChannels];
    for (size_t i = 0; i < kNumChannels; ++i) {
        c[i] = frame.ch[i] & 0x07FF;
    }

    out[0] = kHeaderByte;
    out[1]  = static_cast<uint8_t>((c[0] & 0x00FF));
    out[2]  = static_cast<uint8_t>(((c[0] >> 8) & 0x0007) | ((c[1] << 3) & 0x00F8));
    out[3]  = static_cast<uint8_t>(((c[1] >> 5) & 0x003F) | ((c[2] << 6) & 0x00C0));
    out[4]  = static_cast<uint8_t>(((c[2] >> 2) & 0x00FF));
    out[5]  = static_cast<uint8_t>(((c[2] >> 10) & 0x0001) | ((c[3] << 1) & 0x00FE));
    out[6]  = static_cast<uint8_t>(((c[3] >> 7) & 0x000F) | ((c[4] << 4) & 0x00F0));
    out[7]  = static_cast<uint8_t>(((c[4] >> 4) & 0x007F) | ((c[5] << 7) & 0x0080));
    out[8]  = static_cast<uint8_t>(((c[5] >> 1) & 0x00FF));
    out[9]  = static_cast<uint8_t>(((c[5] >> 9) & 0x0003) | ((c[6] << 2) & 0x00FC));
    out[10] = static_cast<uint8_t>(((c[6] >> 6) & 0x001F) | ((c[7] << 5) & 0x00E0));
    out[11] = static_cast<uint8_t>(((c[7] >> 3) & 0x00FF));

    out[12] = static_cast<uint8_t>((c[8] & 0x00FF));
    out[13] = static_cast<uint8_t>(((c[8] >> 8) & 0x0007) | ((c[9] << 3) & 0x00F8));
    out[14] = static_cast<uint8_t>(((c[9] >> 5) & 0x003F) | ((c[10] << 6) & 0x00C0));
    out[15] = static_cast<uint8_t>(((c[10] >> 2) & 0x00FF));
    out[16] = static_cast<uint8_t>(((c[10] >> 10) & 0x0001) | ((c[11] << 1) & 0x00FE));
    out[17] = static_cast<uint8_t>(((c[11] >> 7) & 0x000F) | ((c[12] << 4) & 0x00F0));
    out[18] = static_cast<uint8_t>(((c[12] >> 4) & 0x007F) | ((c[13] << 7) & 0x0080));
    out[19] = static_cast<uint8_t>(((c[13] >> 1) & 0x00FF));
    out[20] = static_cast<uint8_t>(((c[13] >> 9) & 0x0003) | ((c[14] << 2) & 0x00FC));
    out[21] = static_cast<uint8_t>(((c[14] >> 6) & 0x001F) | ((c[15] << 5) & 0x00E0));
    out[22] = static_cast<uint8_t>(((c[15] >> 3) & 0x00FF));

    uint8_t flags = 0;
    if (frame.ch17) flags |= kFlagCh17;
    if (frame.ch18) flags |= kFlagCh18;
    if (frame.lostFrame) flags |= kFlagLostFrame;
    if (frame.failsafe) flags |= kFlagFailsafe;
    out[23] = flags;
    out[24] = kFooterByte;
}

// Decode and validate a 25-byte Futaba SBUS frame (used for loopback & self-tests).
inline bool decode(const uint8_t in[kFrameSize], Frame& out) {
    if (in[0] != kHeaderByte || in[24] != kFooterByte) {
        return false;
    }

    out.ch[0]  = static_cast<uint16_t>(((in[1]  | (static_cast<uint16_t>(in[2])  << 8)) & 0x07FF));
    out.ch[1]  = static_cast<uint16_t>((((in[2]  >> 3) | (static_cast<uint16_t>(in[3])  << 5)) & 0x07FF));
    out.ch[2]  = static_cast<uint16_t>((((in[3]  >> 6) | (static_cast<uint16_t>(in[4])  << 2) |
                                         (static_cast<uint16_t>(in[5]) << 10)) & 0x07FF));
    out.ch[3]  = static_cast<uint16_t>((((in[5]  >> 1) | (static_cast<uint16_t>(in[6])  << 7)) & 0x07FF));
    out.ch[4]  = static_cast<uint16_t>((((in[6]  >> 4) | (static_cast<uint16_t>(in[7])  << 4)) & 0x07FF));
    out.ch[5]  = static_cast<uint16_t>((((in[7]  >> 7) | (static_cast<uint16_t>(in[8])  << 1) |
                                         (static_cast<uint16_t>(in[9]) << 9)) & 0x07FF));
    out.ch[6]  = static_cast<uint16_t>((((in[9]  >> 2) | (static_cast<uint16_t>(in[10]) << 6)) & 0x07FF));
    out.ch[7]  = static_cast<uint16_t>((((in[10] >> 5) | (static_cast<uint16_t>(in[11]) << 3)) & 0x07FF));

    out.ch[8]  = static_cast<uint16_t>(((in[12] | (static_cast<uint16_t>(in[13]) << 8)) & 0x07FF));
    out.ch[9]  = static_cast<uint16_t>((((in[13] >> 3) | (static_cast<uint16_t>(in[14]) << 5)) & 0x07FF));
    out.ch[10] = static_cast<uint16_t>((((in[14] >> 6) | (static_cast<uint16_t>(in[15]) << 2) |
                                         (static_cast<uint16_t>(in[16]) << 10)) & 0x07FF));
    out.ch[11] = static_cast<uint16_t>((((in[16] >> 1) | (static_cast<uint16_t>(in[17]) << 7)) & 0x07FF));
    out.ch[12] = static_cast<uint16_t>((((in[17] >> 4) | (static_cast<uint16_t>(in[18]) << 4)) & 0x07FF));
    out.ch[13] = static_cast<uint16_t>((((in[18] >> 7) | (static_cast<uint16_t>(in[19]) << 1) |
                                         (static_cast<uint16_t>(in[20]) << 9)) & 0x07FF));
    out.ch[14] = static_cast<uint16_t>((((in[20] >> 2) | (static_cast<uint16_t>(in[21]) << 6)) & 0x07FF));
    out.ch[15] = static_cast<uint16_t>((((in[21] >> 5) | (static_cast<uint16_t>(in[22]) << 3)) & 0x07FF));

    const uint8_t flags = in[23];
    out.ch17 = (flags & kFlagCh17) != 0;
    out.ch18 = (flags & kFlagCh18) != 0;
    out.lostFrame = (flags & kFlagLostFrame) != 0;
    out.failsafe = (flags & kFlagFailsafe) != 0;
    return true;
}

}  // namespace sbus
