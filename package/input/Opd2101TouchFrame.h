// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

struct Opd2101TouchPoint {
    uint16_t x, y;
    bool active;
};

// Slot i always denotes NT36523 contact identifier i+1. Unlisted IDs lift.
struct Opd2101TouchFrame {
    Opd2101TouchPoint points[10];
};

constexpr unsigned kOpdTouchWidth = 1600;
constexpr unsigned kOpdTouchHeight = 2560;
constexpr unsigned kOpdTouchFingerBytes = 65;
constexpr unsigned kOpdTouchEventBytes = kOpdTouchFingerBytes + 14; // stock elish enables the pen tail

enum class OpdTouchPacketResult { Valid, Recovery, Checksum, Contact };

inline OpdTouchPacketResult opd2101_decode_touch(const uint8_t (&data)[kOpdTouchEventBytes], Opd2101TouchFrame &out)
{
    bool watchdog = true, esd = true;
    for (unsigned i = 0; i < 6; ++i) {
        watchdog &= data[i] == 0xfd || data[i] == 0xfe;
        esd &= data[i] == 0x77;
    }
    if (watchdog || esd) return OpdTouchPacketResult::Recovery;
    uint8_t sum = 0;
    for (unsigned i = 0; i < kOpdTouchFingerBytes; ++i) sum += data[i];
    if (sum) return OpdTouchPacketResult::Checksum;

    Opd2101TouchFrame frame{};
    for (unsigned i = 0; i < 10; ++i) {
        const uint8_t *slot = data + i * 6;
        const unsigned state = slot[0] & 7;
        if (state != 1 && state != 2) continue;
        const unsigned id = slot[0] >> 3;
        const unsigned x = (slot[1] << 4) | (slot[3] >> 4);
        const unsigned y = (slot[2] << 4) | (slot[3] & 15);
        if (!id || id > 10 || frame.points[id - 1].active || x >= kOpdTouchWidth || y >= kOpdTouchHeight)
            return OpdTouchPacketResult::Contact;
        frame.points[id - 1] = {static_cast<uint16_t>(x), static_cast<uint16_t>(y), true};
    }
    out = frame;
    return OpdTouchPacketResult::Valid;
}
