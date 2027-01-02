// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

struct Opd2101TouchPoint {
    uint16_t x, y;
    bool active;
};

struct Opd2101PenState {
    uint16_t x, y, pressure, distance;
    int8_t tiltX, tiltY;
    uint8_t buttons, battery;
    bool inRange, tipDown;
};

// Slot i always denotes NT36523 contact identifier i+1. Unlisted IDs lift.
struct Opd2101TouchFrame {
    Opd2101TouchPoint points[10];
    Opd2101PenState pen;
};

constexpr unsigned kOpdTouchWidth = 1600;
constexpr unsigned kOpdTouchHeight = 2560;
constexpr unsigned kOpdPenMaxX = kOpdTouchWidth * 2;
constexpr unsigned kOpdPenMaxY = kOpdTouchHeight * 2;
constexpr unsigned kOpdPenMaxPressure = 4095;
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
    // Parse NT36523 14-byte active stylus tail (data[65..78] == Linux point_data[66..79]).
    const uint8_t fmt = data[65];
    if (fmt == 0x01) {
        unsigned px = (static_cast<unsigned>(data[66]) << 8) | data[67];
        unsigned py = (static_cast<unsigned>(data[68]) << 8) | data[69];
        if (px >= kOpdPenMaxX) px = kOpdPenMaxX - 1;
        if (py >= kOpdPenMaxY) py = kOpdPenMaxY - 1;
        unsigned pressure = (static_cast<unsigned>(data[70]) << 8) | data[71];
        if (pressure > kOpdPenMaxPressure) pressure = kOpdPenMaxPressure;
        int tx = static_cast<int8_t>(data[72]);
        int ty = static_cast<int8_t>(data[73]);
        if (tx < -90) tx = -90;
        else if (tx > 90) tx = 90;
        if (ty < -90) ty = -90;
        else if (ty > 90) ty = 90;
        const unsigned distance = (static_cast<unsigned>(data[74]) << 8) | data[75];
        frame.pen.x = static_cast<uint16_t>(px);
        frame.pen.y = static_cast<uint16_t>(py);
        frame.pen.pressure = static_cast<uint16_t>(pressure);
        frame.pen.distance = static_cast<uint16_t>(distance);
        frame.pen.tiltX = static_cast<int8_t>(tx);
        frame.pen.tiltY = static_cast<int8_t>(ty);
        frame.pen.buttons = static_cast<uint8_t>(data[76] & 0x03u);
        frame.pen.battery = data[77];
        frame.pen.tipDown = (pressure > 0u);
        frame.pen.inRange = (pressure > 0u || distance > 0u);
    }
    out = frame;
    return OpdTouchPacketResult::Valid;
}
