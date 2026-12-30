// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2101 camera service ABI (ported from UniXNU-gts7xlwifi T970CameraAbi.h).
#ifndef OPD2101_CAMERA_ABI_H
#define OPD2101_CAMERA_ABI_H
#include <stdint.h>

#define OPD2101_CAMERA_MAGIC 0x4f504341u   /* 'OPCA' */
#define OPD2101_CAMERA_VERSION 1u
#define OPD2101_CAMERA_NONE 0xffffffffu
#define OPD2101_CAMERA_MAX_BUFFERS 4u

enum {
    Opd2101CameraStart = 0,
    Opd2101CameraStop = 1,
    Opd2101CameraSetExposure = 2,
    Opd2101CameraReport = 3,
};

enum {
    Opd2101CameraMemoryControl = 0,
    Opd2101CameraMemoryFrames = 1,
};

enum {
    Opd2101CameraIdle = 0,
    Opd2101CameraStarting = 1,
    Opd2101CameraStreaming = 2,
    Opd2101CameraStopped = 3,
    Opd2101CameraFailed = 4,
};

typedef struct {
    uint32_t magic, version;
    volatile uint32_t state;
    volatile int32_t error;
    volatile uint32_t width, height, stride, data_type;
    volatile uint32_t buffers, buffer_bytes;
    volatile uint32_t buffer_offset[OPD2101_CAMERA_MAX_BUFFERS];
    volatile uint32_t seq;
    volatile uint32_t latest;
    volatile uint32_t writing;
    volatile uint32_t reading;
    volatile uint64_t timestamp;
    volatile uint32_t exposure, gain, mean, timeouts;
    volatile uint32_t manual_exposure, manual_gain;
    volatile uint32_t frame_bytes;
    uint32_t reserved[7];
} Opd2101CameraControl;

#endif
