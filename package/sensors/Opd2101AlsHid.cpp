// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2101 SLPI Ambient Light Sensor (ALS) bridge service.
// Filters millilux samples via ShengAlsHidCore.h and publishes CurrentLux +
// AppleVendor ALS metadata (0xFF00 / 0x04, Built-In = true, matching display
// kUSBContainerID) on an IOService node for CoreBrightness / diagnostics.
#include "ShengAlsHidCore.h"

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSString.h>
#include <mach/mach_time.h>
#include <string.h>

extern "C" {
volatile int32_t opd2101_als_hid_stats[6] = {}; // [0]stg [1]in [2]out [3]copy [4]lux [5]interval
}

namespace {
IOLock *gAlsLock = nullptr;
IOService *gAlsSvc = nullptr;
ShengAlsHidFilter gAlsFilter = {};
uint32_t gAlsStarted = 0;

uint64_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / NSEC_PER_MSEC;
}

void publishContainerID(IOService *svc) {
    uint64_t seed = 0;
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        OSData *id = OSDynamicCast(OSData, chosen->getProperty("unique-chip-id"));
        if (id && id->getLength() >= sizeof(seed)) {
            memcpy(&seed, id->getBytesNoCopy(), sizeof(seed));
        }
        chosen->release();
    }
    char uuid[37];
    sheng_als_format_container_uuid(seed, uuid);
    svc->setProperty("kUSBContainerID", uuid);
}
} // namespace

extern "C" void opd2101_als_hid_start(void) {
    if (__atomic_exchange_n(&gAlsStarted, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    gAlsLock = IOLockAlloc();
    IOService *root = IOService::getPlatform();
    if (!gAlsLock || !root) { opd2101_als_hid_stats[0] = -1; return; }
    IOService *svc = new IOService;
    if (!svc || !svc->init()) {
        if (svc) svc->release();
        opd2101_als_hid_stats[0] = -2;
        return;
    }
    if (!svc->attach(root)) {
        svc->release();
        opd2101_als_hid_stats[0] = -3;
        return;
    }
    svc->setProperty("Built-In", true);
    svc->setProperty("PrimaryUsagePage", SHENG_ALS_HID_USAGE_PAGE_APPLE_VENDOR, 32);
    svc->setProperty("PrimaryUsage", SHENG_ALS_HID_USAGE_ALS, 32);
    svc->setProperty("Transport", "SLPI");
    svc->setProperty("Manufacturer", "OPPO");
    svc->setProperty("Product", "OPD2101 Ambient Light Sensor");
    svc->setProperty("ALSSensorType", 0ULL, 32);
    publishContainerID(svc);
    sheng_als_hid_filter_init(&gAlsFilter, SHENG_ALS_HID_DEFAULT_INTERVAL_US);
    opd2101_als_hid_stats[5] = static_cast<int32_t>(gAlsFilter.report_interval_us);
    svc->registerService();
    __atomic_store_n(&gAlsSvc, svc, __ATOMIC_RELEASE);
    opd2101_als_hid_stats[0] = 1;
    IOLog("[OPD2101 als] service published (0xFF00/0x04)\n");
}

extern "C" void opd2101_als_hid_push(uint32_t mlux) {
    IOService *svc = __atomic_load_n(&gAlsSvc, __ATOMIC_ACQUIRE);
    if (!svc || !gAlsLock) return;
    opd2101_als_hid_stats[1] = opd2101_als_hid_stats[1] + 1;
    const uint32_t lux = sheng_als_mlux_to_lux(mlux);
    const uint64_t ms = nowMs();
    IOLockLock(gAlsLock);
    const int emit = sheng_als_hid_filter_accept(&gAlsFilter, lux, ms);
    IOLockUnlock(gAlsLock);
    opd2101_als_hid_stats[4] = static_cast<int32_t>(lux);
    if (emit) {
        svc->setProperty("CurrentLux", static_cast<unsigned long long>(lux), 32);
        opd2101_als_hid_stats[2] = opd2101_als_hid_stats[2] + 1;
    }
}

extern "C" void opd2101_als_hid_snapshot(char *out, size_t cap) {
    if (!out || cap < 64u) return;
    snprintf(out, cap,
             "[usb] ALS: stg=%d in=%d out=%d copy=%d lux=%d interval_us=%d\r\n",
             opd2101_als_hid_stats[0], opd2101_als_hid_stats[1],
             opd2101_als_hid_stats[2], opd2101_als_hid_stats[3],
             opd2101_als_hid_stats[4], opd2101_als_hid_stats[5]);
}
