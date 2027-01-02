// SPDX-License-Identifier: BSD-2-Clause-Patent
// Read-only SM8250 TSENS v2.4 temperature probe for OPD2101 (OPPO Pad 1).
// Verified against OPD2101 live.dts:
//   TSENS0: SROT = 0x0c222000, TM = 0x0c263000 (16 channels: aoss0, cpu-s0..3, cpuss0..1, cpu-g0..7, gpuss0)
//   TSENS1: SROT = 0x0c223000, TM = 0x0c265000 ( 9 channels: aoss1, cwlan, video, ddr, q6-hvx, camera, cmpss, npu, gpuss1)
// Sampling & bad-sensor filtering match UniXNU-sheng/package/ThermalProbe.h.
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <limits.h>
#include <stddef.h>
#include <stdint.h>

namespace {

constexpr uint64_t kSrotBase[2] = {0x0c222000ULL, 0x0c223000ULL};
constexpr uint64_t kTmBase[2]   = {0x0c263000ULL, 0x0c265000ULL};
constexpr unsigned kChanCount[2] = {16u, 9u};
constexpr uint32_t kSrotVer     = 0x00u;
constexpr uint32_t kSrotCtrl    = 0x04u;
constexpr uint32_t kTmStatus    = 0xa0u;
constexpr uint32_t kCtrlEnable  = 1u << 0;
constexpr uint32_t kCtrlShift   = 3u;
constexpr uint32_t kTempMask    = 0xfffu;
constexpr uint32_t kStatusValid = 1u << 21;
constexpr int32_t  kTempNone    = INT32_MIN;
constexpr int32_t  kMinValidMc  = 5000;    // 5.0 C
constexpr int32_t  kMaxValidMc  = 125000;  // 125.0 C

struct ThermalState {
    volatile uint32_t started = 0;
    volatile uint32_t samples = 0;
    uint32_t ver[2] = {};
    uint32_t ctrl[2] = {};
    int32_t mc[2][16] = {};
    int32_t cpuMaxMc = kTempNone;
    int32_t gpuMaxMc = kTempNone;
    int32_t ddrMc    = kTempNone;
    int32_t socStdMc = kTempNone;
    uint32_t validCnt = 0;
    uint32_t badCnt   = 0;
    uint32_t pressure = 0; // 0:<65C 1:65-75C 2:75-85C 3:>=85C
};

ThermalState g;
IOMemoryMap *gSrotMap[2] = {};
IOMemoryMap *gTmMap[2]   = {};
volatile uint32_t *gSrot[2] = {};
volatile uint32_t *gTm[2]   = {};

inline uint32_t rd32(volatile uint32_t *base, uint32_t off) {
    return base[off / 4u];
}

inline int32_t statusToMc(uint32_t st) {
    const uint32_t field = st & kTempMask;
    const int32_t tenths = (field & 0x800u) ? (static_cast<int32_t>(field) - 0x1000) : static_cast<int32_t>(field);
    return tenths * 100;
}

IOMemoryMap *mapWindow(uint64_t pa, volatile uint32_t **outVa) {
    IODeviceMemory *m = IODeviceMemory::withRange(pa, 0x1000u);
    IOMemoryMap *map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    if (map && outVa) *outVa = reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress());
    return map;
}

void sampleOnce() {
    int32_t cpuMax = kTempNone;
    int32_t gpuMax = kTempNone;
    int32_t ddr    = kTempNone;
    uint32_t valid = 0;
    uint32_t bad   = 0;

    for (unsigned c = 0; c < 2u; ++c) {
        if (!gSrot[c] || !gTm[c]) continue;
        const uint32_t ctrl = g.ctrl[c];
        for (unsigned s = 0; s < kChanCount[c]; ++s) {
            g.mc[c][s] = kTempNone;
            if (!((ctrl & kCtrlEnable) && ((ctrl >> (kCtrlShift + s)) & 1u))) continue;

            uint32_t st[3] = {};
            unsigned reads = 0;
            do {
                st[reads] = rd32(gTm[c], kTmStatus + 4u * s);
            } while (!(st[reads++] & kStatusValid) && reads < 3u);

            int32_t val = kTempNone;
            bool picked = false;
            for (unsigned i = 0; i < reads; ++i) {
                if (st[i] & kStatusValid) { val = statusToMc(st[i]); picked = true; break; }
            }
            if (!picked) {
                for (unsigned i = 1; i < reads; ++i) {
                    if ((st[i] & kTempMask) == (st[i - 1] & kTempMask)) {
                        val = statusToMc(st[i]);
                        picked = true;
                        break;
                    }
                }
            }
            if (!picked) continue;
            if (val < kMinValidMc || val > kMaxValidMc) {
                ++bad;
                continue;
            }
            g.mc[c][s] = val;
            ++valid;

            if (c == 0u && s >= 1u && s <= 14u) {
                if (val > cpuMax) cpuMax = val;
            } else if ((c == 0u && s == 15u) || (c == 1u && s == 8u)) {
                if (val > gpuMax) gpuMax = val;
            } else if (c == 1u && s == 3u) {
                ddr = val;
            }
        }
    }

    int32_t stdMc = cpuMax;
    if (gpuMax > stdMc) stdMc = gpuMax;
    if (ddr > stdMc) stdMc = ddr;

    g.cpuMaxMc = cpuMax;
    g.gpuMaxMc = gpuMax;
    g.ddrMc = ddr;
    g.socStdMc = stdMc;
    g.validCnt = valid;
    g.badCnt = bad;
    if (stdMc == kTempNone || stdMc < 65000) g.pressure = 0u;
    else if (stdMc < 75000) g.pressure = 1u;
    else if (stdMc < 85000) g.pressure = 2u;
    else g.pressure = 3u;
    __atomic_fetch_add(&g.samples, 1u, __ATOMIC_RELAXED);
}

void thermalThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 thermal");
    for (unsigned c = 0; c < 2u; ++c) {
        gSrotMap[c] = mapWindow(kSrotBase[c], &gSrot[c]);
        gTmMap[c]   = mapWindow(kTmBase[c], &gTm[c]);
        if (gSrot[c]) {
            g.ver[c]  = rd32(gSrot[c], kSrotVer);
            g.ctrl[c] = rd32(gSrot[c], kSrotCtrl);
        }
    }
    sampleOnce();
    IOLog("[OPD2101 thermal] ver=(0x%08x,0x%08x) std=%d cpu=%d gpu=%d ddr=%d valid=%u bad=%u\n",
          g.ver[0], g.ver[1], g.socStdMc, g.cpuMaxMc, g.gpuMaxMc, g.ddrMc, g.validCnt, g.badCnt);
    for (;;) {
        IOSleep(2000);
        sampleOnce();
    }
}

void fmtTemp(char *dst, size_t cap, int32_t mc) {
    if (mc == kTempNone) {
        snprintf(dst, cap, "NA");
    } else {
        const int32_t d = mc / 1000;
        const int32_t f = ((mc < 0 ? -mc : mc) % 1000) / 100;
        snprintf(dst, cap, "%d.%d", d, f);
    }
}

} // namespace

extern "C" void opd2101_thermal_probe(void) {
    if (__atomic_exchange_n(&g.started, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    thread_t th = nullptr;
    if (kernel_thread_start(thermalThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    } else {
        __atomic_store_n(&g.started, 0u, __ATOMIC_RELEASE);
    }
}

extern "C" int32_t opd2101_thermal_soc_mc(void) {
    return g.socStdMc;
}

extern "C" void opd2101_thermal_snapshot(char *out, size_t cap) {
    if (!out || cap < 128u) return;
    char sStd[16], sCpu[16], sGpu[16], sDdr[16];
    fmtTemp(sStd, sizeof(sStd), g.socStdMc);
    fmtTemp(sCpu, sizeof(sCpu), g.cpuMaxMc);
    fmtTemp(sGpu, sizeof(sGpu), g.gpuMaxMc);
    fmtTemp(sDdr, sizeof(sDdr), g.ddrMc);
    int pos = snprintf(out, cap,
                       "[usb] THERMAL: n=%u std=%sC cpu=%sC gpu=%sC ddr=%sC lvl=%u valid=%u bad=%u\r\n"
                       "[usb] TSENS0(ctrl=0x%06x):",
                       g.samples, sStd, sCpu, sGpu, sDdr, g.pressure, g.validCnt, g.badCnt, g.ctrl[0]);
    for (unsigned s = 0; s < kChanCount[0] && pos > 0 && static_cast<size_t>(pos) + 12u < cap; ++s) {
        char t[12];
        fmtTemp(t, sizeof(t), g.mc[0][s]);
        pos += snprintf(out + pos, cap - static_cast<size_t>(pos), " %u=%s", s, t);
    }
    if (pos > 0 && static_cast<size_t>(pos) + 32u < cap) {
        pos += snprintf(out + pos, cap - static_cast<size_t>(pos), "\r\n[usb] TSENS1(ctrl=0x%06x):", g.ctrl[1]);
    }
    for (unsigned s = 0; s < kChanCount[1] && pos > 0 && static_cast<size_t>(pos) + 12u < cap; ++s) {
        char t[12];
        fmtTemp(t, sizeof(t), g.mc[1][s]);
        pos += snprintf(out + pos, cap - static_cast<size_t>(pos), " %u=%s", s, t);
    }
    if (pos > 0 && static_cast<size_t>(pos) + 3u < cap) {
        snprintf(out + pos, cap - static_cast<size_t>(pos), "\r\n");
    }
}
