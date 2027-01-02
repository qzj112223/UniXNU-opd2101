// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2101 (OPPO Pad 1) KTZ8866 WLED backlight on QUPv3_0 SE5 (i2c@994000).
//
// Stock DTBO: KTZ8866@11 on qupv3_se5_i2c (0x994000) with ktz8866_hw_en on
// GPIO62 (owned by the boot loader: the panel is already lit when we start).
// Pins: gpio12 SDA / gpio13 SCL, TLMM north tile (0xf900000), function "qup5"
// = function slot 1 (0x04: drive 2 mA, no pull) -- the same encoding the
// NT36523 touch driver uses for its QUP pins.
//
// GCC (kona; mainline gcc-sm8250 names):
//   gcc_qupv3_wrap0_s5_clk      enable 0x52008 bit 15, halt 0x175fc, RCG 0x17600
//   gcc_qupv3_wrap_0_m_ahb_clk  enable 0x52008 bit 6,  halt 0x17004
//   gcc_qupv3_wrap_0_s_ahb_clk  enable 0x52008 bit 7,  halt 0x17008
//
// Brightness is the chip's 11-bit level (0..2047): BL_BRT_LSB (0x04) bits 2:0
// and BL_BRT_MSB (0x05); BL_EN (0x08) bit 6 is the WLED enable (mainline
// drivers/video/backlight/ktz8866.c).
//
// Exposed as an IOService impersonating AppleARMBacklight so iPadOS 17.7.11
// CoreBrightness / backboardd drives lock-screen blanking (level=0 clears
// BL_EN bit 6) and the Control Center brightness slider over a single
// IOWorkLoop.
//
// Boot-arg opd2101-backlight=0 disables; absent or any other value enables.
// Optional kill-switch: backlight-control=0 skips AppleARMBacklight impersonation.
#include "GeniI2c.h"

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <kern/clock.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSharedPtr.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
void opd2101_backlight_static_init(void) __asm__("__GLOBAL__sub_I_Opd2101Backlight.cpp");
}

namespace {

struct Mmio {
    OSSharedPtr<IOMemoryMap> mapping;
    uintptr_t base = 0;
    bool map(uint64_t pa, size_t length)
    {
        auto memory = IOMemoryDescriptor::withPhysicalAddress(pa, length, kIODirectionInOut);
        if (!memory) return false;
        mapping = OSSharedPtr<IOMemoryMap>(memory->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
        memory->release();
        if (mapping) base = mapping->getVirtualAddress();
        return base != 0;
    }
    uint32_t read(unsigned offset) const { return *reinterpret_cast<volatile uint32_t *>(base + offset); }
    void write(unsigned offset, uint32_t value)
    {
        *reinterpret_cast<volatile uint32_t *>(base + offset) = value;
        asm volatile("dsb sy" ::: "memory");
    }
};

uint32_t ioRead(void *ctx, uint32_t reg) { return static_cast<Mmio *>(ctx)->read(reg); }
void ioWrite(void *ctx, uint32_t reg, uint32_t value) { static_cast<Mmio *>(ctx)->write(reg, value); }

// QUPv3_0 SE5 on Kona.
constexpr unsigned kSeBase = 0x994000, kSeSize = 0x4000;
// GCC 0x52008 (page 0x152000 + 8): wrap0 s5 bit 15, m_ahb bit 6, s_ahb bit 7.
constexpr unsigned kGccVoteBase = 0x152000, kGccVote = 0x008;
constexpr uint32_t kVoteS5 = 1u << 15, kVoteMAhb = 1u << 6, kVoteSAhb = 1u << 7;
constexpr uint32_t kVoteBits = kVoteS5 | kVoteMAhb | kVoteSAhb;
// GCC 0x17xxx page (0x117000): halt registers and the s5 RCG at 0x17600.
constexpr unsigned kGccClockBase = 0x117000;
constexpr unsigned kHaltMAhb = 0x004, kHaltSAhb = 0x008, kHaltS5 = 0x5fc, kRcgS5 = 0x600;
// TLMM north tile 0xf900000: gpio12 at +0xc000, gpio13 at +0xd000.
constexpr unsigned kPin12Base = 0xf90c000;

constexpr uint8_t kAddr = 0x11;
constexpr uint8_t kRegDeviceId = 0x01, kRegBrtLsb = 0x04, kRegBrtMsb = 0x05, kRegBlEn = 0x08;
constexpr uint8_t kBlEnBit = 0x40;

constexpr uint32_t kMaxLevel = 2047u;
constexpr uint32_t kDefaultLevel = 1023u;
constexpr uint32_t kStepMs = 16u;
constexpr uint32_t kMaxFadeMs = 5000u;

unsigned gStage, gLevel, gBlEn, gRegDeviceId, gRegCfg1, gRegCfg2;
unsigned gReads, gWrites, gErrors, gLastError;
unsigned gClockVotes, gClockCfg, gSclCounters;
unsigned gStarted;
unsigned gImpersonated, gPropReqs, gGoal, gFadeMs, gOverrides;
unsigned gPreSleepLevel = 0u;

volatile uint64_t gRequest = 0ULL;
IOTimerEventSource *volatile gRequestTimer = nullptr;
char gBlTrace[16][128] = {};
volatile uint32_t gBlTraceCount = 0u;

void store(unsigned &v, unsigned x) { __atomic_store_n(&v, x, __ATOMIC_RELAXED); }
void increment(unsigned &v) { __atomic_add_fetch(&v, 1, __ATOMIC_RELAXED); }
unsigned load(const unsigned &v) { return __atomic_load_n(&v, __ATOMIC_RELAXED); }

inline bool clocksReady(uint32_t votes, uint32_t master, uint32_t slave, uint32_t engine)
{
    constexpr uint32_t off = 1u << 31;
    constexpr uint32_t slaveHardwareGate = 1u << 1;
    return (votes & kVoteBits) == kVoteBits && !((master | engine) & off) &&
           (!(slave & off) || (slave & slaveHardwareGate));
}

constexpr uint32_t kXoDivMask = 0x371f; // mode, source selector, half-integer divider

struct Controller {
    Mmio se, vote, clocks, pins;
    GeniI2c i2c{};
    uint32_t oldRcg = 0;
    uint32_t oldPins[2]{};
    bool rcgChanged = false, pinsChanged = false, i2cReady = false;

    bool enableClocks()
    {
        vote.write(kGccVote, vote.read(kGccVote) | kVoteBits);
        uint32_t votes = 0, master = 0, slave = 0, engine = 0;
        bool ready = false;
        for (unsigned i = 0;; ++i) {
            votes = vote.read(kGccVote);
            master = clocks.read(kHaltMAhb);
            slave = clocks.read(kHaltSAhb);
            engine = clocks.read(kHaltS5);
            ready = clocksReady(votes, master, slave, engine);
            if (ready || i == 999) break;
            IODelay(1);
        }
        store(gClockVotes, votes);
        return ready;
    }

    // Put the s5 RCG on the 19.2 MHz XO at divider 1 (what geni i2c's 19.2 MHz
    // table expects). Mirrors the touch driver's configureClock().
    bool configureClock()
    {
        const uint32_t dfs = clocks.read(kRcgS5 + 0x14);
        const uint32_t cfg = clocks.read(kRcgS5 + 4);
        store(gClockCfg, cfg);
        if (dfs & 1) {
            for (unsigned level = 0; level < 8; ++level)
                if ((clocks.read(kRcgS5 + 0x1c + 4 * level) & kXoDivMask) == 1) return true;
            return false;
        }
        if ((cfg & kXoDivMask) == 1) return true;
        if (clocks.read(kRcgS5) & 1) return false;
        oldRcg = cfg;
        rcgChanged = true;
        clocks.write(kRcgS5 + 4, (cfg & ~kXoDivMask) | 1);
        clocks.write(kRcgS5, clocks.read(kRcgS5) | 1);
        for (unsigned i = 0; i < 1000; ++i) {
            if (!(clocks.read(kRcgS5) & 1)) return (clocks.read(kRcgS5 + 4) & kXoDivMask) == 1;
            IODelay(1);
        }
        return false;
    }

    void restoreClock()
    {
        if (rcgChanged && !(clocks.read(kRcgS5) & 1)) {
            clocks.write(kRcgS5 + 4, oldRcg);
            clocks.write(kRcgS5, clocks.read(kRcgS5) | 1);
        }
    }

    bool configurePins()
    {
        // function "qup5" = slot 1 (0x04), drive 2 mA (0), no pull.
        oldPins[0] = pins.read(0);
        oldPins[1] = pins.read(0x1000);
        pins.write(0, (oldPins[0] & ~0x3ffu) | 0x04);
        pins.write(0x1000, (oldPins[1] & ~0x3ffu) | 0x04);
        pinsChanged = true;
        IOLog("OPD2101 bl: gpio12 %08x -> %08x, gpio13 %08x -> %08x\n", oldPins[0], pins.read(0),
              oldPins[1], pins.read(0x1000));
        return true;
    }

    void restorePins()
    {
        if (!pinsChanged) return;
        pins.write(0, oldPins[0]);
        pins.write(0x1000, oldPins[1]);
    }

    bool prepareI2c()
    {
        GeniIo io = {ioRead, ioWrite, &se};
        uint32_t config = 0;
        // What the boot loader left behind (log once).
        store(gSclCounters, se.read(0x278));
        if (geni_i2c_prepare(&i2c, &io, kAddr, &config) == 0) {
            store(gClockCfg, config & 0xffffffu);
            i2cReady = true;
            return true;
        }
        IOLog("OPD2101 bl: geni i2c prepare failed rev=%08x if_dis=%08x clkcfg=%08x scl=%08x\n",
              se.read(0x68), se.read(0x64), se.read(0x48), se.read(0x278));
        // Fall back to the standard 400 kHz @ 19.2 MHz table (fast mode):
        // clk_div=2, high=5, low=11, cycle=22.
        se.write(0x7c, 0);                                   // SE_GENI_CLK_SEL
        se.write(0x48, (2u << 4) | 1u);                      // SER_M_CLK_CFG (clk_div=2, enable)
        se.write(0x278, (5u << 20) | (11u << 10) | 22u);     // SE_I2C_SCL_COUNTERS
        if (geni_i2c_prepare(&i2c, &io, kAddr, &config) != 0) {
            IOLog("OPD2101 bl: geni i2c still unusable\n");
            return false;
        }
        i2cReady = true;
        return true;
    }

    bool waitDone(unsigned budgetUs)
    {
        for (unsigned spent = 0; spent <= budgetUs; spent += 5) {
            const int ev = geni_i2c_poll(&i2c);
            if (ev == GeniDone) return true;
            if (ev == GeniFailed) return false;
            IODelay(5);
        }
        return geni_i2c_timeout(&i2c) == GeniDone;
    }

    bool read8(uint8_t reg, uint8_t &out)
    {
        if (!i2cReady || geni_i2c_start_read(&i2c, reg) != 0) { increment(gErrors); return false; }
        if (!waitDone(20000)) { increment(gErrors); store(gLastError, i2c.error); return false; }
        out = i2c.data;
        increment(gReads);
        return true;
    }

    bool write8(uint8_t reg, uint8_t value)
    {
        if (!i2cReady || geni_i2c_start_write(&i2c, reg, value) != 0) { increment(gErrors); return false; }
        if (!waitDone(20000)) { increment(gErrors); store(gLastError, i2c.error); return false; }
        increment(gWrites);
        return true;
    }

    bool setLevel(unsigned level)
    {
        if (level > kMaxLevel) level = kMaxLevel;
        uint8_t en = static_cast<uint8_t>(gBlEn);
        if (level) en |= kBlEnBit; else en &= static_cast<uint8_t>(~kBlEnBit);
        if (en != static_cast<uint8_t>(gBlEn)) {
            if (!write8(kRegBlEn, en)) return false;
            store(gBlEn, en);
        }
        if (!write8(kRegBrtLsb, static_cast<uint8_t>(level & 7u))) return false;
        if (!write8(kRegBrtMsb, static_cast<uint8_t>((level >> 3) & 0xffu))) return false;
        store(gLevel, level);
        return true;
    }
};

Controller *gController = nullptr;

bool applyLevel(unsigned level)
{
    Controller *c = gController;
    if (!c || !c->i2cReady) return false;
    return c->setLevel(level);
}

uint32_t clampLevel(int32_t value)
{
    if (value < 0) return 0u;
    if (static_cast<uint32_t>(value) > kMaxLevel) return kMaxLevel;
    return static_cast<uint32_t>(value);
}

} // namespace

class Opd2101Backlight : public IOService {
    OSDeclareDefaultStructors(Opd2101Backlight)

    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *initTimer = nullptr;
    IOTimerEventSource *fadeTimer = nullptr;
    IOTimerEventSource *requestTimer = nullptr;
    uint32_t level = kDefaultLevel;
    uint32_t from = kDefaultLevel;
    uint32_t to = kDefaultLevel;
    uint64_t fadeStart = 0;
    uint64_t fadePeriod = 0;
    bool hasPendingGoal = false;
    uint32_t pendingGoal = kDefaultLevel;
    uint32_t pendingMs = 0u;
    bool pendingForce = false;

    static inline const OSMetaClass *gAppleClass = nullptr;
    static const OSMetaClass *appleMetaClass(const OSMetaClassBase *) { return gAppleClass; }

    static uint64_t now() { return mach_absolute_time(); }

    void publishLevel(uint32_t value)
    {
        // iPadOS 17.7.11 CoreBrightness reads IODisplayParameters.brightness {min, max, value}
        // and sends {brightness, FadePeriod (16.16 s)} via setProperties. Do NOT publish
        // BrightnessMilliNits / backlight-marketing-table on iPadOS 17.
        OSDictionary *brightness = OSDictionary::withCapacity(3);
        OSDictionary *parameters = OSDictionary::withCapacity(1);
        OSNumber *min = OSNumber::withNumber(0ULL, 32);
        OSNumber *max = OSNumber::withNumber(static_cast<unsigned long long>(kMaxLevel), 32);
        OSNumber *current = OSNumber::withNumber(value, 32);
        if (brightness && parameters && min && max && current) {
            brightness->setObject("min", min);
            brightness->setObject("max", max);
            brightness->setObject("value", current);
            parameters->setObject("brightness", brightness);
            setProperty("IODisplayParameters", parameters);
        }
        OSSafeReleaseNULL(min);
        OSSafeReleaseNULL(max);
        OSSafeReleaseNULL(current);
        OSSafeReleaseNULL(brightness);
        OSSafeReleaseNULL(parameters);
    }

    // Impersonate AppleARMBacklight (slot 7 getMetaClass on arm64 iPadOS 17.7.11)
    // so CoreBrightness's CBDisplayContaineriOS recognizes the built-in display
    // backlight. Opd2101Backlight adds no new virtual methods, so copying 176
    // slots covers the full IOService vtable safely.
    bool impersonate()
    {
        enum { kSlots = 176, kGetMetaClass = 7 };
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");
        gAppleClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
        OSSafeReleaseNULL(name);
        if (!gAppleClass) return false;
        uintptr_t *copy = static_cast<uintptr_t *>(IOMalloc(kSlots * sizeof(uintptr_t)));
        if (!copy) return false;
        memcpy(copy, *reinterpret_cast<uintptr_t **>(this), kSlots * sizeof(uintptr_t));
        copy[kGetMetaClass] = reinterpret_cast<uintptr_t>(&appleMetaClass);
        __asm__ volatile("dmb ish" ::: "memory");
        *reinterpret_cast<uintptr_t **>(this) = copy;
        return true;
    }

    static void fadeStep(OSObject *owner, IOTimerEventSource *sender)
    {
        Opd2101Backlight *self = static_cast<Opd2101Backlight *>(owner);
        if (!self) return;
        const uint64_t elapsed = now() - self->fadeStart;
        uint32_t next = self->to;
        if (elapsed < self->fadePeriod && self->fadePeriod != 0ULL) {
            const int64_t delta = static_cast<int64_t>(self->to) - static_cast<int64_t>(self->from);
            next = static_cast<uint32_t>(
                static_cast<int64_t>(self->from) +
                (delta * static_cast<int64_t>(elapsed)) / static_cast<int64_t>(self->fadePeriod));
        }
        if (next != self->level || next == self->to) {
            applyLevel(next);
            self->level = next;
        }
        if (next != self->to) {
            sender->setTimeoutMS(kStepMs);
        }
    }

    void beginFade(uint32_t goal, uint32_t milliseconds, bool forceWrite)
    {
        if (load(gStage) < 7) {
            hasPendingGoal = true;
            pendingGoal = goal;
            pendingMs = milliseconds;
            pendingForce = forceWrite;
            return;
        }
        fadeTimer->cancelTimeout();
        from = level;
        to = goal;
        fadeStart = now();
        nanoseconds_to_absolutetime(static_cast<uint64_t>(milliseconds) * NSEC_PER_MSEC, &fadePeriod);
        if (milliseconds == 0u && forceWrite) {
            applyLevel(goal);
            level = goal;
            return;
        }
        fadeStep(this, fadeTimer);
    }

    static void requestFired(OSObject *owner, IOTimerEventSource *)
    {
        Opd2101Backlight *self = static_cast<Opd2101Backlight *>(owner);
        if (!self) return;
        const uint64_t req = __atomic_exchange_n(&gRequest, 0ULL, __ATOMIC_ACQUIRE);
        if (req >> 63) {
            const bool force = ((req >> 62) & 1ULL) != 0ULL;
            const uint32_t goal = static_cast<uint32_t>((req >> 16) & 0xFFFFu);
            const uint32_t ms = static_cast<uint32_t>(req & 0xFFFFu);
            self->beginFade(goal, ms, force);
        }
    }

    static void initFired(OSObject *owner, IOTimerEventSource *)
    {
        Opd2101Backlight *self = static_cast<Opd2101Backlight *>(owner);
        if (!self) return;

        static Controller c;
        gController = &c;

        if (!c.se.map(kSeBase, kSeSize) || !c.vote.map(kGccVoteBase, 0x1000) ||
            !c.clocks.map(kGccClockBase, 0x1000) || !c.pins.map(kPin12Base, 0x2000)) {
            store(gStage, 1); // mapping failed
            IOLog("OPD2101 bl: mmio map failed\n");
            return;
        }
        store(gStage, 2);
        if (!c.enableClocks()) IOLog("OPD2101 bl: clock votes not ready votes=%08x\n", load(gClockVotes));
        if (!c.configureClock()) IOLog("OPD2101 bl: rcg not at XO/1\n");
        store(gStage, 3);
        c.configurePins();
        store(gStage, 4);
        if (!c.prepareI2c()) {
            c.restorePins();
            c.restoreClock();
            return;
        }
        store(gStage, 5);

        uint8_t id = 0, cfg1 = 0, cfg2 = 0, lsb = 0, msb = 0, en = 0;
        const bool ok = c.read8(kRegDeviceId, id) && c.read8(0x02, cfg1) && c.read8(0x03, cfg2) &&
                        c.read8(kRegBrtLsb, lsb) && c.read8(kRegBrtMsb, msb) && c.read8(kRegBlEn, en);
        const unsigned hwLevel = (unsigned(msb) << 3) | (lsb & 7u);
        IOLog("OPD2101 bl: id=%02x cfg1=%02x cfg2=%02x brt=%u en=%02x ok=%d\n",
              id, cfg1, cfg2, hwLevel, en, ok ? 1 : 0);
        store(gRegDeviceId, id);
        store(gRegCfg1, cfg1);
        store(gRegCfg2, cfg2);
        if (!ok) {
            c.restorePins();
            c.restoreClock();
            return;
        }
        store(gBlEn, en);
        store(gLevel, hwLevel);
        store(gStage, 6);

        if (!self->hasPendingGoal) {
            self->level = self->from = self->to = hwLevel;
            if (c.setLevel(hwLevel)) store(gStage, 7);
            self->publishLevel(hwLevel);
        } else {
            self->level = hwLevel;
            store(gStage, 7);
            const uint32_t pGoal = self->pendingGoal;
            const uint32_t pMs = self->pendingMs;
            const bool pForce = self->pendingForce;
            self->hasPendingGoal = false;
            self->beginFade(pGoal, pMs, pForce);
        }
    }

public:
    bool startBacklight()
    {
        loop = IOWorkLoop::workLoop();
        initTimer = IOTimerEventSource::timerEventSource(this, &Opd2101Backlight::initFired);
        fadeTimer = IOTimerEventSource::timerEventSource(this, &Opd2101Backlight::fadeStep);
        requestTimer = IOTimerEventSource::timerEventSource(this, &Opd2101Backlight::requestFired);
        if (!loop || !initTimer || !fadeTimer || !requestTimer) return false;
        if (loop->addEventSource(initTimer) || loop->addEventSource(fadeTimer) ||
            loop->addEventSource(requestTimer)) {
            return false;
        }

        __atomic_store_n(&gRequestTimer, requestTimer, __ATOMIC_RELEASE);

        uint32_t control = 1u;
        PE_parse_boot_argn("backlight-control", &control, sizeof(control));
        const bool impersonated = (control == 1u) && impersonate();
        if (impersonated) {
            setProperty("NativeSandboxGrantProcess", "backboardd");
            setProperty("backlight-control", true);
        }
        store(gImpersonated, impersonated ? 1u : 0u);

        publishLevel(level);
        registerService();
        initTimer->setTimeoutMS(300);
        return true;
    }

    IOReturn setProperties(OSObject *properties) override
    {
        OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
        if (!dict) return kIOReturnBadArgument;

        const uint32_t seq = __atomic_fetch_add(&gBlTraceCount, 1u, __ATOMIC_RELAXED);
        if (seq < 16u) {
            uint64_t ns = 0;
            absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
            char *line = gBlTrace[seq];
            size_t pos = 0;
            int n = snprintf(line, sizeof(gBlTrace[seq]), "t=%llums",
                             static_cast<unsigned long long>(ns / 1000000ULL));
            if (n > 0) pos = static_cast<size_t>(n);
            OSCollectionIterator *it = OSCollectionIterator::withCollection(dict);
            if (it) {
                while (const OSSymbol *k = OSDynamicCast(OSSymbol, it->getNextObject())) {
                    const OSObject *v = dict->getObject(k);
                    if (const OSNumber *num = OSDynamicCast(OSNumber, v)) {
                        n = snprintf(line + pos, sizeof(gBlTrace[seq]) - pos, " %s=%llu(0x%llx)",
                                     k->getCStringNoCopy(),
                                     static_cast<unsigned long long>(num->unsigned64BitValue()),
                                     static_cast<unsigned long long>(num->unsigned64BitValue()));
                    } else if (const OSBoolean *b = OSDynamicCast(OSBoolean, v)) {
                        n = snprintf(line + pos, sizeof(gBlTrace[seq]) - pos, " %s=%s",
                                     k->getCStringNoCopy(), b->isTrue() ? "true" : "false");
                    } else {
                        n = snprintf(line + pos, sizeof(gBlTrace[seq]) - pos, " %s=<%s>",
                                     k->getCStringNoCopy(),
                                     v && v->getMetaClass() ? v->getMetaClass()->getClassName() : "?");
                    }
                    if (n > 0) pos = (pos + static_cast<size_t>(n) < sizeof(gBlTrace[seq]))
                                         ? (pos + static_cast<size_t>(n))
                                         : (sizeof(gBlTrace[seq]) - 1u);
                }
                it->release();
            }
            IOLog("[OPD2101 bl] prop#%u %s\n", seq, line);
        }

        // Ignore brightness-nits sidecar writes; only honor level-mode {brightness, FadePeriod}.
        uint32_t goal = 0u;
        uint64_t milliseconds = 0ULL;
        if (OSNumber *brightness = OSDynamicCast(OSNumber, dict->getObject("brightness"))) {
            OSNumber *fadePeriodProp = OSDynamicCast(OSNumber, dict->getObject("FadePeriod"));
            goal = clampLevel(static_cast<int32_t>(brightness->unsigned32BitValue()));
            milliseconds = fadePeriodProp
                ? ((static_cast<uint64_t>(fadePeriodProp->unsigned32BitValue()) * 1000ULL) >> 16)
                : 0ULL;
            if (milliseconds > kMaxFadeMs) milliseconds = kMaxFadeMs;
        } else {
            return kIOReturnSuccess;
        }

        increment(gPropReqs);
        store(gGoal, goal);
        store(gFadeMs, static_cast<unsigned>(milliseconds));

        // Non-blocking handoff to work loop (never runAction here to avoid backboardd deadlock).
        __atomic_store_n(&gRequest,
                         (1ULL << 63) | (static_cast<uint64_t>(goal) << 16) | milliseconds,
                         __ATOMIC_RELEASE);
        requestTimer->setTimeoutUS(1);
        publishLevel(goal);
        return kIOReturnSuccess;
    }
};

OSDefineMetaClassAndStructors(Opd2101Backlight, IOService)

extern "C" void opd2101_backlight_start()
{
    unsigned enabled = 1;
    if (PE_parse_boot_argn("opd2101-backlight", &enabled, sizeof(enabled)) && enabled == 0) return;
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_RELAXED)) return;

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        IOLog("OPD2101 bl: preModLoad failed\n");
        return;
    }
    opd2101_backlight_static_init();
    const OSReturn metaRc = OSMetaClass::postModLoad(handle);
    if (metaRc != kOSReturnSuccess) {
        IOLog("OPD2101 bl: postModLoad failed rc=%d\n", static_cast<int>(metaRc));
        return;
    }

    Opd2101Backlight *bl = OSTypeAlloc(Opd2101Backlight);
    if (!bl || !bl->init() || !bl->attach(IOService::getPlatform()) || !bl->startBacklight()) {
        if (bl) bl->release();
        IOLog("OPD2101 bl: service start failed\n");
        return;
    }
    bl->release();
    IOLog("OPD2101 bl: published imp=%u\n", load(gImpersonated));
}

// --- Diagnostics consumed by the USB console (package/usb) -------------------
extern "C" void j716f_backlight_snapshot(char *out, size_t cap)
{
    if (!out || !cap) return;
    int n = snprintf(out, cap,
             "[usb] BACKLIGHT: stage=%u imp=%u level=%u(en=%02x) goal=%u fade=%ums req=%u ovr=%u "
             "id=%02x cfg1=%02x cfg2=%02x reads=%u writes=%u errors=%u last=%u "
             "votes=%08x clkcfg=%08x scl=%08x\r\n",
             load(gStage), load(gImpersonated), load(gLevel), load(gBlEn),
             load(gGoal), load(gFadeMs), load(gPropReqs), load(gOverrides),
             load(gRegDeviceId), load(gRegCfg1), load(gRegCfg2),
             load(gReads), load(gWrites), load(gErrors), load(gLastError),
             load(gClockVotes), load(gClockCfg), load(gSclCounters));
    size_t pos = (n > 0 && static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : 0;
    const uint32_t total = __atomic_load_n(&gBlTraceCount, __ATOMIC_ACQUIRE);
    const uint32_t shown = total < 16u ? total : 16u;
    for (uint32_t i = 0; i < shown && pos + 4u < cap; ++i) {
        n = snprintf(out + pos, cap - pos, "[usb] BL_PROP[%u]: %s\r\n", i, gBlTrace[i]);
        if (n > 0) pos = (pos + static_cast<size_t>(n) < cap) ? (pos + static_cast<size_t>(n)) : (cap - 1u);
    }
}

extern "C" int j716f_backlight_set_override(uint32_t level, int lpm_override)
{
    (void)lpm_override;
    const uint32_t clamped = level > kMaxLevel ? kMaxLevel : level;
    store(gGoal, clamped);
    store(gFadeMs, 0u);
    increment(gOverrides);
    __atomic_store_n(&gRequest,
                     (1ULL << 63) | (1ULL << 62) | (static_cast<uint64_t>(clamped) << 16),
                     __ATOMIC_RELEASE);
    IOTimerEventSource *timer = __atomic_load_n(&gRequestTimer, __ATOMIC_ACQUIRE);
    if (!timer) return -1;
    timer->setTimeoutUS(1);
    return 0;
}

extern "C" void opd2101_backlight_on_sleep(void)
{
    const unsigned cur = load(gLevel);
    if (cur > 0u) {
        store(gPreSleepLevel, cur);
        (void)j716f_backlight_set_override(0u, 0);
    }
}

extern "C" void opd2101_backlight_on_wake(void)
{
    const unsigned prev = load(gPreSleepLevel);
    if (prev > 0u && load(gLevel) == 0u) {
        (void)j716f_backlight_set_override(prev, 0);
        store(gPreSleepLevel, 0u);
    }
}
