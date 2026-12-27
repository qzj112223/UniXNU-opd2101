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
// Boot-arg opd2101-backlight=0 disables; absent or any other value enables.
#include "GeniI2c.h"

#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <libkern/c++/OSSharedPtr.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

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

// Centre point for the 11-bit level; the boot loader leaves the panel at some
// level we do not know until we read it back.
constexpr unsigned kDefaultLevel = 1023;

unsigned gStage, gLevel, gBlEn, gRegDeviceId, gRegCfg1, gRegCfg2;
unsigned gReads, gWrites, gErrors, gLastError;
unsigned gClockVotes, gClockCfg, gSclCounters;
unsigned gStarted;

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
constexpr unsigned kXo = 19200000;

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
        if (level > 2047u) level = 2047u;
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

void backlightThread(void *, wait_result_t)
{
    IOSleep(300);
    static Controller c;
    gController = &c;

    if (!c.se.map(kSeBase, kSeSize) || !c.vote.map(kGccVoteBase, 0x1000) ||
        !c.clocks.map(kGccClockBase, 0x1000) || !c.pins.map(kPin12Base, 0x2000)) {
        store(gStage, 1); // mapping failed
        IOLog("OPD2101 bl: mmio map failed\n");
        goto done;
    }
    store(gStage, 2);
    if (!c.enableClocks()) IOLog("OPD2101 bl: clock votes not ready votes=%08x\n", load(gClockVotes));
    if (!c.configureClock()) IOLog("OPD2101 bl: rcg not at XO/1\n");
    store(gStage, 3);
    c.configurePins();
    store(gStage, 4);
    if (!c.prepareI2c()) goto done_restore;
    store(gStage, 5);

    {
        uint8_t id = 0, cfg1 = 0, cfg2 = 0, lsb = 0, msb = 0, en = 0;
        const bool ok = c.read8(kRegDeviceId, id) && c.read8(0x02, cfg1) && c.read8(0x03, cfg2) &&
                        c.read8(kRegBrtLsb, lsb) && c.read8(kRegBrtMsb, msb) && c.read8(kRegBlEn, en);
        IOLog("OPD2101 bl: id=%02x cfg1=%02x cfg2=%02x brt=%u en=%02x ok=%d\n", id, cfg1, cfg2,
              (unsigned(msb) << 3) | (lsb & 7u), en, ok ? 1 : 0);
        store(gRegDeviceId, id);
        store(gRegCfg1, cfg1);
        store(gRegCfg2, cfg2);
        if (!ok) goto done_restore;
        store(gBlEn, en);
        store(gLevel, (unsigned(msb) << 3) | (lsb & 7u));
        store(gStage, 6);
        // Prove the write path with a no-op level (read value written back).
        if (c.setLevel(load(gLevel))) store(gStage, 7);
    }

    return;
done_restore:
    c.restorePins();
    c.restoreClock();
done:
    thread_terminate(current_thread());
}

} // namespace

extern "C" void opd2101_backlight_start()
{
    unsigned enabled = 1;
    if (PE_parse_boot_argn("opd2101-backlight", &enabled, sizeof(enabled)) && enabled == 0) return;
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_RELAXED)) return;
    thread_t thread;
    if (kernel_thread_start(backlightThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else IOLog("OPD2101 bl: could not start thread\n");
}

// --- Diagnostics consumed by the USB console (package/usb) -------------------
extern "C" void j716f_backlight_snapshot(char *out, size_t cap)
{
    if (!out || !cap) return;
    snprintf(out, cap,
             "[usb] BACKLIGHT: stage=%u level=%u(en=%02x) id=%02x cfg1=%02x cfg2=%02x reads=%u writes=%u errors=%u last=%u "
             "votes=%08x clkcfg=%08x scl=%08x\r\n",
             load(gStage), load(gLevel), load(gBlEn), load(gRegDeviceId), load(gRegCfg1), load(gRegCfg2),
             load(gReads), load(gWrites), load(gErrors), load(gLastError), load(gClockVotes), load(gClockCfg),
             load(gSclCounters));
}

extern "C" int j716f_backlight_set_override(uint32_t level, int lpm_override)
{
    (void)lpm_override;
    if (load(gStage) < 7) return -1;
    return applyLevel(level) ? 0 : -2;
}
