// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2101 (OPPO Pad 1) audio: 4x NXP TFA98xx (TFA9874) smart amps on
// QUPv3_0 SE4 (i2c@990000, "i2c2") at 0x34/0x35/0x36/0x37.
//
// Stock DT facts (dtb_36.dts:17358-17412, 10809-10822):
//   - i2c@990000: qupv3_se4_i2c, pins gpio8 SDA / gpio9 SCL (north tile),
//     function "qup4" = slot 1 (0x04: drive 2 mA, no pull), no interrupt.
//   - reset-gpio per amp: 26 (0x35), 24 (0x34), 61 (0x37), 131 (0x36),
//     all on the south TLMM tile, active high in the DT flags.
//   - vdd = PM8150 S4 1.8 V (left on by the boot loader; not touched here).
//   - TFA98xx I2C: 8-bit register address, 16-bit big-endian value.
//
// This file is Phase A: bring the SE clock up, pulse the reset lines and read
// the revision register 0x03 (twice: the first read only clocks the chip out of
// its initial state, mainline tfa989x does the same).  No DSP/firmware, no
// playback yet.
#include "GeniI2c.h"
#include "Opd2101Tfa9874Cnt.h"

#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/clock.h>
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

// QUPv3_0 SE4 (i2c@990000); GCC wrap0 s4: vote 0x52008 bit 14, halt 0x174cc,
// RCG 0x174d0 (page 0x117000 -> offsets 0x4cc / 0x4d0); m_ahb/s_ahb: bits 6/7,
// halts 0x17004 / 0x17008 (offsets 0x004 / 0x008).
constexpr unsigned kSeBase = 0x990000, kSeSize = 0x4000;
constexpr unsigned kGccVoteBase = 0x152000, kGccVote = 0x008;
constexpr uint32_t kVoteS4 = 1u << 14, kVoteMAhb = 1u << 6, kVoteSAhb = 1u << 7;
constexpr uint32_t kVoteBits = kVoteS4 | kVoteMAhb | kVoteSAhb;
constexpr unsigned kGccClockBase = 0x117000;
constexpr unsigned kHaltMAhb = 0x004, kHaltSAhb = 0x008, kHaltS4 = 0x4cc, kRcgS4 = 0x4d0;
constexpr unsigned kPinBase = 0xf908000; // gpio8 at +0, gpio9 at +0x1000 (north tile)
constexpr unsigned kSouthTlmmBase = 0xf500000;

constexpr uint8_t kAmpAddrs[4] = {0x34, 0x35, 0x36, 0x37};
/* From stock DT (dtb_36.dts 17374-17412): tfa98xx@34 -> gpio 0x18 = 24,
 * @35 -> 0x1a = 26, @36 -> 0x83 = 131, @37 -> 0x3d = 61 (flags 0 = active high).
 * v60 and earlier had 0x36/0x37 SWAPPED (61, 131) -- fixed here. */
constexpr unsigned kResetPins[4] = {24, 26, 131, 61};
constexpr uint8_t kRegRevision = 0x03;

unsigned gStage, gAmpFound[4], gAmpRev[4], gAmpFirst[4], gAmpSecond[4];
unsigned gAmpSt0[4], gAmpSt1[4], gAmp47[4], gAmp40[4], gAmpInit[4];
unsigned gErrors, gStarted;
unsigned gClockVotes, gClockCfg;

uint32_t gAudioIoRead(void *ctx, uint32_t reg) { return ioRead(ctx, reg); }

void store(unsigned &v, unsigned x) { __atomic_store_n(&v, x, __ATOMIC_RELAXED); }
unsigned load(const unsigned &v) { return __atomic_load_n(&v, __ATOMIC_RELAXED); }
void increment(unsigned &v) { __atomic_add_fetch(&v, 1, __ATOMIC_RELAXED); }

/* ms since boot for the TFA diagnostic timestamps (same API as nowMs() in J716fAdspProbe.cpp). */
uint64_t tfaNowMs()
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

inline bool clocksReady(uint32_t votes, uint32_t master, uint32_t slave, uint32_t engine)
{
    constexpr uint32_t off = 1u << 31;
    constexpr uint32_t slaveHardwareGate = 1u << 1;
    return (votes & kVoteBits) == kVoteBits && !((master | engine) & off) &&
           (!(slave & off) || (slave & slaveHardwareGate));
}

constexpr uint32_t kXoDivMask = 0x371f;

struct AudioState {
    Mmio se, vote, clocks, pins;
    Mmio reset[4];
    GeniI2c i2c{};
    bool ioReady = false;
    bool clocksUp = false;
    bool pinsOk = false;
    bool rcgChanged = false;
    uint32_t oldRcg = 0;
    uint32_t oldPins[2]{};
    bool i2cReady = false;
    uint8_t i2cAddr = 0;
} gA;

bool waitDone(GeniI2c &i2c, unsigned budgetUs)
{
    for (unsigned spent = 0; spent <= budgetUs; spent += 5) {
        const int ev = geni_i2c_poll(&i2c);
        if (ev == GeniDone) return true;
        if (ev == GeniFailed) return false;
        IODelay(5);
    }
    return geni_i2c_timeout(&i2c) == GeniDone;
}

unsigned gPrepLogged;

bool ampSelect(uint8_t addr)
{
    if (gA.i2cReady && gA.i2cAddr == addr) return true;
    GeniIo io = {gAudioIoRead, ioWrite, &gA.se};
    if (geni_i2c_prepare(&gA.i2c, &io, addr, nullptr) == 0) {
        gA.i2cAddr = addr;
        gA.i2cReady = true;
        return true;
    }
    if (gPrepLogged < 4) {
        ++gPrepLogged;
        IOLog("OPD2101 audio: prepare 0x%02x failed rev=%08x ifdis=%08x clkcfg=%08x scl=%08x st=%08x\n", addr,
              gA.se.read(0x68), gA.se.read(0x64), gA.se.read(0x48), gA.se.read(0x278), gA.se.read(0x40));
    }
    // Fall back to the standard 400 kHz @ 19.2 MHz GENI I2C configuration and retry.
    gA.se.write(0x7c, 0);
    gA.se.write(0x48, (2u << 4) | 1u);
    gA.se.write(0x278, (5u << 20) | (11u << 10) | 22u);
    if (geni_i2c_prepare(&gA.i2c, &io, addr, nullptr) == 0) {
        gA.i2cAddr = addr;
        gA.i2cReady = true;
        return true;
    }
    return false;
}

bool ampWrite16(uint8_t addr, uint8_t reg, uint16_t value)
{
    if (!ampSelect(addr)) return false;
    const uint8_t bytes[3] = {reg, static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)};
    if (geni_i2c_start_write_bytes(&gA.i2c, bytes, 3) != 0) { increment(gErrors); return false; }
    if (!waitDone(gA.i2c, 20000)) { increment(gErrors); return false; }
    return true;
}

bool ampRead16(uint8_t addr, uint8_t reg, uint16_t &value)
{
    if (!ampSelect(addr)) return false;
    const uint8_t cmd[1] = {reg};
    if (geni_i2c_start_read_bytes(&gA.i2c, cmd, 1, 2) != 0) { increment(gErrors); return false; }
    if (!waitDone(gA.i2c, 20000)) { increment(gErrors); return false; }
    // FIFO word: first byte on the wire in bits 7:0 (big-endian value).
    value = static_cast<uint16_t>(((gA.i2c.rx & 0xffu) << 8) | ((gA.i2c.rx >> 8) & 0xffu));
    return true;
}

bool ampRawWrite(uint8_t addr, const uint8_t *bytes, unsigned n)
{
    if (!ampSelect(addr)) return false;
    if (geni_i2c_start_write_bytes(&gA.i2c, bytes, n) != 0) { increment(gErrors); return false; }
    if (!waitDone(gA.i2c, 20000)) { increment(gErrors); return false; }
    return true;
}

// TFA9874 (N1C) DSP memory access, mirroring vendor tfa98xx_dsp_write_mem_word():
//   CF_CONTROLS (0x90) bits 1..2 DMEM = memtype (1 = XMEM, 3 = IOMEM)
//   MADD (0x91, 16-bit) = memory address
//   CF_MEM (0x92) + 3 bytes (big-endian 24-bit value)
bool ampWriteDspMem(uint8_t addr, uint16_t memAddr, uint32_t value, uint8_t dmem)
{
    uint16_t ctrl = 0;
    if (!ampRead16(addr, 0x90, ctrl)) return false;
    ctrl = static_cast<uint16_t>((ctrl & ~0x0006u) | ((dmem & 3u) << 1));
    if (!ampWrite16(addr, 0x90, ctrl)) return false;
    if (!ampWrite16(addr, 0x91, memAddr)) return false;
    const uint8_t bytes[4] = {0x92u, static_cast<uint8_t>(value >> 16),
                              static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)};
    return ampRawWrite(addr, bytes, 4);
}

// vendor tfaRunColdboot(tfa, 1): keep writing CF_CONTROL = 0x8100 (IOMEM) = 1 until ACS is set.
bool ampColdboot(uint8_t addr)
{
    for (int tries = 0; tries < 10; ++tries) {
        uint16_t reg10 = 0;
        if (!ampRead16(addr, 0x10, reg10)) return false;
        if ((reg10 >> 9) & 1u) return true;          // ACS (0x1090) == 1
        if (!ampWriteDspMem(addr, 0x8100, 1, 3)) return false;
    }
    return false;
}

void resetPulse(unsigned idx)
{
    Mmio &m = gA.reset[idx];
    const unsigned pin = kResetPins[idx];
    unsigned off = 0; // mapped per-pin page (0xf500000 + pin*0x1000)
    (void)off;
    // GPIO: function 0 (gpio), output enable bit 9; IN_OUT bit 0 is the level.
    uint32_t cfg = m.read(0) & ~0x3ffu;
    cfg |= 1u << 9;
    m.write(0, cfg);
    m.write(4, 1);           // assert (DT: active high)
    IOSleep(3);
    m.write(4, 0);           // release
    IOSleep(8);
    IOLog("OPD2101 audio: reset gpio%u pulsed (cfg=%08x)\n", pin, m.read(0));
}

bool audioPrepareIo()
{
    if (gA.ioReady) return true;
    if (!gA.se.map(kSeBase, kSeSize) || !gA.vote.map(kGccVoteBase, 0x1000) ||
        !gA.clocks.map(kGccClockBase, 0x1000) || !gA.pins.map(kPinBase, 0x2000)) {
        IOLog("OPD2101 audio: mmio map failed\n");
        return false;
    }
    for (unsigned i = 0; i < 4; ++i) {
        if (!gA.reset[i].map(kSouthTlmmBase + uint64_t(kResetPins[i]) * 0x1000u, 0x1000)) {
            IOLog("OPD2101 audio: reset gpio%u map failed\n", kResetPins[i]);
            return false;
        }
    }
    gA.ioReady = true;
    return true;
}

bool audioClockUp()
{
    gA.vote.write(kGccVote, gA.vote.read(kGccVote) | kVoteBits);
    uint32_t votes = 0, master = 0, slave = 0, engine = 0;
    bool ready = false;
    for (unsigned i = 0;; ++i) {
        votes = gA.vote.read(kGccVote);
        master = gA.clocks.read(kHaltMAhb);
        slave = gA.clocks.read(kHaltSAhb);
        engine = gA.clocks.read(kHaltS4);
        ready = clocksReady(votes, master, slave, engine);
        if (ready || i == 999) break;
        IODelay(1);
    }
    store(gClockVotes, votes);
    if (!ready) IOLog("OPD2101 audio: s4 clock not ready votes=%08x m=%08x s=%08x e=%08x\n", votes, master, slave, engine);
    gA.clocksUp = ready;
    // RCG on XO / 1, same dance as the touch / backlight drivers.
    const uint32_t cfg = gA.clocks.read(kRcgS4 + 4);
    store(gClockCfg, cfg);
    if ((cfg & kXoDivMask) != 1) {
        const uint32_t dfs = gA.clocks.read(kRcgS4 + 0x14);
        bool ok = false;
        if (dfs & 1) {
            for (unsigned l = 0; l < 8; ++l)
                if ((gA.clocks.read(kRcgS4 + 0x1c + 4 * l) & kXoDivMask) == 1) { ok = true; break; }
        } else if (!(gA.clocks.read(kRcgS4) & 1)) {
            gA.oldRcg = cfg;
            gA.rcgChanged = true;
            gA.clocks.write(kRcgS4 + 4, (cfg & ~kXoDivMask) | 1);
            gA.clocks.write(kRcgS4, gA.clocks.read(kRcgS4) | 1);
            for (unsigned i = 0; i < 1000 && !ok; ++i) {
                if (!(gA.clocks.read(kRcgS4) & 1)) ok = (gA.clocks.read(kRcgS4 + 4) & kXoDivMask) == 1;
                else IODelay(1);
            }
        } else {
            ok = true;
        }
        if (!ok) IOLog("OPD2101 audio: rcg s4 not on XO/1 (cfg=%08x)\n", cfg);
    }
    // gpio8 / gpio9 -> qup4 (slot 1) 2 mA.
    gA.oldPins[0] = gA.pins.read(0);
    gA.oldPins[1] = gA.pins.read(0x1000);
    gA.pins.write(0, (gA.oldPins[0] & ~0x3ffu) | 0x04);
    gA.pins.write(0x1000, (gA.oldPins[1] & ~0x3ffu) | 0x04);
    gA.pinsOk = true;
    IOLog("OPD2101 audio: gpio8 %08x -> %08x, gpio9 %08x -> %08x\n", gA.oldPins[0], gA.pins.read(0),
          gA.oldPins[1], gA.pins.read(0x1000));
    return true;
}

void audioProbeAmps(bool doReset)
{
    store(gStage, 1);
    if (!audioPrepareIo()) return;
    audioClockUp();
    store(gStage, 2);
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t addr = kAmpAddrs[i];
        if (doReset) resetPulse(i);
        uint16_t first = 0, second = 0;
        gA.i2cReady = false; // re-prepare per address
        const bool ok1 = ampRead16(addr, kRegRevision, first);
        const bool ok2 = ok1 ? ampRead16(addr, kRegRevision, second) : false;
        store(gAmpFirst[i], ok1 ? first : 0xffff);
        store(gAmpSecond[i], ok2 ? second : 0xffff);
        const bool present = ok2 && second != 0 && second != 0xffff;
        store(gAmpRev[i], ok2 ? second : 0);
        store(gAmpFound[i], present ? 1 : 0);
        IOLog("OPD2101 audio: amp 0x%02x rev1=%04x rev2=%04x ok=%d present=%d\n", addr,
              ok1 ? first : 0xffff, ok2 ? second : 0xffff, ok2 ? 1 : 0, present ? 1 : 0);
        if (!present) continue;

        // Phase B, TFA9874 register map (vendor tfa98xx, rev 0x0c74):
        //   SYS_CONTROL0 (0x00) bit1 I2CR = I2C register-block reset (self-clearing)
        //   unlock: hidden_code 0x0F = 0x5A6B, key2: 0xA0 = (0xFB ^ 0x005A), re-lock 0x0F = 0
        // (0x47/0x59/0x09 belong to the TFA9890 generation and do not exist here.)
        uint16_t st0 = 0xffff, st1 = 0xffff, st2 = 0xffff, rFB = 0xffff;
        const bool resetOk = ampWrite16(addr, 0x00, 0x0002);
        const bool readOk = ampRead16(addr, 0x00, st0) && ampRead16(addr, 0x01, st1) &&
                            ampRead16(addr, 0x02, st2);
        const bool unlockOk = ampWrite16(addr, 0x0F, 0x5A6B) && ampRead16(addr, 0xFB, rFB) &&
                              ampWrite16(addr, 0xA0, static_cast<uint16_t>(rFB ^ 0x005A));
        // tfa9874_specific() register table, vendor tfa98xx v6.5.2 (case 0x0c74, V1.14),
        // written while the device is unlocked (vendor does not re-lock after it).
        static const struct { uint8_t r; uint16_t v; } kTfa9874Init[] = {
            {0x02, 0x22c8}, {0x52, 0x57dc}, {0x53, 0x003e}, {0x56, 0x0400}, {0x61, 0x0110},
            {0x6f, 0x00a5}, {0x70, 0x07f8}, {0x73, 0x0047}, {0x74, 0x5098}, {0x75, 0x8d28},
            {0x80, 0x0000}, {0x83, 0x0799}, {0x84, 0x0081},
        };
        bool tableOk = unlockOk;
        if (unlockOk) {
            for (unsigned k = 0; k < sizeof(kTfa9874Init) / sizeof(kTfa9874Init[0]); ++k) {
                if (!ampWrite16(addr, kTfa9874Init[k].r, kTfa9874Init[k].v)) tableOk = false;
            }
        }
        uint16_t t02 = 0xffff, t52 = 0xffff, t83 = 0xffff;
        const bool tableReadOk = tableOk && ampRead16(addr, 0x02, t02) && ampRead16(addr, 0x52, t52) &&
                                 ampRead16(addr, 0x83, t83);
        // Container dscBitfield lists (tfa98xx.cnt): field = (reg<<8)|(shift<<4)|(width-1),
        // applied as read-modify-write on the 16-bit register (vendor tfa_set_bf()).
        const Opd2101TfaBitfield *bf = nullptr;
        unsigned bfCount = 0;
        switch (addr) {
            case 0x34: bf = kOpd2101Tfa9874Bf_34; bfCount = 52; break;
            case 0x35: bf = kOpd2101Tfa9874Bf_35; bfCount = 52; break;
            case 0x36: bf = kOpd2101Tfa9874Bf_36; bfCount = 51; break;
            case 0x37: bf = kOpd2101Tfa9874Bf_37; bfCount = 51; break;
            default: break;
        }
        unsigned bfOk = 0;
        if (unlockOk && bf) {
            for (unsigned k = 0; k < bfCount; ++k) {
                const uint16_t f = bf[k].field, val = bf[k].value;
                const uint8_t reg = static_cast<uint8_t>(f >> 8);
                const uint8_t sh = static_cast<uint8_t>((f >> 4) & 0xF);
                const uint8_t wd = static_cast<uint8_t>((f & 0xF) + 1);
                uint16_t cur = 0;
                if (!ampRead16(addr, reg, cur)) continue;
                const uint16_t mask = static_cast<uint16_t>(((1u << wd) - 1u) << sh);
                const uint16_t nv = static_cast<uint16_t>((cur & ~mask) | ((val << sh) & mask));
                if (ampWrite16(addr, reg, nv)) ++bfOk;
            }
        }
        // power up: SYS_CONTROL0 = PWDN 0 | AMPE (bit3) | DCA (bit4) = 0x0018
        const bool powerOk = unlockOk && ampWrite16(addr, 0x00, 0x0018);
        uint16_t pw0 = 0xffff, pw1 = 0xffff;
        if (powerOk) { ampRead16(addr, 0x00, pw0); ampRead16(addr, 0x01, pw1); }
        // vendor tfa_dsp_patch(): dsp_system_stable (CLKS = 0x1170) then tfaRunColdboot(1) (ACS = 0x1090).
        uint16_t clksReg = 0, acsReg = 0;
        const bool clksOk = powerOk && ampRead16(addr, 0x11, clksReg) && ((clksReg >> 7) & 1u);
        const bool coldOk = powerOk && ampColdboot(addr);
        if (coldOk) ampRead16(addr, 0x10, acsReg);
        const bool lockOk = ampWrite16(addr, 0x0F, 0x0000);
        store(gAmpSt0[i], st0);
        store(gAmpSt1[i], st1);
        store(gAmp47[i], st2);
        store(gAmp40[i], rFB);
        unsigned flags = 0;
        if (resetOk) flags |= 1u;
        if (readOk) flags |= 2u;
        if (unlockOk) flags |= 4u;
        if (lockOk) flags |= 8u;
        if (readOk && st0 == 0x0001) flags |= 16u;   // 0x00 reads the POR value after reset
        if (readOk && st2 == 0x25c8) flags |= 32u;   // 0x02 is the POR 0x25c8 (AUDFS=8)
        if (tableOk) flags |= 64u;                   // 0x0c74 register table written
        if (tableReadOk && t02 == 0x22c8 && t52 == 0x57dc && t83 == 0x0799) flags |= 128u; // readback matches
        if (bf && bfOk == bfCount) flags |= 256u;      // container dscBitfield list applied
        if (powerOk && pw0 != 0x0001) flags |= 512u;   // 0x00 readback no longer PWDN=1
        if (clksOk) flags |= 1024u;                    // CLKS (0x11 bit7) == 1 (DSP clock stable)
        if (coldOk && ((acsReg >> 9) & 1u)) flags |= 2048u; // ACS set by coldboot 0x8100
        store(gAmpInit[i], flags);
        IOLog("OPD2101 audio: amp 0x%02x init flags=0x%x st0=%04x st1=%04x st2=%04x fb=%04x t02=%04x t52=%04x t83=%04x bf=%u/%u pw=%04x,%04x clks=%04x acs=%04x\n",
              addr, flags, st0, st1, st2, rFB, t02, t52, t83, bfOk, bfCount, pw0, pw1, clksReg, acsReg);
    }
    store(gStage, 3);
}

void audioThread(void *, wait_result_t)
{
    IOSleep(600);
    audioProbeAmps(true);
    thread_terminate(current_thread());
}

} // namespace

extern "C" void opd2101_audio_start(void)
{
    unsigned enabled = 1;
    if (PE_parse_boot_argn("opd2101-audio", &enabled, sizeof(enabled)) && enabled == 0) return;
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_RELAXED)) return;
    thread_t thread;
    if (kernel_thread_start(audioThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else IOLog("OPD2101 audio: could not start thread\n");
}

// --- USB console hooks (audio / audio.amp) -----------------------------------

extern "C" int opd2101_tfa_amps_ready(void)
{
    return (load(gAmpFound[0]) && load(gAmpFound[1]) && load(gAmpFound[2]) && load(gAmpFound[3])) ? 1 : 0;
}

extern "C" int opd2101_audio_amp_probe_now(void)
{
    audioProbeAmps(true);
    return 0;
}

/* Live read-only TFA9874 status: 0x00 SYS_CONTROL0, 0x01 status, 0x04 PLL ref clock,
 * 0x10 flags (NOCLK sticky), 0x11 PLLS/CLKS, 0x20..22 TDM config (0x2040 = TDME "Enable interface"). */
extern "C" int opd2101_tfa_status_now(void)
{
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t addr = kAmpAddrs[i];
        uint16_t r00 = 0xffff, r01 = 0xffff, r04 = 0xffff, r10 = 0xffff, r11 = 0xffff;
        uint16_t r20 = 0xffff, r21 = 0xffff, r22 = 0xffff;
        (void)ampRead16(addr, 0x00, r00);
        (void)ampRead16(addr, 0x01, r01);
        (void)ampRead16(addr, 0x04, r04);
        (void)ampRead16(addr, 0x10, r10);
        (void)ampRead16(addr, 0x11, r11);
        (void)ampRead16(addr, 0x20, r20);
        (void)ampRead16(addr, 0x21, r21);
        (void)ampRead16(addr, 0x22, r22);
        IOLog("OPD2101 tfa[0x%02x]: r00=%04x r01=%04x r04=%04x r10=%04x r11=%04x r20=%04x r21=%04x r22=%04x tdme=%u clks=%u plls=%u\n",
              addr, r00, r01, r04, r10, r11, r20, r21, r22,
              (r20 >> 4) & 1u, (r11 >> 7) & 1u, (r11 >> 6) & 1u);
    }
    return 0;
}

/* Experiment: if TDME (reg 0x20 bit4, field 0x2040) is 0, set it and re-read the clock status. */
extern "C" int opd2101_tfa_tdme_try(void)
{
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t addr = kAmpAddrs[i];
        uint16_t r20 = 0xffff, r11 = 0xffff;
        if (!ampRead16(addr, 0x20, r20)) continue;
        if (r20 & 0x10u) {
            IOLog("OPD2101 tfa[0x%02x]: TDME already 1 (r20=%04x)\n", addr, r20);
            continue;
        }
        (void)ampWrite16(addr, 0x20, static_cast<uint16_t>(r20 | 0x10u));
        uint16_t r20b = 0xffff;
        (void)ampRead16(addr, 0x20, r20b);
        (void)ampRead16(addr, 0x11, r11);
        IOLog("OPD2101 tfa[0x%02x]: TDME 0->1 r20=%04x r11=%04x clks=%u plls=%u\n",
              addr, r20b, r11, (r11 >> 7) & 1u, (r11 >> 6) & 1u);
    }
    return 0;
}

/* Experiment: vendor TFA_STATE_INIT_CF order - MANSCONF (0x0120, reg 0x01 bit2) = 1 with PWDN=0,
 * then poll CLKS (0x1170, reg 0x11 bit7) for up to 100 ms. */
extern "C" int opd2101_tfa_mansconf_try(void)
{
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t addr = kAmpAddrs[i];
        uint16_t r01 = 0xffff, r11 = 0xffff;
        if (!ampRead16(addr, 0x01, r01)) continue;
        const bool wasSet = (r01 & 0x0004u) != 0u;
        if (!wasSet) (void)ampWrite16(addr, 0x01, static_cast<uint16_t>(r01 | 0x0004u));
        uint16_t r01b = 0xffff;
        (void)ampRead16(addr, 0x01, r01b);
        for (unsigned k = 0; k < 20u; ++k) {
            IOSleep(5);
            if (!ampRead16(addr, 0x11, r11) || (r11 & 0x0080u)) break;
        }
        IOLog("OPD2101 tfa[0x%02x]: MANSCONF was=%u r01 %04x -> %04x, r11=%04x clks=%u plls=%u\n",
              addr, wasSet ? 1u : 0u, r01, r01b, r11, (r11 >> 7) & 1u, (r11 >> 6) & 1u);
    }
    return 0;
}

/* TFA9874 DSP coldboot diagnostic (one shot, bounded).
 * Vendor sequence (tfa_dsp.c tfa_dsp_patch / tfaRunColdboot):
 *   rom check (patch header [0]=0x74 matches lsb revid; address 0xFFFF/value 0 -> skipped)
 *   -> tfa98xx_dsp_system_stable(): needs CLKS (0x1170 = reg 0x11 bit7) == 1
 *   -> tfaRunColdboot(1): mem_write(IOMEM, 0x8100, 1) until ACS (STATUS_FLAGS0 0x10 bit9) == 1, max 10.
 * Phases per amp (all logged, nothing discarded):
 *   P0 pre   : r00 power(r00) / r01 MANSCONF / r04 PLL ref / r10 flags+ACS / r11 CLKS/PLLS / r20 TDM
 *   P1 rst   : CF_CONTROLS 0x90 before, write RST=1, read back
 *   P2 kick  : CF_CONTROLS.DMEM=3(IOMEM) -> MADD=0x8100 -> CF_MEM=00 00 01   (return codes logged)
 *   P3 poll  : ACS up to 10 tries x 2 ms
 *   P4 final : RST=0, read r10/r11, verdict OK / FAIL
 * Returns: number of amps that did NOT reach ACS (0 = all 4 ok). <0 = not called. */
extern "C" int opd2101_tfa_coldboot_try(void)
{
    IOLog("OPD2101 tfaC: coldboot diag begin t=%llums: 4 amps, precond CLKS=1; patch=dummy 41B payload=0 romcheck skipped (addr=0xFFFF val=0); kick=IOMEM 0x8100 <- 1\n",
          tfaNowMs());
    int failed = 0;
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t addr = kAmpAddrs[i];
        const uint64_t t0 = tfaNowMs();
        uint16_t r00 = 0xffff, r01 = 0xffff, r04 = 0xffff, r10 = 0xffff, r11 = 0xffff, r20 = 0xffff;
        uint16_t r15 = 0xffff, r16 = 0xffff, r17 = 0xffff;
        const bool ok0 = ampRead16(addr, 0x00, r00);
        (void)ampRead16(addr, 0x01, r01);
        (void)ampRead16(addr, 0x04, r04);
        (void)ampRead16(addr, 0x10, r10);
        (void)ampRead16(addr, 0x11, r11);
        (void)ampRead16(addr, 0x20, r20);
        (void)ampRead16(addr, 0x15, r15);
        (void)ampRead16(addr, 0x16, r16);
        (void)ampRead16(addr, 0x17, r17);
        if (!ok0) {
            IOLog("OPD2101 tfaC[0x%02x] t=%llums P0 FAIL: I2C NACK/timeout (r00 read failed) i2cAddr=0x%02x errs=%u rstpin=%u\n",
                  addr, t0, gA.i2cAddr, load(gErrors), kResetPins[i]);
            ++failed;
            continue;
        }
        IOLog("OPD2101 tfaC[0x%02x] t=%llums P0 pre: r00=%04x r01=%04x r04=%04x r10=%04x r11=%04x r20=%04x bats=%04x temp=%04x vddp=%04x clks=%u plls=%u acs=%u rstpin=%u errs=%u\n",
              addr, t0, r00, r01, r04, r10, r11, r20, r15, r16, r17,
              (r11 >> 7) & 1u, (r11 >> 6) & 1u, (r10 >> 9) & 1u, kResetPins[i], load(gErrors));
        if (!((r11 >> 7) & 1u)) {
            IOLog("OPD2101 tfaC[0x%02x] t=%llums P0 FAIL: CLKS=0, precondition not met -> coldboot skipped\n",
                  addr, tfaNowMs());
            ++failed;
            continue;
        }

        /* P1: DSP reset state */
        uint16_t ctrl0 = 0xffff;
        if (!ampRead16(addr, 0x90, ctrl0)) {
            IOLog("OPD2101 tfaC[0x%02x] t=%llums P1 FAIL: read CF_CONTROLS(0x90) failed errs=%u\n",
                  addr, tfaNowMs(), load(gErrors));
            ++failed;
            continue;
        }
        const bool rstWr = ampWrite16(addr, 0x90, static_cast<uint16_t>(ctrl0 | 1u));
        uint16_t ctrl1 = 0xffff;
        (void)ampRead16(addr, 0x90, ctrl1);
        IOLog("OPD2101 tfaC[0x%02x] t=%llums P1 rst: 0x90 before=%04x (RST=%u) writeRST1=%d after=%04x (RST=%u)\n",
              addr, tfaNowMs(), ctrl0, ctrl0 & 1u, rstWr ? 1 : 0, ctrl1, ctrl1 & 1u);

        /* P2 + P3: kick IOMEM 0x8100 = 1 (CF_CONTROLS.DMEM=3, MADD=0x8100, CF_MEM=000001) + poll ACS */
        unsigned tries = 0;
        bool acs = false;
        uint16_t r10b = 0xffff;
        for (; tries < 10u; ++tries) {
            const uint16_t ctrlDmem = static_cast<uint16_t>((ctrl1 & ~0x0006u) | (3u << 1));
            const bool w90 = ampWrite16(addr, 0x90, ctrlDmem);
            const bool w91 = ampWrite16(addr, 0x91, 0x8100u);
            const uint8_t cmd[4] = {0x92u, 0x00u, 0x00u, 0x01u};
            const bool w92 = ampRawWrite(addr, cmd, 4);
            const bool rd = ampRead16(addr, 0x10, r10b);
            if (tries == 0u) {
                uint16_t rb90 = 0xffff, rb91 = 0xffff, rb92 = 0xffff, rb93 = 0xffff;
                (void)ampRead16(addr, 0x90, rb90);
                (void)ampRead16(addr, 0x91, rb91);
                (void)ampRead16(addr, 0x92, rb92);
                (void)ampRead16(addr, 0x93, rb93);
                IOLog("OPD2101 tfaC[0x%02x] t=%llums P2 kick: dmem=%04x w90=%d w91=%d w92=%d rd10=%d -> r10=%04x | rb 90=%04x 91=%04x 92=%04x 93=%04x (cf_err=%u ackcmd=%u ackrst=%u)\n",
                      addr, tfaNowMs(), ctrlDmem, w90 ? 1 : 0, w91 ? 1 : 0, w92 ? 1 : 0, rd ? 1 : 0, r10b,
                      rb90, rb91, rb92, rb93, rb93 & 0xffu, (rb93 >> 8) & 1u, (rb93 >> 9) & 1u);
            }
            if (rd && ((r10b >> 9) & 1u)) { acs = true; ++tries; break; }
            IOSleep(2);
        }
        IOLog("OPD2101 tfaC[0x%02x] t=%llums P3 poll: tries=%u acs=%u r10=%04x\n",
              addr, tfaNowMs(), tries, acs ? 1u : 0u, r10b);

        /* P4: release reset and read the final state */
        (void)ampWrite16(addr, 0x90, static_cast<uint16_t>(ctrl1 & ~1u));
        uint16_t r10c = 0xffff, r11b = 0xffff, ctrl2 = 0xffff;
        (void)ampRead16(addr, 0x90, ctrl2);
        (void)ampRead16(addr, 0x10, r10c);
        (void)ampRead16(addr, 0x11, r11b);
        IOLog("OPD2101 tfaC[0x%02x] t=%llums P4 final: 0x90=%04x r10=%04x r11=%04x clks=%u plls=%u acs=%u verdict=%s\n",
              addr, tfaNowMs(), ctrl2, r10c, r11b, (r11b >> 7) & 1u, (r11b >> 6) & 1u, (r10c >> 9) & 1u,
              acs ? "OK" : "FAIL");
        if (!acs) ++failed;
    }
    return failed;
}

/* Vendor order refined: tfa98xx_init puts the DSP in reset (CF_CONTROLS bit0 RST=1) and keeps it
 * there through the ACS coldboot; the reset is only released after the patch load. Try that:
 * RST=1 -> write IOMEM 0x8100=1 until ACS=1 -> (patch is a dummy) -> RST=0. */
extern "C" int opd2101_tfa_coldboot2_try(void)
{
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t addr = kAmpAddrs[i];
        uint16_t r11 = 0;
        if (!ampRead16(addr, 0x11, r11)) continue;
        if (!((r11 >> 7) & 1u)) {
            IOLog("OPD2101 tfa[0x%02x]: coldboot2 skipped (clks=0 r11=%04x)\n", addr, r11);
            continue;
        }
        uint16_t ctrl = 0;
        if (!ampRead16(addr, 0x90, ctrl)) continue;
        (void)ampWrite16(addr, 0x90, static_cast<uint16_t>(ctrl | 1u));       /* RST = 1 */
        uint16_t c1 = 0;
        (void)ampRead16(addr, 0x90, c1);
        bool acs = false;
        uint16_t r10 = 0;
        for (int t = 0; t < 10; ++t) {
            (void)ampWriteDspMem(addr, 0x8100, 1, 3);                          /* IOMEM 0x8100 = 1 */
            (void)ampRead16(addr, 0x10, r10);
            if ((r10 >> 9) & 1u) { acs = true; break; }
        }
        uint16_t c2 = 0;
        (void)ampRead16(addr, 0x90, c2);
        (void)ampWrite16(addr, 0x90, static_cast<uint16_t>(c2 & ~1u));        /* RST = 0 */
        uint16_t r10b = 0, r11b = 0;
        (void)ampRead16(addr, 0x10, r10b);
        (void)ampRead16(addr, 0x11, r11b);
        IOLog("OPD2101 tfa[0x%02x]: coldboot2 rst %04x->%04x acs=%u r10=%04x r11=%04x\n",
              addr, c1, c2, acs ? 1u : 0u, r10b, r11b);
    }
    return 0;
}

/* Vendor state order: INIT_CF = SBSL/SWS 0, MANSCONF 1, PWDN 0, wait CLKS; then OPERATING = SWS 1.
 * Try that explicitly: clear SWS (reg 0x11 bit13), set MANSCONF, poll CLKS, then set SWS. */
extern "C" int opd2101_tfa_operate_try(void)
{
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t addr = kAmpAddrs[i];
        uint16_t r11 = 0, r01 = 0;
        if (!ampRead16(addr, 0x11, r11)) continue;
        if (r11 & 0x2000u) {
            (void)ampWrite16(addr, 0x11, static_cast<uint16_t>(r11 & ~0x2000u));   /* SWS = 0 */
        }
        (void)ampRead16(addr, 0x01, r01);
        (void)ampWrite16(addr, 0x01, static_cast<uint16_t>(r01 | 0x0004u));         /* MANSCONF = 1 */
        uint16_t r11c = 0;
        for (unsigned k = 0; k < 20u; ++k) {
            IOSleep(5);
            (void)ampRead16(addr, 0x11, r11c);
            if (r11c & 0x0080u) break;                                              /* CLKS */
        }
        (void)ampWrite16(addr, 0x11, static_cast<uint16_t>(r11c | 0x2000u));        /* SWS = 1 */
        /* Vendor OPERATING for non-probus (= TFA9874): SBSL "Coolflux configured" = 1.
         * TFA2 family map: SBSL = 0x0050 -> reg 0x00 bit5 (0x0020); not named in the 9874 table. */
        uint16_t r00s = 0;
        if (ampRead16(addr, 0x00, r00s)) {
            (void)ampWrite16(addr, 0x00, static_cast<uint16_t>(r00s | 0x0020u));
        }
        uint16_t r11d = 0, r00d = 0, r01d = 0;
        (void)ampRead16(addr, 0x11, r11d);
        (void)ampRead16(addr, 0x00, r00d);
        (void)ampRead16(addr, 0x01, r01d);
        IOLog("OPD2101 tfa[0x%02x]: operate initcf r11=%04x -> r00=%04x r01=%04x r11=%04x (clks=%u plls=%u sws=%u)\n",
              addr, r11c, r00d, r01d, r11d, (r11d >> 7) & 1u, (r11d >> 6) & 1u, (r11d >> 13) & 1u);
    }
    return 0;
}

/* Fine-grained watch: poll reg 0x11 (CLKS/PLLS/SWS/AMPS/AREF/DCDC active) every 5 ms and log
 * only the transitions, to see the exact order in which the chip drops out. */
extern "C" int opd2101_tfa_watch(unsigned ms)
{
    /* interleaved 5 ms sampling of all four amps (not one amp after the other) with ms timestamps */
    uint16_t prev[4] = {0xffff, 0xffff, 0xffff, 0xffff};
    unsigned changes[4] = {0, 0, 0, 0};
    const uint64_t tStart = tfaNowMs();
    for (unsigned k = 0; k < ms / 5u; ++k) {
        for (unsigned i = 0; i < 4; ++i) {
            if (changes[i] > 6u) continue;
            uint16_t r11 = 0;
            if (!ampRead16(kAmpAddrs[i], 0x11, r11)) continue;
            if (k == 0) {
                prev[i] = r11;
                IOLog("OPD2101 tfaW[0x%02x t=%llums]: r11=%04x\n", kAmpAddrs[i], tfaNowMs(), r11);
            } else if (r11 != prev[i]) {
                IOLog("OPD2101 tfaW[0x%02x t=%llums +%llums]: r11 %04x -> %04x\n",
                      kAmpAddrs[i], tfaNowMs(), tfaNowMs() - tStart, prev[i], r11);
                prev[i] = r11;
                ++changes[i];
            }
        }
        IOSleep(5);
    }
    return 0;
}

/* The container puts 0x35/0x36/0x37 on TDM slots 2/3 (TDMSPKS=2 / TDMCSS=2 / TDMVSS=3) but
 * our 2-slot (64 BCK) frame only has slots 0/1. Point every amp at slot 0 (same as 0x34):
 *   reg 0x26 bits 0-3 TDMSPKS = 0, bits 12-15 TDMCSS = 0; reg 0x27 bits 0-3 TDMVSS = 1. */
extern "C" int opd2101_tfa_slotfix_try(void)
{
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t addr = kAmpAddrs[i];
        uint16_t r26 = 0, r27 = 0;
        if (!ampRead16(addr, 0x26, r26) || !ampRead16(addr, 0x27, r27)) continue;
        const uint16_t n26 = static_cast<uint16_t>(r26 & ~0xF00Fu);
        const uint16_t n27 = static_cast<uint16_t>((r27 & ~0x000Fu) | 1u);
        if (n26 != r26) (void)ampWrite16(addr, 0x26, n26);
        if (n27 != r27) (void)ampWrite16(addr, 0x27, n27);
        uint16_t b26 = 0, b27 = 0;
        (void)ampRead16(addr, 0x26, b26);
        (void)ampRead16(addr, 0x27, b27);
        IOLog("OPD2101 tfa[0x%02x]: slotfix r26 %04x->%04x r27 %04x->%04x\n", addr, r26, b26, r27, b27);
    }
    return 0;
}

/* One-shot monitor tick: return reg 0x11 of the first amp (0x34), or -1 on I2C error. */
extern "C" int opd2101_tfa_mon_tick(void)
{
    uint16_t r11 = 0;
    if (!ampRead16(kAmpAddrs[0], 0x11, r11)) return -1;
    return static_cast<int>(r11);
}

/* Vendor kernel tfa_dev_start overrides TDMNBCK for 32-bit PCM: TDMNBCK=2, TDMSLLN=31, TDMSSIZE=31.
 * The container left TDMNBCK=4; set it to 2 (field 0x20c3 -> reg 0x20 bits 12-15). */
extern "C" int opd2101_tfa_tdmfix_try(void)
{
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t addr = kAmpAddrs[i];
        uint16_t r20 = 0;
        if (!ampRead16(addr, 0x20, r20)) continue;
        const uint16_t nv = static_cast<uint16_t>((r20 & ~0xF000u) | (2u << 12));
        if (nv != r20) (void)ampWrite16(addr, 0x20, nv);
        uint16_t r20b = 0;
        (void)ampRead16(addr, 0x20, r20b);
        IOLog("OPD2101 tfa[0x%02x]: tdmfix r20 %04x -> %04x (TDMNBCK=%u)\n",
              addr, r20, r20b, (unsigned)((r20b >> 12) & 0xFu));
    }
    return 0;
}

/* Experiment: run the amplifier without the DC-DC boost (DCA=0, AMPE=1) to see whether the
 * DCDC boost is what trips the chip ~50 ms after enable. */
extern "C" int opd2101_tfa_noboost_try(void)
{
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t addr = kAmpAddrs[i];
        uint16_t r00 = 0;
        if (!ampRead16(addr, 0x00, r00)) continue;
        (void)ampWrite16(addr, 0x00, static_cast<uint16_t>((r00 & ~0x0010u) | 0x0008u));
        uint16_t r00b = 0, r11 = 0;
        (void)ampRead16(addr, 0x00, r00b);
        (void)ampRead16(addr, 0x11, r11);
        IOLog("OPD2101 tfa[0x%02x]: noboost r00 %04x -> %04x r11=%04x\n", addr, r00, r00b, r11);
    }
    return 0;
}

/* Experiment: bypass the amplifier OCP (BYPOCP = reg 0x00 bit11 = 0x0800) and see whether the
 * chip still drops to cold ~50-250 ms after being put into operation. */
extern "C" int opd2101_tfa_bypocp_try(void)
{
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t addr = kAmpAddrs[i];
        uint16_t r00 = 0;
        if (!ampRead16(addr, 0x00, r00)) continue;
        (void)ampWrite16(addr, 0x00, static_cast<uint16_t>(r00 | 0x0800u));
        uint16_t r00b = 0, r10 = 0;
        (void)ampRead16(addr, 0x00, r00b);
        (void)ampRead16(addr, 0x10, r10);
        IOLog("OPD2101 tfa[0x%02x]: BYPOCP r00 %04x -> %04x r10=%04x\n", addr, r00, r00b, r10);
    }
    return 0;
}

/* Keepalive: the TFA drops back to cold (MANSCONF=0, CLKS=0) ~50-250 ms after MANSCONF.
 * Re-arm MANSCONF (reg 0x01 bit2) whenever it reads back 0. Returns how many amps were re-armed. */
extern "C" int opd2101_tfa_keepalive_tick(void)
{
    unsigned rearm = 0;
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t addr = kAmpAddrs[i];
        uint16_t r01 = 0;
        if (!ampRead16(addr, 0x01, r01)) continue;
        if ((r01 & 0x0004u) == 0u) {
            (void)ampWrite16(addr, 0x01, static_cast<uint16_t>(r01 | 0x0004u));
            ++rearm;
        }
    }
    return static_cast<int>(rearm);
}

/* Brief trace after MANSCONF: 0x00 SYS_CONTROL0, 0x01, 0x10 flags, 0x11 PLLS/CLKS/SWS/AMPS/AREF,
 * 0x15 BATS, 0x16 TEMPS, 0x17 VDDPS (supplies / protection). */
extern "C" int opd2101_tfa_brief(const char *tag, unsigned round)
{
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t addr = kAmpAddrs[i];
        uint16_t r00 = 0xffff, r01 = 0xffff, r10 = 0xffff, r11 = 0xffff;
        uint16_t r15 = 0xffff, r16 = 0xffff, r17 = 0xffff;
        if (!ampRead16(addr, 0x00, r00)) continue;
        (void)ampRead16(addr, 0x01, r01);
        (void)ampRead16(addr, 0x10, r10);
        (void)ampRead16(addr, 0x11, r11);
        (void)ampRead16(addr, 0x15, r15);
        (void)ampRead16(addr, 0x16, r16);
        (void)ampRead16(addr, 0x17, r17);
        IOLog("OPD2101 tfaB[%s#%u 0x%02x]: r00=%04x r01=%04x r10=%04x r11=%04x bats=%04x temp=%04x vddp=%04x\n",
              tag ? tag : "?", round, addr, r00, r01, r10, r11, r15, r16, r17);
    }
    return 0;
}

extern "C" void opd2101_audio_amp_snapshot(char *out, size_t cap)
{
    if (!out || !cap) return;
    snprintf(out, cap,
             "[usb] AUDIO: stage=%u amps=%u%u%u%u rev=%04x,%04x,%04x,%04x first=%04x,%04x,%04x,%04x err=%u votes=%08x clkcfg=%08x\r\n",
             load(gStage), load(gAmpFound[0]), load(gAmpFound[1]), load(gAmpFound[2]), load(gAmpFound[3]),
             load(gAmpRev[0]), load(gAmpRev[1]), load(gAmpRev[2]), load(gAmpRev[3]),
             load(gAmpFirst[0]), load(gAmpFirst[1]), load(gAmpFirst[2]), load(gAmpFirst[3]),
             load(gErrors), load(gClockVotes), load(gClockCfg));
    snprintf(out + strlen(out), cap - strlen(out),
             "[usb] AUDIO_INIT: flags=%x,%x,%x,%x st0=%04x,%04x,%04x,%04x st1=%04x,%04x,%04x,%04x r47=%04x,%04x,%04x,%04x r40=%04x,%04x,%04x,%04x\r\n",
             load(gAmpInit[0]), load(gAmpInit[1]), load(gAmpInit[2]), load(gAmpInit[3]),
             load(gAmpSt0[0]), load(gAmpSt0[1]), load(gAmpSt0[2]), load(gAmpSt0[3]),
             load(gAmpSt1[0]), load(gAmpSt1[1]), load(gAmpSt1[2]), load(gAmpSt1[3]),
             load(gAmp47[0]), load(gAmp47[1]), load(gAmp47[2]), load(gAmp47[3]),
             load(gAmp40[0]), load(gAmp40[1]), load(gAmp40[2]), load(gAmp40[3]));
}
