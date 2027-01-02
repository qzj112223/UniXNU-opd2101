// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2101 (SM8250-AC) Titan 17x CAMSS + PM8008 + CCI0/CCI1 hardware probe.
// Sensors on OPD2101:
//   Rear  HI1336 (13 MP): CCI0 M0 (GPIO101/102), CSIPHY0, MCLK0 (GPIO94), RESET0 (GPIO109)
//   Front HI846  ( 8 MP): CCI1 M0 (GPIO105/106), CSIPHY3, MCLK2 (GPIO96), RESET2 (GPIO78)
//   PMIC  PM8008 (@0x08/0x09 on QUPv3_0 SE2 i2c@988000, GPIO115/116, EN=GPIO93)
#include "GeniI2c.h"
#include "J716fQcomRpmh.h"
#include "J716fSmmuBypass.h"
#include "J716fUsbDebugCdc.h"

extern "C" bool j716f_venus_dma_arena(uint64_t *outPa, uint64_t *outBytes) __attribute__((weak_import));

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>


extern "C" void opd2101_cam_probe(void);
extern "C" int opd2101_cam_smmu_init(void);
extern "C" int opd2101_cam_smmu_map(IOMemoryDescriptor *mem, uint32_t length, uint32_t *outIova, uint32_t *outMapBytes);
extern "C" void opd2101_cam_smmu_unmap(uint32_t iova, uint32_t mapBytes);
extern "C" void opd2101_cam_smmu_read_fsr(uint32_t *outFsr, uint32_t *outFar);

namespace {

constexpr uint64_t kGccBase      = 0x00100000ULL;
constexpr uint64_t kCamCcBase    = 0x0ad00000ULL;
constexpr uint64_t kCamCpasBase  = 0x0ac40000ULL;
constexpr uint64_t kCamCci0Base  = 0x0ac4f000ULL;
constexpr uint64_t kCamCci1Base  = 0x0ac50000ULL;
constexpr uint64_t kCsiphy3Base  = 0x0ac70000ULL;
constexpr uint64_t kVfeLite1Base = 0x0acdb200ULL;
constexpr uint64_t kCsidLite1Off = 0x0200u;
constexpr uint64_t kVfeLite1BusOff = 0x1a00u;
constexpr uint64_t kAppsSmmuBase = 0x15000000ULL;
constexpr uint64_t kTlmmNorth    = 0x0f900000ULL;
constexpr uint64_t kSe2Base      = 0x00988000ULL;

// GCC offsets (mainline gcc-sm8250.c)
constexpr uint32_t kGccCameraAhbCbcr   = 0xb008u;
constexpr uint32_t kGccCameraHfAxiCbcr = 0xb02cu;
constexpr uint32_t kGccCameraSfAxiCbcr = 0xb030u;
constexpr uint32_t kGccCameraXoCbcr    = 0xb040u;
constexpr uint32_t kGccQup0VoteOff     = 0x52008u;
constexpr uint32_t kGccQup0S2HaltOff   = 0x1726cu;
constexpr uint32_t kGccQup0S2CmdRcg    = 0x17270u;
constexpr uint32_t kGccQup0S2CfgRcg    = 0x17274u;

// CAMCC offsets (mainline camcc-sm8250.c)
constexpr uint32_t kTitanTopGdscr    = 0xc144u;
constexpr uint32_t kTitanTopCfgGdscr = 0xc148u;
constexpr uint32_t kBpsGdscr         = 0x7004u;
constexpr uint32_t kIfe0Gdscr        = 0xa004u;
constexpr uint32_t kIfe1Gdscr        = 0xb004u;
constexpr uint32_t kCamCcMclk0CmdRcg = 0x5000u;
constexpr uint32_t kCamCcMclk0CfgRcg = 0x5004u;
constexpr uint32_t kCamCcMclk0Cbcr   = 0x5018u;
constexpr uint32_t kCamCcMclk2CmdRcg = 0x5038u;
constexpr uint32_t kCamCcMclk2CfgRcg = 0x503cu;
constexpr uint32_t kCamCcMclk2Cbcr   = 0x5050u;
constexpr uint32_t kCamCcCci0CmdRcg  = 0xc0bcu;
constexpr uint32_t kCamCcCci0CfgRcg  = 0xc0c0u;
constexpr uint32_t kCamCcCci0Cbcr    = 0xc0d4u;
constexpr uint32_t kCamCcCci1CmdRcg  = 0xc0d8u;
constexpr uint32_t kCamCcCci1CfgRcg  = 0xc0dcu;
constexpr uint32_t kCamCcCci1Cbcr    = 0xc0f0u;
constexpr uint32_t kCamCcCpasAhbCbcr = 0xc0f4u;
constexpr uint32_t kCamCcCoreAhbCbcr = 0xc150u;
constexpr uint32_t kCamCcCamnocAxiCbcr      = 0xc114u;
constexpr uint32_t kCamCcCsi3PhyTmrCmdRcg  = 0x6060u;
constexpr uint32_t kCamCcCsi3PhyTmrCfgRcg  = 0x6064u;
constexpr uint32_t kCamCcCsi3PhyTmrCbcr    = 0x6078u;
constexpr uint32_t kCamCcCsiphy3Cbcr       = 0x607cu;
constexpr uint32_t kCamCcCphyRxCmdRcg      = 0xa068u;
constexpr uint32_t kCamCcCphyRxCfgRcg      = 0xa06cu;
constexpr uint32_t kCamCcIfeLiteCmdRcg     = 0xc000u;
constexpr uint32_t kCamCcIfeLiteCfgRcg     = 0xc004u;
constexpr uint32_t kCamCcIfeLiteCbcr       = 0xc018u;
constexpr uint32_t kCamCcIfeLiteCsidCmdRcg = 0xc01cu;
constexpr uint32_t kCamCcIfeLiteCsidCfgRcg = 0xc020u;
constexpr uint32_t kCamCcIfeLiteCsidCbcr   = 0xc034u;
constexpr uint32_t kCamCcIfeLiteCphyRxCbcr = 0xc03cu;
constexpr uint32_t kCamCcIfeLiteAhbCbcr    = 0xc040u;
constexpr uint32_t kCamCcIfeLiteAxiCbcr    = 0xc044u;

// QCOM CCI register offsets (mainline i2c-qcom-cci.c)
constexpr uint32_t kCciResetCmd      = 0x004u;
constexpr uint32_t kCciResetM0Mask   = 0x000003f1u;
constexpr uint32_t kCciQueueStart    = 0x008u;
constexpr uint32_t kCciHaltReq       = 0x034u;
constexpr uint32_t kCciM0SclCtl      = 0x100u;
constexpr uint32_t kCciM0SdaCtl0     = 0x104u;
constexpr uint32_t kCciM0SdaCtl1     = 0x108u;
constexpr uint32_t kCciM0SdaCtl2     = 0x10cu;
constexpr uint32_t kCciM0MiscCtl     = 0x110u;
constexpr uint32_t kCciM0ReadData    = 0x118u;
constexpr uint32_t kCciM0ReadLevel   = 0x11cu;
constexpr uint32_t kCciM0Q0ExecCnt   = 0x300u;
constexpr uint32_t kCciM0Q0CurCnt    = 0x304u;
constexpr uint32_t kCciM0Q0LoadData  = 0x310u;
constexpr uint32_t kCciM0Q1ExecCnt   = 0x400u;
constexpr uint32_t kCciM0Q1CurCnt    = 0x404u;
constexpr uint32_t kCciM0Q1LoadData  = 0x410u;
constexpr uint32_t kCciIrqGlobClr    = 0xc00u;
constexpr uint32_t kCciIrqMask0      = 0xc04u;
constexpr uint32_t kCciIrqClear0     = 0xc08u;
constexpr uint32_t kCciIrqStatus0    = 0xc0cu;

constexpr uint32_t kCciIrqRdDone     = (1u << 0);
constexpr uint32_t kCciIrqQ0Report   = (1u << 4);
constexpr uint32_t kCciIrqQ1Report   = (1u << 8);
constexpr uint32_t kCciIrqRstAck     = (1u << 24);
constexpr uint32_t kCciIrqM0Err      = 0x18000ee6u;
constexpr uint32_t kCciIrqAll        = 0x7fffffffu;

constexpr unsigned kRpmhTcs          = 0u;

struct CamState {
    volatile uint32_t started = 0;
    volatile uint32_t stage = 0;
    volatile int32_t err = 0;
    uint32_t mmcxOk = 0;
    uint32_t mmcxIdx = 0;
    uint32_t gccAhbVal = 0;
    uint32_t clkMask = 0; // bit0=core_ahb 1=cpas_ahb 2=cci0 3=cci1 4=mclk0 5=mclk2
    uint32_t titanGdscr = 0;
    uint32_t titanCfg = 0;
    uint32_t bpsGdscr = 0;
    uint32_t ife0Gdscr = 0;
    uint32_t ife1Gdscr = 0;
    uint32_t cpasHwVer = 0;
    uint32_t cci0HwVer = 0;
    uint32_t cci1HwVer = 0;
    uint32_t pm8008Ok = 0;
    uint32_t pm8008Id = 0;
    uint32_t rearSid = 0;
    uint32_t rearReg = 0;
    uint32_t rearChipId = 0;
    uint32_t rearIrq = 0;
    uint32_t frontSid = 0;
    uint32_t frontReg = 0;
    uint32_t frontChipId = 0;
    uint32_t frontIrq = 0;
    uint32_t smmuMatches = 0;
    uint32_t firstSlot = 0xFFFFFFFFu;
    uint32_t firstSmr = 0;
    uint32_t firstS2cr = 0;
    uint32_t capClkMask = 0;
    uint32_t tpgDone = 0;
    uint32_t tpgChanged = 0;
    uint32_t capDone = 0;
    uint32_t capChanged = 0;
    uint32_t capSmmuSlot = 0xFFFFFFFFu;
};

CamState g;

inline void barrier() {
    __asm__ volatile("dsb sy" ::: "memory");
}

inline uint32_t rd32(volatile uint32_t *base, uint32_t off) {
    return base[off / 4u];
}

inline void wr32(volatile uint32_t *base, uint32_t off, uint32_t v) {
    base[off / 4u] = v;
    barrier();
}

IOMemoryMap *mapPhys(uint64_t pa, size_t sz, volatile uint32_t **outVa) {
    IODeviceMemory *m = IODeviceMemory::withRange(pa, sz);
    IOMemoryMap *map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    if (map && outVa) *outVa = reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress());
    return map;
}

uint32_t geniReadCb(void *ctx, uint32_t reg) {
    return rd32(static_cast<volatile uint32_t *>(ctx), reg);
}

void geniWriteCb(void *ctx, uint32_t reg, uint32_t val) {
    wr32(static_cast<volatile uint32_t *>(ctx), reg, val);
}

bool geniWaitDone(GeniI2c *i2c) {
    for (unsigned i = 0; i < 4000u; ++i) {
        const int ev = geni_i2c_poll(i2c);
        if (ev == GeniDone) return true;
        if (ev != 0) return false;
        IODelay(20);
    }
    return geni_i2c_timeout(i2c) == GeniDone;
}

bool pm8008WriteReg(volatile uint32_t *se2, uint8_t addr, uint16_t reg, uint8_t val) {
    GeniI2c i2c = {};
    GeniIo io = {geniReadCb, geniWriteCb, const_cast<uint32_t *>(se2)};
    if (geni_i2c_prepare(&i2c, &io, addr, nullptr) != 0) return false;
    const uint8_t buf[3] = {static_cast<uint8_t>((reg >> 8) & 0xffu),
                            static_cast<uint8_t>(reg & 0xffu), val};
    if (geni_i2c_start_write_bytes(&i2c, buf, 3u) != 0) return false;
    return geniWaitDone(&i2c);
}

bool pm8008ReadBytes(volatile uint32_t *se2, uint8_t addr, uint16_t reg, uint8_t *out, uint32_t len) {
    GeniI2c i2c = {};
    GeniIo io = {geniReadCb, geniWriteCb, const_cast<uint32_t *>(se2)};
    if (geni_i2c_prepare(&i2c, &io, addr, nullptr) != 0) return false;
    const uint8_t cmd[2] = {static_cast<uint8_t>((reg >> 8) & 0xffu),
                            static_cast<uint8_t>(reg & 0xffu)};
    if (geni_i2c_start_read_bytes(&i2c, cmd, 2u, len) != 0) return false;
    if (!geniWaitDone(&i2c)) return false;
    for (uint32_t i = 0; i < len && i < 4u; ++i) out[i] = static_cast<uint8_t>((i2c.rx >> (i * 8u)) & 0xffu);
    return true;
}

void tlmmCfgPin(volatile uint32_t *tlmm, uint32_t gpio, uint32_t cfg, bool setOut, bool high) {
    const uint32_t off = gpio * 0x1000u;
    wr32(tlmm, off + 0x0u, cfg);
    if (setOut) wr32(tlmm, off + 0x4u, high ? (1u << 1) : 0u);
}

bool enablePm8008(volatile uint32_t *gcc, volatile uint32_t *tlmm) {
    // Enable PM8008_EN (GPIO93 high) and QUP2 I2C pins (GPIO115/116 func 1 = qup2)
    tlmmCfgPin(tlmm, 93u, (1u << 9), true, true);
    tlmmCfgPin(tlmm, 115u, 0x04u, false, false);
    tlmmCfgPin(tlmm, 116u, 0x04u, false, false);
    IOSleep(5);

    // Enable GCC QUPv3_0 wrap clocks (m_ahb, s_ahb, core, core_2x, s2) and set SE2 RCG to 19.2 MHz XO
    wr32(gcc, kGccQup0S2CfgRcg, 0u);
    wr32(gcc, kGccQup0S2CmdRcg, rd32(gcc, kGccQup0S2CmdRcg) | 1u);
    for (unsigned i = 0; i < 100u; ++i) {
        if (!(rd32(gcc, kGccQup0S2CmdRcg) & 1u)) break;
        IODelay(10);
    }
    const uint32_t bits = (1u << 6) | (1u << 7) | (1u << 8) | (1u << 9) | (1u << 12);
    wr32(gcc, kGccQup0VoteOff, rd32(gcc, kGccQup0VoteOff) | bits);
    for (unsigned i = 0; i < 200u; ++i) {
        if (!(rd32(gcc, kGccQup0S2HaltOff) & (1u << 31))) break;
        IODelay(10);
    }

    volatile uint32_t *se2 = nullptr;
    IOMemoryMap *mSe2 = mapPhys(kSe2Base, 0x4000u, &se2);
    if (!mSe2 || !se2) { if (mSe2) mSe2->release(); return false; }

    const uint32_t fwRev = rd32(se2, GENI_FW_REVISION);
    const uint32_t ifDis = rd32(se2, GENI_IF_DISABLE);
    uint32_t clkCfg = rd32(se2, GENI_CLK_CFG);
    uint32_t scl = rd32(se2, GENI_SCL_COUNTERS);
    uint8_t id[2] = {};
    GeniI2c diagI2c = {};
    GeniIo diagIo = {geniReadCb, geniWriteCb, const_cast<uint32_t *>(se2)};
    int prepRc = geni_i2c_prepare(&diagI2c, &diagIo, 0x08u, nullptr);
    if (prepRc != 0) {
        // Fallback: 400 kHz @ 19.2 MHz fast mode (same verified values as Opd2101Backlight.cpp)
        wr32(se2, 0x7cu, 0u);
        wr32(se2, 0x48u, (2u << 4) | 1u);
        wr32(se2, 0x278u, (5u << 20) | (11u << 10) | 22u);
        clkCfg = rd32(se2, GENI_CLK_CFG);
        scl = rd32(se2, GENI_SCL_COUNTERS);
        prepRc = geni_i2c_prepare(&diagI2c, &diagIo, 0x08u, nullptr);
    }
    IOLog("[OPD2101 cam] SE2 fw=0x%08x if_dis=0x%08x clk_cfg=0x%08x scl=0x%08x prep=%d\n",
          fwRev, ifDis, clkCfg, scl, prepRc);
    const bool idOk = (prepRc == 0) && pm8008ReadBytes(se2, 0x08u, 0x0104u, id, 2u);
    if (idOk) g.pm8008Id = (static_cast<uint32_t>(id[0]) << 8) | id[1];

    // Enable PM8008 chip enable (0x08:0x0946 = 0x80)
    (void)pm8008WriteReg(se2, 0x08u, 0x0946u, 0x80u);
    IOSleep(2);

    // Enable dual-camera LDOs on PM8008@0x09: L1(1.056V) L2(1.2V) L3(2.8V) L5(1.8V) L6(2.8V)
    static const struct { uint8_t hi; uint16_t mv; } kRails[] = {
        {0x40u, 1056u}, // L1: rear HI1336 VDIG
        {0x41u, 1200u}, // L2: front HI846 VDIG
        {0x42u, 2800u}, // L3: rear HI1336 VANA
        {0x44u, 1800u}, // L5: shared VIO
        {0x45u, 2800u}, // L6: front HI846 VANA
    };
    unsigned okCnt = 0;
    for (unsigned i = 0; i < sizeof(kRails) / sizeof(kRails[0]); ++i) {
        const uint16_t b = static_cast<uint16_t>(static_cast<uint32_t>(kRails[i].hi) << 8);
        if (pm8008WriteReg(se2, 0x09u, b | 0x40u, static_cast<uint8_t>(kRails[i].mv & 0xffu)) &&
            pm8008WriteReg(se2, 0x09u, b | 0x41u, static_cast<uint8_t>((kRails[i].mv >> 8) & 0xffu)) &&
            pm8008WriteReg(se2, 0x09u, b | 0x46u, 0x80u)) {
            ++okCnt;
        }
    }
    IOSleep(5);
    mSe2->release();
    g.pm8008Ok = (idOk ? 1u : 0u) | (okCnt << 4);
    IOLog("[OPD2101 cam] PM8008 id=0x%04x idOk=%u rails=%u/5\n", g.pm8008Id, idOk ? 1u : 0u, okCnt);
    return okCnt > 0;
}

bool rpmhSendActive(volatile uint32_t *rsc, const uint32_t *addrs, const uint32_t *vals, unsigned count) {
    const QcomRscLayout layout = qcom_rsc_layout(rsc[0]);
    QcomRpmhWrite writes[24];
    rsc[J716F_RSC_TCS_OFFSET / 4u] = rsc[J716F_RSC_TCS_OFFSET / 4u] | 3u;
    barrier();
    const unsigned pre = qcom_rpmh_finish(&layout, kRpmhTcs, writes, 24u);
    for (unsigned i = 0; i < pre; ++i) {
        rsc[(J716F_RSC_TCS_OFFSET + writes[i].offset) / 4u] = writes[i].value;
        barrier();
    }
    const unsigned n = qcom_rpmh_active_request(&layout, kRpmhTcs, addrs, vals, count, writes, 24u);
    if (!n) return false;
    for (unsigned i = 0; i < n; ++i) {
        rsc[(J716F_RSC_TCS_OFFSET + writes[i].offset) / 4u] = writes[i].value;
        barrier();
    }
    bool done = false;
    for (unsigned wait = 0; wait < 2000u; ++wait) {
        const uint32_t irqSt = rsc[(J716F_RSC_TCS_OFFSET + layout.irq_status) / 4u];
        if (irqSt & (1u << kRpmhTcs)) { done = true; break; }
        IODelay(10);
    }
    const unsigned m = qcom_rpmh_finish(&layout, kRpmhTcs, writes, 24u);
    for (unsigned i = 0; i < m; ++i) {
        rsc[(J716F_RSC_TCS_OFFSET + writes[i].offset) / 4u] = writes[i].value;
        barrier();
    }
    return done;
}

bool voteMmcx() {
    uint8_t *db = static_cast<uint8_t *>(IOMallocData(J716F_CMD_DB_SIZE));
    if (!db) return false;
    volatile uint32_t *dbVa = nullptr, *rscVa = nullptr;
    IOMemoryMap *mDb = mapPhys(J716F_CMD_DB_BASE, J716F_CMD_DB_SIZE, &dbVa);
    IOMemoryMap *mRsc = mapPhys(J716F_RSC_DRV_BASE, J716F_RSC_DRV_SIZE, &rscVa);
    bool ok = false;
    if (mDb && dbVa && mRsc && rscVa) {
        for (uint32_t i = 0; i < J716F_CMD_DB_SIZE; i += 4u) {
            const uint32_t w = dbVa[i / 4u];
            memcpy(db + i, &w, 4u);
        }
        QcomRpmhResource res = {};
        if (qcom_cmd_db_find(db, J716F_CMD_DB_SIZE, "mmcx.lvl", &res) == QcomRpmhOk && res.address) {
            uint32_t idx = 0u;
            if (qcom_rpmh_level_index(&res, 192u, &idx) == QcomRpmhOk) {
                g.mmcxIdx = idx;
                if (rpmhSendActive(rscVa, &res.address, &idx, 1u)) {
                    g.mmcxOk = 1u;
                    ok = true;
                }
            }
        }
    }
    if (mDb) mDb->release();
    if (mRsc) mRsc->release();
    IOFreeData(db, J716F_CMD_DB_SIZE);
    return ok;
}

bool enableCbcr(volatile uint32_t *cc, uint32_t off, uint32_t *outVal) {
    uint32_t v = rd32(cc, off);
    wr32(cc, off, v | 1u);
    for (unsigned i = 0; i < 200u; ++i) {
        v = rd32(cc, off);
        if (!(v & (1u << 31))) {
            if (outVal) *outVal = v;
            return true;
        }
        IODelay(10);
    }
    if (outVal) *outVal = v;
    return false;
}

bool enableMclk(volatile uint32_t *camcc, uint32_t cmdRcg, uint32_t cfgRcg, uint32_t cbcr) {
    wr32(camcc, cfgRcg, 0u); // XO 19.2 MHz bypass
    wr32(camcc, cmdRcg, rd32(camcc, cmdRcg) | 1u);
    for (unsigned i = 0; i < 100u; ++i) {
        if (!(rd32(camcc, cmdRcg) & 1u)) break;
        IODelay(10);
    }
    return enableCbcr(camcc, cbcr, nullptr);
}

bool cciInitMaster0(volatile uint32_t *cci) {
    wr32(cci, kCciIrqMask0, kCciIrqAll);
    wr32(cci, kCciResetCmd, 0x0f73f3f7u);
    bool rstOk = false;
    for (unsigned i = 0; i < 1000u; ++i) {
        if (rd32(cci, kCciIrqStatus0) & kCciIrqRstAck) { rstOk = true; break; }
        IODelay(10);
    }
    wr32(cci, kCciIrqClear0, 0xffffffffu);
    wr32(cci, kCciIrqGlobClr, 1u);

    // Exact 19.2 MHz standard 100 kHz timings verified by QcomCamera/src/QcomCamCci.c
    wr32(cci, kCciM0SclCtl,  (78u << 16) | 114u);   // thigh | tlow
    wr32(cci, kCciM0SdaCtl0, (28u << 16) | 28u);    // tsu_sto | tsu_sta
    wr32(cci, kCciM0SdaCtl1, (10u << 16) | 77u);    // thd_dat | thd_sta
    wr32(cci, kCciM0SdaCtl2, (118u << 16));         // tbuf << 16
    wr32(cci, kCciM0MiscCtl, (6u << 4) | 1u);       // trdhld | tsp
    return rstOk;
}

bool cciRunQueue(volatile uint32_t *cci, uint32_t queue, uint32_t waitMask, uint32_t *outIrq) {
    const uint32_t execReg = (queue == 0u) ? kCciM0Q0ExecCnt : kCciM0Q1ExecCnt;
    const uint32_t curReg  = (queue == 0u) ? kCciM0Q0CurCnt  : kCciM0Q1CurCnt;
    const uint32_t cnt = rd32(cci, curReg);
    wr32(cci, execReg, cnt);
    wr32(cci, kCciIrqClear0, 0xffffffffu);
    wr32(cci, kCciIrqGlobClr, 1u);
    wr32(cci, kCciQueueStart, (1u << queue));
    uint32_t st = 0;
    for (unsigned i = 0; i < 2000u; ++i) {
        st = rd32(cci, kCciIrqStatus0);
        if (st & (waitMask | kCciIrqM0Err)) break;
        IODelay(20);
    }
    if (outIrq) *outIrq = st;
    wr32(cci, kCciIrqClear0, 0xffffffffu);
    wr32(cci, kCciIrqGlobClr, 1u);
    if ((st & kCciIrqM0Err) != 0u || (st & waitMask) == 0u) {
        // Halt & reset M0 on NACK/bus error so subsequent probes aren't wedged
        wr32(cci, kCciHaltReq, 1u);
        IODelay(100);
        wr32(cci, kCciResetCmd, kCciResetM0Mask);
        IODelay(100);
        wr32(cci, kCciIrqClear0, 0xffffffffu);
        wr32(cci, kCciIrqGlobClr, 1u);
        return false;
    }
    return true;
}

bool cciReadReg16(volatile uint32_t *cci, uint8_t sid7, uint16_t reg16, uint16_t *outVal, uint32_t *outIrq) {
    // 1) WRITE 2-byte big-endian register address on Q0 (matches QcomCamCci.c)
    const uint32_t hi = (reg16 >> 8) & 0xffu;
    const uint32_t lo = reg16 & 0xffu;
    wr32(cci, kCciM0Q0LoadData, 1u | (static_cast<uint32_t>(sid7 & 0x7fu) << 4)); // SET_PARAM
    wr32(cci, kCciM0Q0LoadData, 9u | (2u << 4) | (hi << 8) | (lo << 16));         // WRITE len=2
    wr32(cci, kCciM0Q0LoadData, 8u | (1u << 8));                                  // REPORT IRQ
    if (!cciRunQueue(cci, 0u, kCciIrqQ0Report, outIrq)) return false;

    // 2) READ 2-byte big-endian value on Q1 (matches QcomCamCci.c)
    wr32(cci, kCciM0Q1LoadData, 1u | (static_cast<uint32_t>(sid7 & 0x7fu) << 4)); // SET_PARAM
    wr32(cci, kCciM0Q1LoadData, 10u | (2u << 4));                                 // READ len=2
    if (!cciRunQueue(cci, 1u, kCciIrqRdDone | kCciIrqQ1Report, outIrq)) return false;

    const uint32_t lvl = rd32(cci, kCciM0ReadLevel);
    if (lvl == 0u) return false;
    const uint32_t raw = rd32(cci, kCciM0ReadData);
    // Per i2c-qcom-cci.c / QcomCamCci.c, byte 0 is dummy slave status, bytes 1..2 are payload
    const uint8_t b0 = static_cast<uint8_t>((raw >> 8) & 0xffu);
    const uint8_t b1 = static_cast<uint8_t>((raw >> 16) & 0xffu);
    if (outVal) *outVal = static_cast<uint16_t>((b0 << 8) | b1);
    return true;
}

void probeSensorBus(volatile uint32_t *cci, const char *tag,
                    const uint16_t *regs, unsigned nRegs,
                    uint32_t *outSid, uint32_t *outReg, uint32_t *outId, uint32_t *outIrq) {
    static const uint8_t kSids[] = {0x20u, 0x21u, 0x22u, 0x10u, 0x34u, 0x36u};
    uint32_t lastIrq = 0;
    for (unsigned s = 0; s < sizeof(kSids) / sizeof(kSids[0]); ++s) {
        for (unsigned r = 0; r < nRegs; ++r) {
            uint16_t val = 0;
            uint32_t irq = 0;
            if (cciReadReg16(cci, kSids[s], regs[r], &val, &irq)) {
                *outSid = kSids[s];
                *outReg = regs[r];
                *outId = val;
                *outIrq = irq;
                IOLog("[OPD2101 cam] %s HIT sid=0x%02x reg=0x%04x id=0x%04x irq=0x%08x\n",
                      tag, kSids[s], regs[r], val, irq);
                return;
            }
            lastIrq = irq;
        }
    }
    *outIrq = lastIrq;
    IOLog("[OPD2101 cam] %s no sensor ACK last_irq=0x%08x\n", tag, lastIrq);
}

void camThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 cam");

    // Step 0: vote RPMh mmcx.lvl
    if (!voteMmcx()) {
        g.err = -101;
        IOLog("[OPD2101 cam] RPMh mmcx vote failed idx=%u\n", g.mmcxIdx);
    }

    volatile uint32_t *gcc = nullptr, *tlmm = nullptr;
    IOMemoryMap *mGcc = mapPhys(kGccBase, 0x100000u, &gcc);
    IOMemoryMap *mTlmm = mapPhys(kTlmmNorth, 0x80000u, &tlmm);
    if (!mGcc || !gcc || !mTlmm || !tlmm) {
        g.err = -12;
        if (mGcc) mGcc->release();
        if (mTlmm) mTlmm->release();
        __atomic_store_n(&g.started, 0u, __ATOMIC_RELEASE);
        return;
    }

    // Step 1: enable GCC_CAMERA_AHB_CLK (0xb008) FIRST
    const bool ahbOk = enableCbcr(gcc, kGccCameraAhbCbcr, &g.gccAhbVal);
    if (!ahbOk) {
        mGcc->release();
        mTlmm->release();
        g.err = -102;
        IOLog("[OPD2101 cam] GCC_CAMERA_AHB_CLK timeout val=0x%08x\n", g.gccAhbVal);
        __atomic_store_n(&g.started, 0u, __ATOMIC_RELEASE);
        return;
    }
    (void)enableCbcr(gcc, kGccCameraXoCbcr, nullptr);
    (void)enableCbcr(gcc, kGccCameraHfAxiCbcr, nullptr);
    (void)enableCbcr(gcc, kGccCameraSfAxiCbcr, nullptr);

    // Step 2: power on PM8008 camera PMIC rails
    (void)enablePm8008(gcc, tlmm);

    // Step 3: configure CCI/MCLK/RESET pins (keep sensors in reset while clocks start)
    tlmmCfgPin(tlmm, 101u, 0x04u, false, false); // CCI0 SDA
    tlmmCfgPin(tlmm, 102u, 0x04u, false, false); // CCI0 SCL
    tlmmCfgPin(tlmm, 105u, 0x04u, false, false); // CCI1 SDA
    tlmmCfgPin(tlmm, 106u, 0x04u, false, false); // CCI1 SCL
    tlmmCfgPin(tlmm, 94u,  0x04u, false, false); // MCLK0
    tlmmCfgPin(tlmm, 96u,  0x04u, false, false); // MCLK2
    tlmmCfgPin(tlmm, 109u, (1u << 9), true, false); // RESET0 low
    tlmmCfgPin(tlmm, 78u,  (1u << 9), true, false); // RESET2 low
    IOSleep(2);

    // Step 4: power on TITAN_TOP_GDSC, enable clocks + MCLK0/2, release resets, scan CCI0/CCI1
    volatile uint32_t *camcc = nullptr, *smmu = nullptr;
    IOMemoryMap *mCc = mapPhys(kCamCcBase, 0x10000u, &camcc);
    if (mCc && camcc) {
        uint32_t t = rd32(camcc, kTitanTopGdscr);
        wr32(camcc, kTitanTopGdscr, t & ~1u);
        bool titanOn = false;
        for (unsigned i = 0; i < 200u; ++i) {
            g.titanGdscr = rd32(camcc, kTitanTopGdscr);
            g.titanCfg   = rd32(camcc, kTitanTopCfgGdscr);
            if ((g.titanCfg | g.titanGdscr) & (1u << 31)) { titanOn = true; break; }
            IODelay(100);
        }
        g.bpsGdscr  = rd32(camcc, kBpsGdscr);
        g.ife0Gdscr = rd32(camcc, kIfe0Gdscr);
        g.ife1Gdscr = rd32(camcc, kIfe1Gdscr);

        if (titanOn) {
            g.clkMask = 0;
            const bool coreOk  = enableCbcr(camcc, kCamCcCoreAhbCbcr, nullptr);
            if (coreOk)  g.clkMask |= (1u << 0);
            const bool cpasOk  = enableCbcr(camcc, kCamCcCpasAhbCbcr, nullptr);
            if (cpasOk)  g.clkMask |= (1u << 1);
            const bool cci0Ok  = enableMclk(camcc, kCamCcCci0CmdRcg, kCamCcCci0CfgRcg, kCamCcCci0Cbcr);
            if (cci0Ok)  g.clkMask |= (1u << 2);
            const bool cci1Ok  = enableMclk(camcc, kCamCcCci1CmdRcg, kCamCcCci1CfgRcg, kCamCcCci1Cbcr);
            if (cci1Ok)  g.clkMask |= (1u << 3);
            const bool mclk0Ok = enableMclk(camcc, kCamCcMclk0CmdRcg, kCamCcMclk0CfgRcg, kCamCcMclk0Cbcr);
            if (mclk0Ok) g.clkMask |= (1u << 4);
            const bool mclk2Ok = enableMclk(camcc, kCamCcMclk2CmdRcg, kCamCcMclk2CfgRcg, kCamCcMclk2Cbcr);
            if (mclk2Ok) g.clkMask |= (1u << 5);

            // Release sensor resets after power + MCLK are active
            tlmmCfgPin(tlmm, 109u, (1u << 9), true, true);
            tlmmCfgPin(tlmm, 78u,  (1u << 9), true, true);
            IOSleep(10);

            if (cpasOk) {
                volatile uint32_t *cpas = nullptr;
                IOMemoryMap *mCpas = mapPhys(kCamCpasBase, 0x1000u, &cpas);
                if (mCpas && cpas) { g.cpasHwVer = rd32(cpas, 0x00u); mCpas->release(); }

                if (cci0Ok) {
                    volatile uint32_t *cci0 = nullptr;
                    IOMemoryMap *mCci0 = mapPhys(kCamCci0Base, 0x1000u, &cci0);
                    if (mCci0 && cci0) {
                        g.cci0HwVer = rd32(cci0, 0x00u);
                        const bool rst0 = cciInitMaster0(cci0);
                        IOLog("[OPD2101 cam] CCI0 rst=%u st=0x%08x\n", rst0 ? 1u : 0u, rd32(cci0, kCciIrqStatus0));
                        static const uint16_t kRearRegs[] = {0x0716u, 0x0f17u, 0x0000u};
                        probeSensorBus(cci0, "REAR(CCI0)", kRearRegs, 3u,
                                       &g.rearSid, &g.rearReg, &g.rearChipId, &g.rearIrq);
                        mCci0->release();
                    }
                }
                if (cci1Ok) {
                    volatile uint32_t *cci1 = nullptr;
                    IOMemoryMap *mCci1 = mapPhys(kCamCci1Base, 0x1000u, &cci1);
                    if (mCci1 && cci1) {
                        g.cci1HwVer = rd32(cci1, 0x00u);
                        const bool rst1 = cciInitMaster0(cci1);
                        IOLog("[OPD2101 cam] CCI1 rst=%u st=0x%08x\n", rst1 ? 1u : 0u, rd32(cci1, kCciIrqStatus0));
                        static const uint16_t kFrontRegs[] = {0x0f17u, 0x0716u, 0x0000u};
                        probeSensorBus(cci1, "FRONT(CCI1)", kFrontRegs, 3u,
                                       &g.frontSid, &g.frontReg, &g.frontChipId, &g.frontIrq);
                        mCci1->release();
                    }
                }
            }
        }
        mCc->release();
    }

    mGcc->release();
    mTlmm->release();

    // Step 5: scan APPS SMMU IFE stream IDs
    IOMemoryMap *mSmmu = mapPhys(kAppsSmmuBase, 0x10000u, &smmu);
    if (mSmmu && smmu) {
        static const uint32_t kIfeSids[] = {0x800u, 0x801u, 0x840u, 0x841u, 0xc00u, 0xc01u, 0xc40u, 0xc41u};
        const uint32_t groups = rd32(smmu, 0x20u) & 0xffu;
        for (uint32_t i = 0; i < groups && i < 128u; ++i) {
            const uint32_t smr = rd32(smmu, 0x800u + i * 4u);
            if (!(smr & (1u << 31))) continue;
            const uint32_t id = smr & 0x7fffu;
            const uint32_t mask = (smr >> 16) & 0x7fffu;
            bool hit = false;
            for (unsigned s = 0; s < sizeof(kIfeSids) / sizeof(kIfeSids[0]); ++s) {
                if (((kIfeSids[s] ^ id) & ~mask) == 0u) { hit = true; break; }
            }
            if (hit) {
                if (g.smmuMatches == 0u) {
                    g.firstSlot = i;
                    g.firstSmr = smr;
                    g.firstS2cr = rd32(smmu, 0xc00u + i * 4u);
                }
                ++g.smmuMatches;
            }
        }
        mSmmu->release();
    }

    g.stage = 1;
    IOLog("[OPD2101 cam] stg=1 clk=0x%x pm8008=(0x%x,0x%04x) cpas=0x%08x cci=(0x%08x,0x%08x) rear=(0x%02x:%04x=0x%04x) front=(0x%02x:%04x=0x%04x)\n",
          g.clkMask, g.pm8008Ok, g.pm8008Id, g.cpasHwVer, g.cci0HwVer, g.cci1HwVer,
          g.rearSid, g.rearReg, g.rearChipId, g.frontSid, g.frontReg, g.frontChipId);
    __atomic_store_n(&g.started, 0u, __ATOMIC_RELEASE);
}

} // namespace

#include "Opd2101CameraAbi.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>

extern "C" kmod_info_t g_kernel_kmod_info;
extern "C" void opd2101_camera_service_static_init(void) __asm__("__GLOBAL__sub_I_Opd2101CameraService.cpp");
extern "C" void opd2101_camera_service_start(void);
extern "C" void opd2101_cam_cap_test(void);

extern "C" volatile int32_t opd2101_camera_c5[20] = {0};

static IOBufferMemoryDescriptor *gCamCtrlDesc = nullptr;
static IOBufferMemoryDescriptor *gCamFramesDesc = nullptr;
static Opd2101CameraControl *gCamCtrl = nullptr;
static volatile uint32_t gCamSvcInited = 0;
static volatile uint32_t gCamStreamRun = 0;
static volatile uint32_t gCamStreamBusy = 0;
static constexpr uint32_t kCamSvcFrameBytes = 0x60000u; // 384 KiB >= 640x480 RAW10 (800 B/line)
extern "C" void opd2101_cam_stream_thread(void *, wait_result_t);

static void ensureCamServiceMemory(void) {
    if (!gCamCtrlDesc) {
        gCamCtrlDesc = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut | kIOMemoryKernelUserShared, 4096u, 4096u);
        if (gCamCtrlDesc) {
            gCamCtrl = static_cast<Opd2101CameraControl *>(gCamCtrlDesc->getBytesNoCopy());
            if (gCamCtrl) {
                memset(gCamCtrl, 0, sizeof(*gCamCtrl));
                gCamCtrl->magic = OPD2101_CAMERA_MAGIC;
                gCamCtrl->version = OPD2101_CAMERA_VERSION;
                gCamCtrl->state = Opd2101CameraIdle;
                gCamCtrl->width = 640u;
                gCamCtrl->height = 480u;
                gCamCtrl->stride = 800u;
                gCamCtrl->data_type = 0x2bu;
                gCamCtrl->latest = OPD2101_CAMERA_NONE;
                gCamCtrl->writing = OPD2101_CAMERA_NONE;
                gCamCtrl->reading = OPD2101_CAMERA_NONE;
            }
        }
    }
    if (!gCamFramesDesc) {
        const size_t bytes = 1024u * 1024u;
        gCamFramesDesc = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut | kIOMemoryKernelUserShared, bytes, 4096u);
        if (gCamFramesDesc && gCamCtrl) {
            gCamCtrl->buffers = 2u;
            gCamCtrl->buffer_bytes = kCamSvcFrameBytes;
            gCamCtrl->buffer_offset[0] = 0u;
            gCamCtrl->buffer_offset[1] = kCamSvcFrameBytes;
            gCamCtrl->frame_bytes = 2u * kCamSvcFrameBytes;
        }
    }
}

extern "C" IOMemoryDescriptor *opd2101_camera_memory(uint32_t type) {
    ensureCamServiceMemory();
    IOMemoryDescriptor *d = (type == Opd2101CameraMemoryControl) ? static_cast<IOMemoryDescriptor *>(gCamCtrlDesc)
                          : (type == Opd2101CameraMemoryFrames)  ? static_cast<IOMemoryDescriptor *>(gCamFramesDesc)
                          : nullptr;
    if (d) d->retain();
    return d;
}

extern "C" int opd2101_camera_request(uint32_t selector, uint32_t a, uint32_t b) {
    ensureCamServiceMemory();
    switch (selector) {
    case Opd2101CameraStart:
        if (!gCamCtrl || !gCamFramesDesc) return -1;
        __atomic_store_n(&gCamStreamRun, 1u, __ATOMIC_RELEASE);
        if (__atomic_exchange_n(&gCamStreamBusy, 1u, __ATOMIC_ACQ_REL) != 0u) return 0;
        gCamCtrl->state = Opd2101CameraStarting;
        {
            thread_t th = nullptr;
            if (kernel_thread_start(opd2101_cam_stream_thread, nullptr, &th) == KERN_SUCCESS && th) {
                thread_deallocate(th);
                return 0;
            }
        }
        __atomic_store_n(&gCamStreamRun, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gCamStreamBusy, 0u, __ATOMIC_RELEASE);
        gCamCtrl->state = Opd2101CameraFailed;
        gCamCtrl->error = -2;
        return -1;
    case Opd2101CameraStop:
        __atomic_store_n(&gCamStreamRun, 0u, __ATOMIC_RELEASE);
        return 0;
    case Opd2101CameraSetExposure:
        if (gCamCtrl) { gCamCtrl->manual_exposure = a; gCamCtrl->manual_gain = b; }
        return 0;
    case Opd2101CameraReport:
        if (a < 8u) opd2101_camera_c5[a] = static_cast<int32_t>(b);
        return 0;
    default:
        return -1;
    }
}

extern "C" void opd2101_cam_probe(void) {
    if (__atomic_exchange_n(&gCamSvcInited, 1u, __ATOMIC_ACQ_REL) == 0u) {
        ensureCamServiceMemory();
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (handle) {
            opd2101_camera_service_static_init();
            if (OSMetaClass::postModLoad(handle) == 0) {
                opd2101_camera_service_start();
            } else {
                opd2101_camera_c5[9] = -4;
            }
        } else {
            opd2101_camera_c5[9] = -3;
        }
        IOLog("[OPD2101 cam] service init rc=%d\n", static_cast<int>(opd2101_camera_c5[9]));
    }
    if (__atomic_exchange_n(&g.started, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    thread_t th = nullptr;
    if (kernel_thread_start(camThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    } else {
        __atomic_store_n(&g.started, 0u, __ATOMIC_RELEASE);
    }
}

extern "C" void opd2101_cam_snapshot(char *out, size_t cap) {
    if (!out || cap < 64u) return;
    snprintf(out, cap,
             "[usb] CAM: stg=%u err=%d mmcx=(%u,%u) gcc_ahb=0x%08x clk=0x%x "
             "titan=0x%08x tcfg=0x%08x pm8008=(ok=0x%x,id=0x%04x) "
             "cpas=0x%08x cci0=0x%08x cci1=0x%08x "
             "rear=(sid=0x%02x,reg=0x%04x,id=0x%04x,irq=0x%08x) "
             "front=(sid=0x%02x,reg=0x%04x,id=0x%04x,irq=0x%08x) smmu=%u "
             "capclk=0x%x sslot=%d tpg=(%u,%u) cap=(%u,%u) svc=%d\r\n",
             g.stage, g.err, g.mmcxOk, g.mmcxIdx, g.gccAhbVal, g.clkMask,
             g.titanGdscr, g.titanCfg, g.pm8008Ok, g.pm8008Id,
             g.cpasHwVer, g.cci0HwVer, g.cci1HwVer,
             g.rearSid, g.rearReg, g.rearChipId, g.rearIrq,
             g.frontSid, g.frontReg, g.frontChipId, g.frontIrq, g.smmuMatches,
             g.capClkMask, static_cast<int>(g.capSmmuSlot),
             g.tpgDone, g.tpgChanged, g.capDone, g.capChanged,
             static_cast<int>(opd2101_camera_c5[9]));
}

namespace {

static volatile uint32_t gCapBusy = 0;

// Persist a stage marker to APFS via the existing VFS put (survives panic + warm reboot)
extern "C" size_t j716f_vfs_put(const char *arg, char *out, size_t cap);
void camB64(const uint8_t *src, size_t n, char *dst) {
    static const char tbl[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t o = 0;
    for (size_t i = 0; i < n; i += 3u) {
        uint32_t v = static_cast<uint32_t>(src[i]) << 16;
        if (i + 1u < n) v |= static_cast<uint32_t>(src[i + 1u]) << 8;
        if (i + 2u < n) v |= src[i + 2u];
        dst[o++] = tbl[(v >> 18) & 63u];
        dst[o++] = tbl[(v >> 12) & 63u];
        dst[o++] = (i + 1u < n) ? tbl[(v >> 6) & 63u] : '=';
        dst[o++] = (i + 2u < n) ? tbl[v & 63u] : '=';
    }
    dst[o] = '\0';
}
void camMark(const char *tag) {
    char b64[256], arg[400], out[256];
    b64[0] = '\0';
    char tagged[128];
    snprintf(tagged, sizeof(tagged), "%s|", tag);
    const size_t n = strlen(tagged);
    if (n > 120u) return;
    camB64(reinterpret_cast<const uint8_t *>(tagged), n, b64);
    snprintf(arg, sizeof(arg), "/private/var/mobile/cam_mark.txt 0 %s", b64);
    out[0] = '\0';
    if (&j716f_vfs_put) (void)j716f_vfs_put(arg, out, sizeof(out));
}

// ---- v128: ported from the field-proven SM8250 Titan 480 reference (UniXNU-gts7xlwifi T970Camera.cpp) ----
// Clock roots via CAMCC PLL0 (even 600 MHz / odd 400 MHz), PLL0 source ids 2/3 in parent map 0.

constexpr uint32_t kCamSids[4] = {0x800u, 0x801u, 0x840u, 0x841u};
constexpr uint32_t kCamSidMask = 0x400u;
constexpr uint32_t kCamFrameBytes = 0x60000u;   // 384 KiB >= 640x480 RAW10 (800 B/line)

bool camRootSet(volatile uint32_t *camcc, uint32_t cmdRcg, uint32_t source, uint32_t div) {
    wr32(camcc, cmdRcg + 4u, (source << 8) | div);
    wr32(camcc, cmdRcg, rd32(camcc, cmdRcg) | 1u);
    for (unsigned i = 0; i < 200u; ++i) {
        if (!(rd32(camcc, cmdRcg) & 1u)) return true;
        IODelay(5);
    }
    return false;
}

bool camBranchOn(volatile uint32_t *camcc, uint32_t cbcr) {
    wr32(camcc, cbcr, rd32(camcc, cbcr) | 1u);
    for (unsigned i = 0; i < 200u; ++i) {
        if (!(rd32(camcc, cbcr) & (1u << 31))) return true;
        IODelay(5);
    }
    return false;
}

bool camPll0On(volatile uint32_t *camcc) {
    const uint32_t mode = rd32(camcc, 0x0), opmode = rd32(camcc, 0x38);
    if (!((opmode & 1u) && (mode & 1u))) {
        wr32(camcc, 0x04, 0x3e);
        wr32(camcc, 0x08, 0x44);
        wr32(camcc, 0x40, 0x8000);
        wr32(camcc, 0x18, 0x20485699);
        wr32(camcc, 0x1c, 0x00002261);
        wr32(camcc, 0x20, 0x329a699c);
        wr32(camcc, 0x0c, 0x00003100);
        wr32(camcc, 0x10, 0x00000805);
        wr32(camcc, 0x00, rd32(camcc, 0x0) | (1u << 23));
        wr32(camcc, 0x00, rd32(camcc, 0x0) & ~1u);
        wr32(camcc, 0x38, 0);
        wr32(camcc, 0x00, rd32(camcc, 0x0) | (1u << 2));
        wr32(camcc, 0x38, 1);
        bool locked = false;
        for (unsigned i = 0; i < 2000u && !locked; ++i) {
            locked = rd32(camcc, 0x0) & (1u << 31);
            if (!locked) IODelay(5);
        }
        IOLog("[OPD2101 cam] PLL0 lock: mode=0x%x locked=%d\n", rd32(camcc, 0x0), locked ? 1 : 0);
        if (!locked) return false;
        wr32(camcc, 0x0c, rd32(camcc, 0x0c) | 7u);
        wr32(camcc, 0x00, rd32(camcc, 0x0) | 1u);
    }
    return true;
}

bool camEnableCaptureClocks(volatile uint32_t *camcc) {
    uint32_t m = 0;
    if (enableCbcr(camcc, kCamCcCoreAhbCbcr, nullptr)) m |= (1u << 0);
    if (enableCbcr(camcc, kCamCcCpasAhbCbcr, nullptr)) m |= (1u << 1);
    uint32_t gdscr0 = rd32(camcc, 0xc144);
    if (gdscr0 & 1u) wr32(camcc, 0xc144, gdscr0 & ~1u);
    bool gdscOn = false;
    for (unsigned i = 0; i < 500u && !gdscOn; ++i) {
        gdscOn = (rd32(camcc, 0xc144) & (1u << 31)) || (rd32(camcc, 0xc148) & (1u << 16));
        if (!gdscOn) IODelay(10);
    }
    IOLog("[OPD2101 cam] titan_top gdsc on=%d gdscr=0x%x cfg=0x%x\n",
          gdscOn ? 1 : 0, rd32(camcc, 0xc144), rd32(camcc, 0xc148));
    if (camBranchOn(camcc, 0xc16c)) m |= (1u << 2);
    if (camBranchOn(camcc, 0xc150)) m |= (1u << 3);
    if (camBranchOn(camcc, 0xc0f4)) m |= (1u << 4);
    if (camBranchOn(camcc, 0xc114)) m |= (1u << 5);
    if (!camPll0On(camcc)) {
        IOLog("[OPD2101 cam] clocks: PLL0 failed\n");
        g.capClkMask = m;
        return false;
    }
    const bool r0 = camRootSet(camcc, 0xa068, 3, 1);
    const bool r1 = camRootSet(camcc, 0x6060, 2, 3);
    const bool r2 = camRootSet(camcc, kCamCcIfeLiteCmdRcg, 3, 1);
    const bool r3 = camRootSet(camcc, kCamCcIfeLiteCsidCmdRcg, 3, 1);
    IOLog("[OPD2101 cam] clocks roots: cphy=%d timer=%d ifelite=%d csid=%d\n", r0, r1, r2, r3);
    if (r0) m |= (1u << 6);
    if (r1) m |= (1u << 7);
    if (r2) m |= (1u << 8);
    if (r3) m |= (1u << 9);
    const uint32_t brs[7] = {0x607c, 0x6078, 0xc040, 0xc018, 0xc034, 0xc03c, 0xc044};
    uint32_t bmask = 0;
    for (unsigned i = 0; i < 7u; ++i) {
        if (camBranchOn(camcc, brs[i])) bmask |= (1u << i);
    }
    const bool rnoc = camRootSet(camcc, 0xc0f8, 3, 1) || camRootSet(camcc, 0xc0f8, 3, 3);
    IOLog("[OPD2101 cam] clocks branches mask=0x%x camnoc_root=%d\n", bmask, rnoc ? 1 : 0);
    g.capClkMask = m | (bmask << 16);
    return (bmask & 0x7cu) == 0x7cu && r2 && r3;
}

// ---- SMMU routing (T970 routeStreams: 4 SMRs mask 0x400, shared/new bypass bank, exact-SID fallback) ----
IOMemoryMap *gCamSmmuMap = nullptr;
volatile uint32_t *gCamSmmu = nullptr;
uint32_t gCamSmmuShift = 12, gCamSmmuPages = 2, gCamBank = 0xffffffffu;
bool gCamNewBank = false;
uint32_t gCamSlots[4] = {0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu};
uint32_t gCamOldS2cr[4] = {};
uint32_t gCamOldBank[3] = {};
uint32_t gCamRoutedMask = 0;

inline uint32_t sr32(uint32_t off) { return rd32(gCamSmmu, off); }
inline void sw32(uint32_t off, uint32_t v) { wr32(gCamSmmu, off, v); }
inline uint32_t cbOffU(uint32_t i) { return (gCamSmmuPages + i) << gCamSmmuShift; }

bool camOverlaps(uint32_t smr, uint32_t id, uint32_t mask) {
    return ((id ^ (smr & 0x7fffu)) & ~(((smr >> 16) & 0x7fffu) | mask) & 0x7fffu) == 0;
}

int camRouteStreams() {
    if (!gCamSmmu) {
        gCamSmmuMap = mapPhys(kAppsSmmuBase, 0x100000u, &gCamSmmu);
        if (!gCamSmmuMap || !gCamSmmu) return -1;
    }
    gCamBank = 0xffffffffu;
    gCamNewBank = false;
    gCamRoutedMask = 0;
    for (unsigned k = 0; k < 4u; ++k) gCamSlots[k] = 0xffffffffu;
    const uint32_t id0 = sr32(0x20), id1 = sr32(0x24);
    const uint32_t streams = id0 & 0xffu, banks = id1 & 0xffu, ns2 = (id1 >> 16) & 0xffu;
    gCamSmmuShift = (id1 >> 31) ? 16 : 12;
    gCamSmmuPages = 2u << ((id1 >> 28) & 7u);
    if (!streams || streams > 128u || !banks || banks > 128u) return -3;
    bool used[128] = {}, freeSlot[128] = {};
    uint32_t sharedBank = 0xffffffffu, nFree = 0;
    for (uint32_t i = 0; i < streams; ++i) {
        const uint32_t smr = sr32(0x800u + 4u * i), s2cr = sr32(0xc00u + 4u * i);
        if (!(smr & (1u << 31))) { freeSlot[i] = true; ++nFree; continue; }
        const bool translate = ((s2cr >> 16) & 3u) == 0 && (s2cr & 0xffu) < banks;
        if (translate) used[s2cr & 0xffu] = true;
        for (unsigned k = 0; k < 4u; ++k) {
            if (camOverlaps(smr, kCamSids[k], kCamSidMask)) {
                IOLog("[OPD2101 cam] SMMU conflict SMR slot=%u smr=0x%x\n", i, smr);
                return -4;
            }
        }
        if (translate && sharedBank == 0xffffffffu &&
            sr32((1u << gCamSmmuShift) + 4u * (s2cr & 0xffu)) == 0x10000u &&
            !(sr32(cbOffU(s2cr & 0xffu)) & 1u)) {
            sharedBank = s2cr & 0xffu;
        }
    }
    if (nFree < 4u) {
        IOLog("[OPD2101 cam] SMMU not enough free SMR (%u)\n", nFree);
        return -5;
    }
    if (sharedBank != 0xffffffffu) {
        gCamBank = sharedBank;
    } else {
        for (uint32_t i = ns2; i < banks && gCamBank == 0xffffffffu; ++i) {
            if (!used[i] && !(sr32(cbOffU(i)) & 1u) && !(sr32(cbOffU(i) + 0x58u) & 0xc00001feu)) gCamBank = i;
        }
        if (gCamBank == 0xffffffffu) return -6;
        gCamOldBank[0] = sr32(cbOffU(gCamBank));
        gCamOldBank[1] = sr32((1u << gCamSmmuShift) + 0x800u + 4u * gCamBank);
        gCamOldBank[2] = sr32((1u << gCamSmmuShift) + 4u * gCamBank);
        gCamNewBank = true;
        sw32(cbOffU(gCamBank), 0);
        sw32((1u << gCamSmmuShift) + 0x800u + 4u * gCamBank, 1);
        sw32((1u << gCamSmmuShift) + 4u * gCamBank, 0x10000u);
        if (sr32(cbOffU(gCamBank)) != 0 || sr32((1u << gCamSmmuShift) + 4u * gCamBank) != 0x10000u) return -7;
    }
    uint32_t next = 0;
    for (uint32_t n = 0; n < 4u; ++n) {
        while (next < streams && !freeSlot[next]) ++next;
        if (next >= streams) break;
        const uint32_t slot = next++;
        const uint32_t old = sr32(0xc00u + 4u * slot);
        sw32(0x800u + 4u * slot, 0);
        sw32(0xc00u + 4u * slot, gCamBank);
        sw32(0x800u + 4u * slot, 0x80000000u | (kCamSidMask << 16) | kCamSids[n]);
        if (sr32(0x800u + 4u * slot) != (0x80000000u | (kCamSidMask << 16) | kCamSids[n]) ||
            sr32(0xc00u + 4u * slot) != gCamBank) {
            // masked SMR refused (this SMMU did this for mask 0x441 before): retry as exact SID
            sw32(0x800u + 4u * slot, 0);
            sw32(0x800u + 4u * slot, 0x80000000u | kCamSids[n]);
            if (sr32(0x800u + 4u * slot) != (0x80000000u | kCamSids[n])) {
                sw32(0x800u + 4u * slot, 0);
                sw32(0xc00u + 4u * slot, old);
                continue;
            }
            gCamRoutedMask |= (1u << (n + 4u));
        } else {
            gCamRoutedMask |= (1u << n);
        }
        gCamSlots[n] = slot;
        gCamOldS2cr[n] = old;
    }
    IOLog("[OPD2101 cam] SMMU routed mask=0x%x bank=%u new=%d slots=(%u,%u,%u,%u)\n",
          gCamRoutedMask, gCamBank, gCamNewBank ? 1 : 0,
          gCamSlots[0], gCamSlots[1], gCamSlots[2], gCamSlots[3]);
    g.capSmmuSlot = static_cast<int32_t>(gCamSlots[0]);
    g.smmuMatches = __builtin_popcount(gCamRoutedMask & 0x0fu) + __builtin_popcount(gCamRoutedMask & 0xf0u);
    return (gCamBank != 0xffffffffu && gCamRoutedMask) ? 0 : -8;
}

void camUnrouteStreams() {
    if (!gCamSmmu) return;
    for (unsigned n = 0; n < 4u; ++n) {
        if (gCamSlots[n] == 0xffffffffu) continue;
        sw32(0x800u + 4u * gCamSlots[n], 0);
        sw32(0xc00u + 4u * gCamSlots[n], gCamOldS2cr[n]);
        gCamSlots[n] = 0xffffffffu;
    }
    if (gCamNewBank && gCamBank != 0xffffffffu) {
        sw32(cbOffU(gCamBank), 0);
        sw32((1u << gCamSmmuShift) + 0x800u + 4u * gCamBank, gCamOldBank[1]);
        sw32((1u << gCamSmmuShift) + 4u * gCamBank, gCamOldBank[2]);
    }
    gCamBank = 0xffffffffu;
    gCamRoutedMask = 0;
}

// ---- CSID-lite1 + IFE-lite1 helpers (lite offsets; mainline camss-csid-gen2.c / camss-vfe-480.c, T970) ----
volatile uint32_t *gCamCsid = nullptr;
volatile uint32_t *gCamVfe = nullptr;

constexpr uint32_t kCsidBus = 0x1a00u, kCamWm0 = kCsidBus + 0x200u;

void csidIrqClear(volatile uint32_t *d) {
    wr32(d, 0x28, 0x0fffffffu); wr32(d, 0x78, 1); wr32(d, 0x80, 1);
}

bool csidResetOn(volatile uint32_t *d) {
    wr32(d, 0x78, 1); wr32(d, 0x80, 1);
    wr32(d, 0x74, 1);
    wr32(d, 0x10, 0x1eu);
    bool done = false;
    for (unsigned i = 0; i < 50000u && !done; ++i) {
        done = rd32(d, 0x70) & 1u;
        if (!done) IODelay(10);
    }
    wr32(d, 0x74, 0); wr32(d, 0x78, 1); wr32(d, 0x80, 1);
    IOLog("[OPD2101 cam] CSID reset done=%d top_irq=0x%x\n", done ? 1 : 0, rd32(d, 0x70));
    return done;
}

void csidRxConfig(volatile uint32_t *d, unsigned lanes, uint32_t csiphyId, uint32_t dt, uint32_t assign = 0x3210u) {
    wr32(d, 0x24, 0);   // keep CSI2 RX IRQ masked
    wr32(d, 0x100, ((lanes - 1u) << 0) | ((assign & 0xffffu) << 4) | (csiphyId << 20));
    wr32(d, 0x104, 1u | (1u << 6));
    wr32(d, 0x108, 1u | (1u << 1) | ((dt & 0x3fu) << 4));
    csidIrqClear(d);
}

void csidRdiConfig(volatile uint32_t *d, uint32_t dt, bool enable) {
    wr32(d, 0x34, 0);   // keep RDI IRQ masked (polling only; unmasked storms livelock CPUs)
    wr32(d, 0x220, 0);
    wr32(d, 0x200, 1u | (1u << 1) | (1u << 2) | (0xfu << 12) | ((dt & 0x3fu) << 16));
    wr32(d, 0x204, 2u);
    wr32(d, 0x210, 1); wr32(d, 0x20c, 0);
    wr32(d, 0x218, 1); wr32(d, 0x214, 0);
    wr32(d, 0x228, 1); wr32(d, 0x224, 0);
    wr32(d, 0x230, 1); wr32(d, 0x22c, 0);
    wr32(d, 0x208, 0);
    if (enable) {
        wr32(d, 0x208, 1u);
        wr32(d, 0x200, rd32(d, 0x200) | (1u << 31));
    } else {
        wr32(d, 0x208, 0);
        wr32(d, 0x200, 0);
    }
}

void csidTpgConfig(volatile uint32_t *d, bool enable, uint32_t width, uint32_t height) {
    wr32(d, 0x604, (1u << 10) | (4u << 16));   // VC 0, one-shot, finite 4 frames (never infinite)
    wr32(d, 0x608, 0x740u | (0x3ffu << 12));
    wr32(d, 0x60c, 0x12345678u);
    wr32(d, 0x610, (height & 0x1fffu) | ((width & 0x1fffu) << 16));
    wr32(d, 0x614, 0x2bu);
    wr32(d, 0x618, (0u) | (0xBEu << 4) | (0x2u << 16));
    wr32(d, 0x640, 0);
    wr32(d, 0x644, 0);
    const uint32_t ctrl = (enable ? 1u : 0u) | (1u << 1) | (1u << 2) | ((4u - 1u) << 4) | (0x64u << 8) | (0xAu << 20);
    wr32(d, 0x600, ctrl);
}

bool ifeReset(volatile uint32_t *f) {
    wr32(f, 0x28, 1u << 17);
    wr32(f, 0x0c, 1u << 1);
    bool done = false;
    for (unsigned i = 0; i < 1000u && !done; ++i) {
        done = rd32(f, 0x40) & (1u << 17);
        if (!done) IODelay(10);
    }
    wr32(f, 0x34, rd32(f, 0x40)); wr32(f, 0x24, 1);
    IOLog("[OPD2101 cam] IFE-lite reset done=%d irq_st=0x%x\n", done ? 1 : 0, rd32(f, 0x40));
    return done;
}

void camWmConfig(volatile uint32_t *f, uint32_t pa, uint32_t stride, uint32_t lines, bool enable) {
    wr32(f, kCsidBus + 0x08, 0x3ffffffu);
    wr32(f, kCsidBus + 0xdc, 0);
    wr32(f, kCamWm0 + 0x08, stride * lines);
    wr32(f, kCamWm0 + 0x64, 0xf);
    wr32(f, kCamWm0 + 0x0c, 0xffff);
    wr32(f, kCamWm0 + 0x14, stride);
    wr32(f, kCamWm0 + 0x18, 0);
    wr32(f, kCamWm0 + 0x38, 0); wr32(f, kCamWm0 + 0x3c, 1);
    wr32(f, kCamWm0 + 0x30, 0); wr32(f, kCamWm0 + 0x34, 1);
    if (enable) {
        wr32(f, kCamWm0 + 0x04, pa);
        wr32(f, kCamWm0 + 0x00, 1u | (1u << 16));
    } else {
        wr32(f, kCamWm0 + 0x00, 0);
    }
    wr32(f, 0x28, 0);   // top IRQ masked (no handler registered)
    wr32(f, kCsidBus + 0x18, 0);   // bus IRQ masked (polling only)
    if (enable) {
        wr32(f, kCsidBus + 0x20, 0xffffffffu); wr32(f, kCsidBus + 0x30, 1);
        wr32(f, 0x20, 1u << 0);
    }
}

void camWmStop(volatile uint32_t *f) {
    wr32(f, kCamWm0 + 0x00, 0);
    wr32(f, kCsidBus + 0x18, 0);
    wr32(f, 0x28, 0);
}

void camCaptureWorker(bool useSensor, bool readOnly) {
    g.tpgDone = 0; g.tpgChanged = 0; g.capDone = 0; g.capChanged = 0;
    volatile uint32_t *camcc = nullptr;
    IOMemoryMap *mCc = mapPhys(kCamCcBase, 0x10000u, &camcc);
    IOMemoryMap *mVfe = mapPhys(kVfeLite1Base, 0x2200u, &gCamVfe);
    gCamCsid = (gCamVfe != nullptr) ? (gCamVfe + kCsidLite1Off / 4u) : nullptr;
    if (!mCc || !camcc || !mVfe || !gCamVfe) {
        IOLog("[OPD2101 cam] capture: mmio map failed\n");
        if (mCc) mCc->release();
        if (mVfe) mVfe->release();
        return;
    }

    if (g.stage == 0) {
        // PM8008 rails power CAMSS (camss-supply): never touch CAMCC/VFE before cam.probe has run.
        opd2101_cam_probe();
        for (unsigned i = 0; i < 100u && g.stage == 0; ++i) IOSleep(50);
        IOLog("[OPD2101 cam] auto cam.probe: stage=%u\n", g.stage);
    }
    if (g.stage == 0) {
        IOLog("[OPD2101 cam] capture: camera power not ready (cam.probe failed), abort\n");
        camMark("capture_no_power");
        mVfe->release(); mCc->release();
        gCamVfe = nullptr; gCamCsid = nullptr;
        return;
    }
    const bool clkOk = camEnableCaptureClocks(camcc);
    IOLog("[OPD2101 cam] capture clocks ok=%d clkmask=0x%x vfe_hw=0x%08x csid_hw=0x%08x\n",
          clkOk ? 1 : 0, g.capClkMask, rd32(gCamVfe, 0), rd32(gCamCsid, 0));
    camMark("capture_clocks_done");

    if (readOnly) {
        IOLog("[OPD2101 cam] cam.tpg.ro done (read-only: clocks + MMIO read only, no DMA)\n");
        mVfe->release();
        mCc->release();
        gCamVfe = nullptr; gCamCsid = nullptr;
        return;
    }

    // 512 KiB pageable buffer (scattered physical pages) mapped via our Stage-1 SMMU domain -> one contiguous IOVA.
    IOBufferMemoryDescriptor *fbMem = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPageable),
        kCamFrameBytes, 4096u);
    uint8_t *fbVa = nullptr;
    uint32_t fbBytes = kCamFrameBytes;
    uint32_t fbIova = 0, mapBytes = 0;
    if (fbMem && fbMem->prepare() == kIOReturnSuccess) {
        fbVa = static_cast<uint8_t *>(fbMem->getBytesNoCopy());
    }
    IOLog("[OPD2101 cam] capture pageable fb va=%p bytes=%u\n", fbVa, fbBytes);
    if (!fbVa) {
        IOLog("[OPD2101 cam] capture: pageable fb alloc failed\n");
        camMark("capture_no_fb");
        if (fbMem) fbMem->release();
        mVfe->release(); mCc->release();
        gCamVfe = nullptr; gCamCsid = nullptr;
        return;
    }
    memset(fbVa, 0xA5, fbBytes);
    for (uint32_t off = 0; off < fbBytes; off += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(fbVa + off) : "memory");
    }
    barrier();

    camWmStop(gCamVfe);
    csidRdiConfig(gCamCsid, 0x2b, false);

    const int s1InitRc = opd2101_cam_smmu_init();
    IOLog("[OPD2101 cam] S1 init rc=%d\n", s1InitRc);
    camMark("capture_smmu_init_done");
    int mapRc = -1;
    if (s1InitRc == 0) {
        mapRc = opd2101_cam_smmu_map(fbMem, fbBytes, &fbIova, &mapBytes);
        IOLog("[OPD2101 cam] S1 map fb rc=%d iova=0x%x mapBytes=%u\n", mapRc, fbIova, mapBytes);
    }
    if (mapRc != 0 || !fbIova) {
        IOLog("[OPD2101 cam] capture: S1 map failed, abort\n");
        camMark("capture_no_iova");
        if (fbMem) { fbMem->complete(); fbMem->release(); }
        mVfe->release(); mCc->release();
        gCamVfe = nullptr; gCamCsid = nullptr;
        return;
    }

    const bool rOn = csidResetOn(gCamCsid);
    csidRxConfig(gCamCsid, 4, 3, 0x2b);
    const bool ifeOk = ifeReset(gCamVfe);
    IOLog("[OPD2101 cam] capture resets: csid=%d ife=%d\n", rOn ? 1 : 0, ifeOk ? 1 : 0);
    camMark("capture_resets_done");

    const uint32_t kWidth = 640u;
    const uint32_t kStride = 640u * 5u / 4u;   // RAW10 800 B/line
    uint32_t kHeight = fbBytes / kStride;
    if (kHeight > 480u) kHeight = 480u;
    if (kHeight < 32u) kHeight = 32u;

    camWmConfig(gCamVfe, fbIova, kStride, kHeight, true);
    csidRdiConfig(gCamCsid, 0x2b, true);
    // SCR0 is at SMMU+0x0; GFRE=bit1 (0x2), GFIE=bit2 (0x4). Mask GFIE (no global fault IRQ storm)
    // while leaving GFRE on so FSR/GFSYNR still record the faulting stream.
    uint32_t smmuScr0Orig = 0, scr0After = 0, gsFsr = 0, gsSynr0 = 0, gsSynr1 = 0;
    volatile uint32_t *smmuG = nullptr;
    IOMemoryMap *mSmmuG = mapPhys(kAppsSmmuBase, 0x10000u, &smmuG);
    if (smmuG) {
        smmuScr0Orig = rd32(smmuG, 0x0u);
        wr32(smmuG, 0x0u, smmuScr0Orig & ~0x4u);
    }
    camMark("capture_wm_rdi_armed");
    csidTpgConfig(gCamCsid, true, kWidth, kHeight);
    IOLog("[OPD2101 cam] capture: TPG + WM0 armed (iova=0x%x stride=%u lines=%u), wait 500ms\n",
          fbIova, kStride, kHeight);
    camMark("capture_tpg_armed");
    IOSleep(500);
    camMark("capture_tpg_waited");

    const uint32_t wmIrq = rd32(gCamVfe, kCsidBus + 0x28);
    const uint32_t csidRdiSt = rd32(gCamCsid, 0x30);
    const uint32_t csidPkt = rd32(gCamCsid, 0x160);
    const uint32_t csidTopIrq = rd32(gCamCsid, 0x70);
    csidTpgConfig(gCamCsid, false, kWidth, kHeight);
    csidRdiConfig(gCamCsid, 0x2b, false);
    camWmStop(gCamVfe);
    if (smmuG) {
        gsFsr = rd32(smmuG, 0x48u);
        gsSynr0 = rd32(smmuG, 0x68u);
        gsSynr1 = rd32(smmuG, 0x6cu);
        scr0After = rd32(smmuG, 0x0u);
        wr32(smmuG, 0x48u, gsFsr);
        wr32(smmuG, 0x0u, smmuScr0Orig);
        mSmmuG->release();
        mSmmuG = nullptr;
    }
    IOLog("[OPD2101 cam] SMMU global: fsr=0x%x synr0=0x%x synr1=0x%x scr0=0x%x(orig 0x%x)\n",
          gsFsr, gsSynr0, gsSynr1, scr0After, smmuScr0Orig);
    IOSleep(20);

    uint32_t cbFsr = 0, cbFar = 0;
    opd2101_cam_smmu_read_fsr(&cbFsr, &cbFar);
    for (uint32_t off = 0; off < fbBytes; off += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(fbVa + off) : "memory");
    }
    barrier();
    uint32_t changed = 0, firstOff = 0xffffffffu;
    uint8_t sample[8] = {};
    for (uint32_t i = 0; i < fbBytes; ++i) {
        if (fbVa[i] != 0xA5u) {
            if (firstOff == 0xffffffffu) firstOff = i;
            ++changed;
        }
    }
    memcpy(sample, fbVa, 8u);
    g.tpgDone = 1u;
    g.tpgChanged = changed;
    IOLog("[OPD2101 cam] TPG result: changed=%u/%u firstOff=0x%x sample=%02x %02x %02x %02x %02x %02x %02x %02x wm_irq=0x%x csid_rdi_st=0x%x csid_pkt=%u top_irq=0x%x cb_fsr=0x%x cb_far=0x%x\n",
          changed, fbBytes, firstOff, sample[0], sample[1], sample[2], sample[3],
          sample[4], sample[5], sample[6], sample[7], wmIrq, csidRdiSt, csidPkt, csidTopIrq, cbFsr, cbFar);
    camMark("capture_done");

    opd2101_cam_smmu_unmap(fbIova, mapBytes);
    if (fbMem) { fbMem->complete(); fbMem->release(); }
    mVfe->release();
    mCc->release();
    gCamVfe = nullptr; gCamCsid = nullptr;
}

void camTpgThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 cam-tpg");
    camCaptureWorker(false, false);
    __atomic_store_n(&gCapBusy, 0u, __ATOMIC_RELEASE);
}

void camTpgRoThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 cam-tpgro");
    camCaptureWorker(false, true);
    __atomic_store_n(&gCapBusy, 0u, __ATOMIC_RELEASE);
}


// ---- v145: HI846 front camera real capture (CCI1 @ 0xac50000, CSIPHY3 @ 0xac70000, CSID-lite1 + IFE-lite1 WM0) ----
struct Hi846Reg { uint16_t addr; uint16_t val; };
static const Hi846Reg kHi846Init2Lane[] = {
    {0x0a00u,0x0000u}, {0x2000u,0x100au}, {0x2002u,0x00ffu}, {0x2004u,0x0007u}, {0x2006u,0x3fffu}, {0x2008u,0x3fffu},
    {0x200au,0xc216u}, {0x200cu,0x1292u}, {0x200eu,0xc01au}, {0x2010u,0x403du}, {0x2012u,0x000eu}, {0x2014u,0x403eu},
    {0x2016u,0x0b80u}, {0x2018u,0x403fu}, {0x201au,0x82aeu}, {0x201cu,0x1292u}, {0x201eu,0xc00cu}, {0x2020u,0x4130u},
    {0x2022u,0x43e2u}, {0x2024u,0x0180u}, {0x2026u,0x4130u}, {0x2028u,0x7400u}, {0x202au,0x5000u}, {0x202cu,0x0253u},
    {0x202eu,0x0ad1u}, {0x2030u,0x2360u}, {0x2032u,0x0009u}, {0x2034u,0x5020u}, {0x2036u,0x000bu}, {0x2038u,0x0002u},
    {0x203au,0x0044u}, {0x203cu,0x0016u}, {0x203eu,0x1792u}, {0x2040u,0x7002u}, {0x2042u,0x154fu}, {0x2044u,0x00d5u},
    {0x2046u,0x000bu}, {0x2048u,0x0019u}, {0x204au,0x1698u}, {0x204cu,0x000eu}, {0x204eu,0x099au}, {0x2050u,0x0058u},
    {0x2052u,0x7000u}, {0x2054u,0x1799u}, {0x2056u,0x0310u}, {0x2058u,0x03c3u}, {0x205au,0x004cu}, {0x205cu,0x064au},
    {0x205eu,0x0001u}, {0x2060u,0x0007u}, {0x2062u,0x0bc7u}, {0x2064u,0x0055u}, {0x2066u,0x7000u}, {0x2068u,0x1550u},
    {0x206au,0x158au}, {0x206cu,0x0004u}, {0x206eu,0x1488u}, {0x2070u,0x7010u}, {0x2072u,0x1508u}, {0x2074u,0x0004u},
    {0x2076u,0x0016u}, {0x2078u,0x03d5u}, {0x207au,0x0055u}, {0x207cu,0x08cau}, {0x207eu,0x2019u}, {0x2080u,0x0007u},
    {0x2082u,0x7057u}, {0x2084u,0x0fc7u}, {0x2086u,0x5041u}, {0x2088u,0x12c8u}, {0x208au,0x5060u}, {0x208cu,0x5080u},
    {0x208eu,0x2084u}, {0x2090u,0x12c8u}, {0x2092u,0x7800u}, {0x2094u,0x0802u}, {0x2096u,0x040fu}, {0x2098u,0x1007u},
    {0x209au,0x0803u}, {0x209cu,0x080bu}, {0x209eu,0x3803u}, {0x20a0u,0x0807u}, {0x20a2u,0x0404u}, {0x20a4u,0x0400u},
    {0x20a6u,0xffffu}, {0x20a8u,0xf0b2u}, {0x20aau,0xffefu}, {0x20acu,0x0a84u}, {0x20aeu,0x1292u}, {0x20b0u,0xc02eu},
    {0x20b2u,0x4130u}, {0x23feu,0xc056u}, {0x3232u,0xfc0cu}, {0x3236u,0xfc22u}, {0x3248u,0xfca8u}, {0x326au,0x8302u},
    {0x326cu,0x830au}, {0x326eu,0x0000u}, {0x32cau,0xfc28u}, {0x32ccu,0xc3bcu}, {0x32ceu,0xc34cu}, {0x32d0u,0xc35au},
    {0x32d2u,0xc368u}, {0x32d4u,0xc376u}, {0x32d6u,0xc3c2u}, {0x32d8u,0xc3e6u}, {0x32dau,0x0003u}, {0x32dcu,0x0003u},
    {0x32deu,0x00c7u}, {0x32e0u,0x0031u}, {0x32e2u,0x0031u}, {0x32e4u,0x0031u}, {0x32e6u,0xfc28u}, {0x32e8u,0xc3bcu},
    {0x32eau,0xc384u}, {0x32ecu,0xc392u}, {0x32eeu,0xc3a0u}, {0x32f0u,0xc3aeu}, {0x32f2u,0xc3c4u}, {0x32f4u,0xc3e6u},
    {0x32f6u,0x0003u}, {0x32f8u,0x0003u}, {0x32fau,0x00c7u}, {0x32fcu,0x0031u}, {0x32feu,0x0031u}, {0x3300u,0x0031u},
    {0x3302u,0x82cau}, {0x3304u,0xc164u}, {0x3306u,0x82e6u}, {0x3308u,0xc19cu}, {0x330au,0x001fu}, {0x330cu,0x001au},
    {0x330eu,0x0034u}, {0x3310u,0x0000u}, {0x3312u,0x0000u}, {0x3314u,0xfc94u}, {0x3316u,0xc3d8u}, {0x0a00u,0x0000u},
    {0x0e04u,0x0012u}, {0x002eu,0x1111u}, {0x0032u,0x1111u}, {0x0022u,0x0008u}, {0x0026u,0x0040u}, {0x0028u,0x0017u},
    {0x002cu,0x09cfu}, {0x005cu,0x2101u}, {0x0006u,0x09deu}, {0x0008u,0x0ed8u}, {0x000eu,0x0100u}, {0x000cu,0x0022u},
    {0x0a22u,0x0000u}, {0x0a24u,0x0000u}, {0x0804u,0x0000u}, {0x0a12u,0x0cc0u}, {0x0a14u,0x0990u}, {0x0074u,0x09d8u},
    {0x0077u,0x0000u}, {0x0046u,0x0000u}, {0x051eu,0x0000u}, {0x0200u,0x0400u}, {0x0a1au,0x0c00u}, {0x0a0cu,0x0010u},
    {0x0a1eu,0x0ccfu}, {0x0402u,0x0110u}, {0x0404u,0x00f4u}, {0x0408u,0x0000u}, {0x0410u,0x008du}, {0x0412u,0x011au},
    {0x0414u,0x864cu}, {0x021cu,0x0003u}, {0x021eu,0x0235u}, {0x0c00u,0x9150u}, {0x0c06u,0x0021u}, {0x0c10u,0x0040u},
    {0x0c12u,0x0040u}, {0x0c14u,0x0040u}, {0x0c16u,0x0040u}, {0x0a02u,0x0100u}, {0x0a04u,0x014au}, {0x0418u,0x0000u},
    {0x012au,0x03b4u}, {0x0120u,0x0046u}, {0x0122u,0x0376u}, {0x0b02u,0xe04du}, {0x0b10u,0x6821u}, {0x0b12u,0x0120u},
    {0x0b14u,0x0001u}, {0x2008u,0x38fdu}, {0x326eu,0x0000u}, {0x0900u,0x0320u}, {0x0902u,0xc31au}, {0x0914u,0xc109u},
    {0x0916u,0x061au}, {0x0918u,0x0306u}, {0x091au,0x0b09u}, {0x091cu,0x0c07u}, {0x091eu,0x0a00u}, {0x090cu,0x042au},
    {0x090eu,0x006bu}, {0x0954u,0x0089u}, {0x0956u,0x0000u}, {0x0958u,0xca00u}, {0x095au,0x9240u}, {0x0f08u,0x2f04u},
    {0x0f30u,0x001fu}, {0x0f36u,0x001fu}, {0x0f04u,0x3a00u}, {0x0f32u,0x025au}, {0x0f38u,0x025au}, {0x0f2au,0x0024u},
    {0x006au,0x0100u}, {0x004cu,0x0100u},
};
static const Hi846Reg kHi846Mode640x480[] = {
    {0x0a00u,0x0000u}, {0x002eu,0x7711u}, {0x0032u,0x7711u}, {0x0026u,0x0148u}, {0x002cu,0x08c7u}, {0x005cu,0x4404u},
    {0x0006u,0x0277u}, {0x0008u,0x0ed8u}, {0x000cu,0x0322u}, {0x0a22u,0x0200u}, {0x0a24u,0x0000u}, {0x0804u,0x0058u},
    {0x0a12u,0x0280u}, {0x0a14u,0x01e0u}, {0x021cu,0x0003u}, {0x021eu,0x0235u}, {0x0a04u,0x016au}, {0x0418u,0x0210u},
    {0x0b02u,0xe04du}, {0x0b10u,0x7021u}, {0x0b12u,0x0120u}, {0x0b14u,0x0001u}, {0x2008u,0x38fdu}, {0x326eu,0x0000u},
};
static const Hi846Reg kHi846Mipi640x480_2Lane[] = {
    {0x0900u,0x0300u}, {0x0902u,0x4319u}, {0x0914u,0xc105u}, {0x0916u,0x030cu}, {0x0918u,0x0304u}, {0x091au,0x0708u},
    {0x091cu,0x0b04u}, {0x091eu,0x0500u}, {0x090cu,0x0208u}, {0x090eu,0x009au}, {0x0954u,0x0089u}, {0x0956u,0x0000u},
    {0x0958u,0xca80u}, {0x095au,0x9240u}, {0x0f2au,0x4924u}, {0x004cu,0x0100u},
};

bool cciWriteReg8(volatile uint32_t *cci, uint8_t sid7, uint16_t reg16, uint8_t val) {
    const uint32_t hi = (reg16 >> 8) & 0xffu;
    const uint32_t lo = reg16 & 0xffu;
    wr32(cci, kCciM0Q0LoadData, 1u | (static_cast<uint32_t>(sid7 & 0x7fu) << 4));
    wr32(cci, kCciM0Q0LoadData, 9u | (3u << 4) | (hi << 8) | (lo << 16) | (static_cast<uint32_t>(val) << 24));
    wr32(cci, kCciM0Q0LoadData, 8u | (1u << 8));
    return cciRunQueue(cci, 0u, kCciIrqQ0Report, nullptr);
}

bool cciWriteReg16(volatile uint32_t *cci, uint8_t sid7, uint16_t reg16, uint16_t val16) {
    const uint32_t rhi = (reg16 >> 8) & 0xffu;
    const uint32_t rlo = reg16 & 0xffu;
    const uint32_t vhi = (val16 >> 8) & 0xffu;
    const uint32_t vlo = val16 & 0xffu;
    wr32(cci, kCciM0Q0LoadData, 1u | (static_cast<uint32_t>(sid7 & 0x7fu) << 4));
    wr32(cci, kCciM0Q0LoadData, 9u | (4u << 4) | (rhi << 8) | (rlo << 16) | (vhi << 24));
    wr32(cci, kCciM0Q0LoadData, vlo);
    wr32(cci, kCciM0Q0LoadData, 8u | (1u << 8));
    return cciRunQueue(cci, 0u, kCciIrqQ0Report, nullptr);
}

void camPhyLane(volatile uint32_t *p, uint32_t b, uint32_t aux, bool clock, uint32_t settle) {
    wr32(p, b + 0x30u, 0x00u);
    wr32(p, aux + 0x0u, 0x05u); wr32(p, aux + 0x8u, 0x10u); wr32(p, aux + 0x4u, 0x00u); wr32(p, aux + 0x4u, 0x07u);
    wr32(p, b + 0x04u, 0x0cu); wr32(p, b + 0x2cu, 0x01u); wr32(p, b + 0x34u, 0x07u); wr32(p, b + 0x10u, 0x02u);
    wr32(p, b + 0x1cu, 0x08u); wr32(p, b + 0x3cu, 0xb8u); wr32(p, b + 0x08u, settle & 0xffu);
    if (clock) {
        wr32(p, b + 0x00u, 0x80u); wr32(p, b + 0x0cu, 0xa5u); wr32(p, b + 0x38u, 0x1fu); wr32(p, b + 0x14u, 0x60u); wr32(p, b + 0x28u, 0x04u);
    } else {
        wr32(p, b + 0x00u, 0x8du); wr32(p, b + 0x38u, 0xfeu); wr32(p, b + 0x14u, 0x60u);
    }
    wr32(p, 0x800u, 0x02u); wr32(p, 0x884u, 0x01u);
}

void camCsiphy3On(volatile uint32_t *p, unsigned lanes, uint32_t settle) {
    static const uint32_t kBase[4] = {0x000u, 0x200u, 0x400u, 0x600u};
    static const uint32_t kAux[4]  = {0x900u, 0xa00u, 0xb00u, 0xc00u};
    wr32(p, 0x800u, 1u); IOSleep(6); wr32(p, 0x800u, 0u);
    uint32_t enable = 0x80u;
    for (unsigned i = 0; i < lanes && i < 4u; ++i) enable |= 1u << (2u * i);
    wr32(p, 0x814u, enable);
    wr32(p, 0x818u, 1u);
    wr32(p, 0x81cu, 2u);
    wr32(p, 0x800u, 0u);
    for (unsigned i = 0; i < 4u; ++i) camPhyLane(p, kBase[i], kAux[i], false, settle);
    camPhyLane(p, 0x700u, 0xc80u, true, settle);
    for (unsigned n = 11u; n < 22u; ++n) wr32(p, 0x800u + 4u * n, 0u);
}

void camCsiphy3Off(volatile uint32_t *p) {
    wr32(p, 0x814u, 0u);
    wr32(p, 0x818u, 0u);
}

static uint32_t gCapSettle = 0x20u;
static uint32_t gCapAssign = 0x3210u;
static uint32_t gCapLanes = 2u;
static char gCapResult[512] = {};

void camCaptureHi846(uint32_t settle, uint32_t assign, uint32_t lanes) {
    g.capDone = 0; g.capChanged = 0;
    if (lanes < 1u || lanes > 4u) lanes = 2u;
    if (g.stage == 0) {
        opd2101_cam_probe();
        for (unsigned i = 0; i < 100u && g.stage == 0; ++i) IOSleep(50);
    }
    if (g.stage == 0) {
        snprintf(gCapResult, sizeof(gCapResult), "CAP(HI846) fail: no power (cam.probe failed)");
        IOLog("[OPD2101 cam] cap: no power (cam.probe failed)\n");
        return;
    }
    volatile uint32_t *camcc = nullptr, *vfe = nullptr, *phy3 = nullptr, *cci1 = nullptr;
    IOMemoryMap *mCc = mapPhys(kCamCcBase, 0x10000u, &camcc);
    IOMemoryMap *mVfe = mapPhys(kVfeLite1Base, 0x2200u, &vfe);
    IOMemoryMap *mPhy = mapPhys(kCsiphy3Base, 0x2000u, &phy3);
    IOMemoryMap *mCci = mapPhys(kCamCci1Base, 0x1000u, &cci1);
    if (!mCc || !camcc || !mVfe || !vfe || !mPhy || !phy3 || !mCci || !cci1) {
        snprintf(gCapResult, sizeof(gCapResult), "CAP(HI846) fail: mmio map failed");
        IOLog("[OPD2101 cam] cap: mmio map failed\n");
        if (mCci) mCci->release();
        if (mPhy) mPhy->release();
        if (mVfe) mVfe->release();
        if (mCc) mCc->release();
        return;
    }
    volatile uint32_t *csid = vfe + kCsidLite1Off / 4u;
    (void)camEnableCaptureClocks(camcc);

    IOBufferMemoryDescriptor *fbMem = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPageable),
        kCamFrameBytes, 4096u);
    uint8_t *fbVa = (fbMem && fbMem->prepare() == kIOReturnSuccess) ? static_cast<uint8_t *>(fbMem->getBytesNoCopy()) : nullptr;
    if (!fbVa) {
        snprintf(gCapResult, sizeof(gCapResult), "CAP(HI846) fail: fb alloc failed");
        IOLog("[OPD2101 cam] cap: fb alloc failed\n");
        if (fbMem) fbMem->release();
        mCci->release(); mPhy->release(); mVfe->release(); mCc->release();
        return;
    }
    memset(fbVa, 0xA5, kCamFrameBytes);
    for (uint32_t off = 0; off < kCamFrameBytes; off += 64u) __asm__ volatile("dc civac, %0" :: "r"(fbVa + off) : "memory");
    barrier();

    uint32_t fbIova = 0, mapBytes = 0;
    if (opd2101_cam_smmu_init() != 0 || opd2101_cam_smmu_map(fbMem, kCamFrameBytes, &fbIova, &mapBytes) != 0 || !fbIova) {
        snprintf(gCapResult, sizeof(gCapResult), "CAP(HI846) fail: S1 smmu map failed");
        IOLog("[OPD2101 cam] cap: S1 smmu map failed\n");
        fbMem->complete(); fbMem->release();
        mCci->release(); mPhy->release(); mVfe->release(); mCc->release();
        return;
    }

    camWmStop(vfe);
    csidRdiConfig(csid, 0x2bu, false);
    camCsiphy3On(phy3, lanes, settle);
    (void)csidResetOn(csid);
    csidRxConfig(csid, lanes, 3u, 0x2bu, assign);
    (void)ifeReset(vfe);
    camWmConfig(vfe, fbIova, 800u, 480u, true);
    csidRdiConfig(csid, 0x2bu, true);

    uint32_t smmuScr0Orig = 0, gsFsr = 0;
    volatile uint32_t *smmuG = nullptr;
    IOMemoryMap *mSmmuG = mapPhys(kAppsSmmuBase, 0x10000u, &smmuG);
    if (smmuG) {
        smmuScr0Orig = rd32(smmuG, 0x0u);
        wr32(smmuG, 0x0u, smmuScr0Orig & ~0x4u);
    }

    const uint8_t sid7 = 0x20u;
    (void)cciInitMaster0(cci1);
    unsigned okRegs = 0, failRegs = 0;
    auto writeTbl = [&](const Hi846Reg *tbl, size_t n) {
        for (size_t i = 0; i < n; ++i) {
            if (cciWriteReg16(cci1, sid7, tbl[i].addr, tbl[i].val)) ++okRegs;
            else { ++failRegs; if (failRegs >= 8u) break; }
        }
    };
    writeTbl(kHi846Init2Lane, sizeof(kHi846Init2Lane) / sizeof(kHi846Init2Lane[0]));
    if (failRegs < 8u) writeTbl(kHi846Mode640x480, sizeof(kHi846Mode640x480) / sizeof(kHi846Mode640x480[0]));
    if (failRegs < 8u) writeTbl(kHi846Mipi640x480_2Lane, sizeof(kHi846Mipi640x480_2Lane) / sizeof(kHi846Mipi640x480_2Lane[0]));
    // Initial auto-exposure seed: FLL=0x0600, exposure=0x0500, analog gain=0x40 (5x)
    uint32_t aeExp = 0x0500u;
    uint8_t aeGain = 0x40u;
    if (failRegs < 8u) {
        (void)cciWriteReg16(cci1, sid7, 0x0006u, 0x0600u);
        (void)cciWriteReg16(cci1, sid7, 0x0074u, static_cast<uint16_t>(aeExp));
        (void)cciWriteReg8(cci1, sid7, 0x0077u, aeGain);
    }
    const bool streamOnOk = (failRegs < 8u) && cciWriteReg8(cci1, sid7, 0x0a00u, 0x01u);

    uint32_t wmIrq = 0;
    for (unsigned i = 0; i < 50u; ++i) {
        IOSleep(10);
        wmIrq |= rd32(vfe, kCsidBus + 0x28u);
        if (wmIrq & (1u << 4)) break;
    }

    auto measureStats = [&](uint32_t &changed, uint32_t &nonZero, uint32_t &minVal, uint32_t &maxVal, uint32_t &meanVal) {
        for (uint32_t off = 0; off < kCamFrameBytes; off += 64u) __asm__ volatile("dc civac, %0" :: "r"(fbVa + off) : "memory");
        barrier();
        changed = 0; nonZero = 0; minVal = 255u; maxVal = 0u;
        uint64_t sumVal = 0;
        for (uint32_t i = 0; i < kCamFrameBytes; ++i) {
            const uint8_t b = fbVa[i];
            if (b != 0xA5u) ++changed;
            if (b != 0u) ++nonZero;
            if (b < minVal) minVal = b;
            if (b > maxVal) maxVal = b;
            sumVal += b;
        }
        meanVal = static_cast<uint32_t>(sumVal / kCamFrameBytes);
    };

    uint32_t changed = 0, nonZero = 0, minVal = 255u, maxVal = 0u, meanVal = 0;
    measureStats(changed, nonZero, minVal, maxVal, meanVal);
    // Up to 2 simple AE iterations if we got a full frame that is too dark or blown out
    for (unsigned iter = 0; iter < 2u && streamOnOk && changed > 100000u && (meanVal < 45u || meanVal > 190u); ++iter) {
        if (meanVal < 45u) {
            aeExp = 0x0900u;
            uint32_t ng = static_cast<uint32_t>(aeGain) * 2u;
            aeGain = static_cast<uint8_t>(ng > 0xe0u ? 0xe0u : ng);
            (void)cciWriteReg16(cci1, sid7, 0x0006u, 0x0920u);
        } else {
            aeExp = (aeExp > 0x0100u) ? (aeExp / 2u) : 0x0080u;
            aeGain = (aeGain > 0x10u) ? static_cast<uint8_t>(aeGain / 2u) : 0x08u;
        }
        (void)cciWriteReg16(cci1, sid7, 0x0074u, static_cast<uint16_t>(aeExp));
        (void)cciWriteReg8(cci1, sid7, 0x0077u, aeGain);
        IOSleep(150);
        wr32(vfe, kCsidBus + 0x20u, 0xffffffffu);
        wr32(vfe, kCsidBus + 0x30u, 1u);
        for (unsigned i = 0; i < 30u; ++i) {
            IOSleep(10);
            if (rd32(vfe, kCsidBus + 0x28u) & (1u << 4)) break;
        }
        measureStats(changed, nonZero, minVal, maxVal, meanVal);
    }

    const uint32_t csidRxSt = rd32(csid, 0x20u);
    const uint32_t csidRdiSt = rd32(csid, 0x30u);
    const uint32_t csidShort = rd32(csid, 0x128u);
    const uint32_t csidLong = rd32(csid, 0x130u);
    const uint32_t csidPkt = rd32(csid, 0x160u);
    const uint32_t csidEcc = rd32(csid, 0x164u);
    const uint32_t csidCrc = rd32(csid, 0x168u);
    const uint32_t csidMeas = rd32(csid, 0x278u);
    const uint32_t csidTop = rd32(csid, 0x70u);

    (void)cciWriteReg8(cci1, sid7, 0x0a00u, 0x00u);
    csidRdiConfig(csid, 0x2bu, false);
    camWmStop(vfe);
    camCsiphy3Off(phy3);
    if (smmuG) {
        gsFsr = rd32(smmuG, 0x48u);
        wr32(smmuG, 0x48u, gsFsr);
        wr32(smmuG, 0x0u, smmuScr0Orig);
        mSmmuG->release();
    }
    uint32_t cbFsr = 0, cbFar = 0;
    opd2101_cam_smmu_read_fsr(&cbFsr, &cbFar);

    measureStats(changed, nonZero, minVal, maxVal, meanVal);
    uint64_t bSum[4] = {};
    uint32_t bCnt[4] = {};
    for (uint32_t y = 0; y < 480u; ++y) {
        for (uint32_t x = 0; x < 640u; ++x) {
            const uint32_t bo = y * 800u + (x / 4u) * 5u + (x % 4u);
            if (bo >= kCamFrameBytes) continue;
            const unsigned idx = ((y & 1u) << 1) | (x & 1u);
            bSum[idx] += fbVa[bo];
            ++bCnt[idx];
        }
    }
    const uint32_t b00 = bCnt[0] ? static_cast<uint32_t>(bSum[0] / bCnt[0]) : 0u;
    const uint32_t b01 = bCnt[1] ? static_cast<uint32_t>(bSum[1] / bCnt[1]) : 0u;
    const uint32_t b10 = bCnt[2] ? static_cast<uint32_t>(bSum[2] / bCnt[2]) : 0u;
    const uint32_t b11 = bCnt[3] ? static_cast<uint32_t>(bSum[3] / bCnt[3]) : 0u;
    if (changed > 0u && &j716f_vfs_put) {
        // Save a compact 64x48 grayscale preview (3072 B) from RAW10 (800 B/line, top 8 bits per pixel).
        static uint8_t preview[64 * 48];
        for (uint32_t py = 0; py < 48u; ++py) {
            const uint32_t sy = py * 10u;
            for (uint32_t px = 0; px < 64u; ++px) {
                const uint32_t sx = px * 10u;
                const uint32_t byteOff = sy * 800u + (sx / 4u) * 5u + (sx % 4u);
                preview[py * 64u + px] = (byteOff < kCamFrameBytes) ? fbVa[byteOff] : 0u;
            }
        }
        char b64[256], arg[360], out[128];
        for (uint32_t off = 0; off < sizeof(preview); off += 96u) {
            uint32_t n = static_cast<uint32_t>(sizeof(preview)) - off;
            if (n > 96u) n = 96u;
            camB64(preview + off, n, b64);
            snprintf(arg, sizeof(arg), "/private/var/mobile/hi846_preview.bin %u %s", off, b64);
            out[0] = '\0';
            (void)j716f_vfs_put(arg, out, sizeof(out));
        }
    }
    g.capDone = 1u;
    g.capChanged = changed;
    snprintf(gCapResult, sizeof(gCapResult),
             "CAP(HI846) cfg=(0x%x,0x%x,%u) ae=(0x%x,0x%x) regs=(%u,%u) st=%d pkt=%u ecc=0x%x crc=%u "
             "sh=%u lg=%u rx=0x%x rdi=0x%x meas=0x%x wm=0x%x top=0x%x chg=%u/%u "
             "px=(%u..%u,avg=%u,nz=%u) bayer=(%u,%u,%u,%u) fsr=(0x%x,0x%x,0x%x) s=%02x%02x%02x%02x",
             settle, assign, lanes, aeExp, aeGain, okRegs, failRegs, streamOnOk ? 1 : 0, csidPkt, csidEcc, csidCrc,
             csidShort, csidLong, csidRxSt, csidRdiSt, csidMeas, wmIrq, csidTop, changed, kCamFrameBytes,
             minVal, maxVal, meanVal, nonZero, b00, b01, b10, b11, gsFsr, cbFsr, cbFar, fbVa[0], fbVa[1], fbVa[2], fbVa[3]);
    IOLog("[OPD2101 cam] %s\n", gCapResult);

    opd2101_cam_smmu_unmap(fbIova, mapBytes);
    fbMem->complete(); fbMem->release();
    mCci->release(); mPhy->release(); mVfe->release(); mCc->release();
}

void camCapThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 cam-cap");
    camCaptureHi846(gCapSettle, gCapAssign, gCapLanes);
    __atomic_store_n(&gCapBusy, 0u, __ATOMIC_RELEASE);
}

extern "C" void opd2101_cam_stream_thread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 cam-stream");
    Opd2101CameraControl *ctl = gCamCtrl;
    IOBufferMemoryDescriptor *framesDesc = gCamFramesDesc;
    if (!ctl || !framesDesc) {
        __atomic_store_n(&gCamStreamBusy, 0u, __ATOMIC_RELEASE);
        return;
    }
    if (g.stage == 0) {
        opd2101_cam_probe();
        for (unsigned i = 0; i < 100u && g.stage == 0; ++i) IOSleep(50);
    }
    if (g.stage == 0) {
        ctl->error = -1;
        ctl->state = Opd2101CameraFailed;
        IOLog("[OPD2101 cam] stream: no power (g.stage=0)\n");
        __atomic_store_n(&gCamStreamBusy, 0u, __ATOMIC_RELEASE);
        return;
    }
    volatile uint32_t *camcc = nullptr, *vfe = nullptr, *phy3 = nullptr, *cci1 = nullptr;
    IOMemoryMap *mCc = mapPhys(kCamCcBase, 0x10000u, &camcc);
    IOMemoryMap *mVfe = mapPhys(kVfeLite1Base, 0x2200u, &vfe);
    IOMemoryMap *mPhy = mapPhys(kCsiphy3Base, 0x2000u, &phy3);
    IOMemoryMap *mCci = mapPhys(kCamCci1Base, 0x1000u, &cci1);
    if (!mCc || !camcc || !mVfe || !vfe || !mPhy || !phy3 || !mCci || !cci1) {
        if (mCci) mCci->release();
        if (mPhy) mPhy->release();
        if (mVfe) mVfe->release();
        if (mCc) mCc->release();
        ctl->error = -12;
        ctl->state = Opd2101CameraFailed;
        __atomic_store_n(&gCamStreamBusy, 0u, __ATOMIC_RELEASE);
        return;
    }
    const uint32_t totalBytes = 2u * kCamSvcFrameBytes;
    if (framesDesc->prepare() != kIOReturnSuccess) {
        mCci->release(); mPhy->release(); mVfe->release(); mCc->release();
        ctl->error = -13;
        ctl->state = Opd2101CameraFailed;
        __atomic_store_n(&gCamStreamBusy, 0u, __ATOMIC_RELEASE);
        return;
    }
    uint8_t *framesVa = static_cast<uint8_t *>(framesDesc->getBytesNoCopy());
    uint32_t baseIova = 0, mapBytes = 0;
    if (!framesVa || opd2101_cam_smmu_init() != 0 ||
        opd2101_cam_smmu_map(framesDesc, totalBytes, &baseIova, &mapBytes) != 0 || !baseIova) {
        framesDesc->complete();
        mCci->release(); mPhy->release(); mVfe->release(); mCc->release();
        ctl->error = -14;
        ctl->state = Opd2101CameraFailed;
        IOLog("[OPD2101 cam] stream: S1 smmu map failed\n");
        __atomic_store_n(&gCamStreamBusy, 0u, __ATOMIC_RELEASE);
        return;
    }

    volatile uint32_t *csid = vfe + kCsidLite1Off / 4u;
    (void)camEnableCaptureClocks(camcc);
    camWmStop(vfe);
    csidRdiConfig(csid, 0x2bu, false);
    camCsiphy3On(phy3, 2u, 0x20u);
    (void)csidResetOn(csid);
    csidRxConfig(csid, 2u, 3u, 0x2bu, 0x3210u);
    (void)ifeReset(vfe);
    camWmConfig(vfe, baseIova, 800u, 480u, true);
    csidRdiConfig(csid, 0x2bu, true);

    uint32_t smmuScr0Orig = 0;
    volatile uint32_t *smmuG = nullptr;
    IOMemoryMap *mSmmuG = mapPhys(kAppsSmmuBase, 0x10000u, &smmuG);
    if (smmuG) {
        smmuScr0Orig = rd32(smmuG, 0x0u);
        wr32(smmuG, 0x0u, smmuScr0Orig & ~0x4u);
    }

    const uint8_t sid7 = 0x20u;
    (void)cciInitMaster0(cci1);
    unsigned okRegs = 0, failRegs = 0;
    auto writeTbl = [&](const Hi846Reg *tbl, size_t n) {
        for (size_t i = 0; i < n; ++i) {
            if (cciWriteReg16(cci1, sid7, tbl[i].addr, tbl[i].val)) ++okRegs;
            else { ++failRegs; if (failRegs >= 8u) break; }
        }
    };
    writeTbl(kHi846Init2Lane, sizeof(kHi846Init2Lane) / sizeof(kHi846Init2Lane[0]));
    if (failRegs < 8u) writeTbl(kHi846Mode640x480, sizeof(kHi846Mode640x480) / sizeof(kHi846Mode640x480[0]));
    if (failRegs < 8u) writeTbl(kHi846Mipi640x480_2Lane, sizeof(kHi846Mipi640x480_2Lane) / sizeof(kHi846Mipi640x480_2Lane[0]));
    uint32_t aeExp = 0x0500u;
    uint8_t aeGain = 0x40u;
    if (failRegs < 8u) {
        (void)cciWriteReg16(cci1, sid7, 0x0006u, 0x0600u);
        (void)cciWriteReg16(cci1, sid7, 0x0074u, static_cast<uint16_t>(aeExp));
        (void)cciWriteReg8(cci1, sid7, 0x0077u, aeGain);
    }
    const bool streamOnOk = (failRegs < 8u) && cciWriteReg8(cci1, sid7, 0x0a00u, 0x01u);
    if (!streamOnOk) {
        IOLog("[OPD2101 cam] stream: HI846 init failed ok=%u fail=%u\n", okRegs, failRegs);
        ctl->error = -15;
        ctl->state = Opd2101CameraFailed;
    } else {
        ctl->width = 640u;
        ctl->height = 480u;
        ctl->stride = 800u;
        ctl->data_type = 0x2bu;
        ctl->buffers = 2u;
        ctl->buffer_bytes = kCamSvcFrameBytes;
        ctl->buffer_offset[0] = 0u;
        ctl->buffer_offset[1] = kCamSvcFrameBytes;
        ctl->frame_bytes = totalBytes;
        ctl->latest = OPD2101_CAMERA_NONE;
        ctl->writing = OPD2101_CAMERA_NONE;
        ctl->seq = 0u;
        ctl->timeouts = 0u;
        ctl->error = 0;
        ctl->exposure = aeExp;
        ctl->gain = aeGain;
        barrier();
        ctl->state = Opd2101CameraStreaming;
        IOLog("[OPD2101 cam] stream STARTED HI846 640x480 double-buf iova=0x%x\n", baseIova);

        uint32_t frameNo = 0;
        while (__atomic_load_n(&gCamStreamRun, __ATOMIC_ACQUIRE)) {
            uint32_t idx = (ctl->latest == 0u) ? 1u : 0u;
            if (ctl->reading == idx) idx ^= 1u;
            if (ctl->reading == idx) { IOSleep(5); continue; }
            ctl->writing = idx;
            barrier();

            const uint32_t off = ctl->buffer_offset[idx];
            wr32(vfe, kCamWm0 + 0x04, baseIova + off);
            wr32(vfe, kCsidBus + 0x20, 0xffffffffu);
            wr32(vfe, kCsidBus + 0x30, 1u);
            wr32(vfe, 0x20, 1u << 0);

            bool got = false;
            for (unsigned i = 0; i < 30u; ++i) {
                IOSleep(10);
                if (rd32(vfe, kCsidBus + 0x28u) & (1u << 4)) { got = true; break; }
                if (!__atomic_load_n(&gCamStreamRun, __ATOMIC_ACQUIRE)) break;
            }
            if (!got) {
                ctl->timeouts = ctl->timeouts + 1u;
                ctl->writing = OPD2101_CAMERA_NONE;
                continue;
            }
            uint8_t *slotVa = framesVa + off;
            for (uint32_t c = 0; c < kCamSvcFrameBytes; c += 64u) {
                __asm__ volatile("dc civac, %0" :: "r"(slotVa + c) : "memory");
            }
            barrier();
            ctl->timestamp = mach_absolute_time();
            ctl->latest = idx;
            ctl->writing = OPD2101_CAMERA_NONE;
            barrier();
            ctl->seq = ctl->seq + 1u;
            ++frameNo;

            if (frameNo == 1u || (frameNo & 7u) == 0u) {
                uint64_t sum = 0;
                uint32_t cnt = 0;
                for (uint32_t y = 0; y < 480u; y += 16u) {
                    for (uint32_t x = 0; x < 640u; x += 16u) {
                        const uint32_t bo = y * 800u + (x / 4u) * 5u + (x % 4u);
                        if (bo < kCamSvcFrameBytes) { sum += slotVa[bo]; ++cnt; }
                    }
                }
                const uint32_t mean = cnt ? static_cast<uint32_t>(sum / cnt) : 0u;
                ctl->mean = mean;
                if (ctl->manual_exposure || ctl->manual_gain) {
                    if (ctl->manual_exposure) aeExp = ctl->manual_exposure;
                    if (ctl->manual_gain) aeGain = static_cast<uint8_t>(ctl->manual_gain & 0xffu);
                    (void)cciWriteReg16(cci1, sid7, 0x0074u, static_cast<uint16_t>(aeExp));
                    (void)cciWriteReg8(cci1, sid7, 0x0077u, aeGain);
                } else if (mean < 60u && (aeExp < 0x0900u || aeGain < 0xe0u)) {
                    aeExp = (aeExp < 0x0900u) ? (aeExp + 0x0100u) : 0x0900u;
                    const uint32_t ng = static_cast<uint32_t>(aeGain) + 0x20u;
                    aeGain = static_cast<uint8_t>(ng > 0xe0u ? 0xe0u : ng);
                    (void)cciWriteReg16(cci1, sid7, 0x0006u, 0x0920u);
                    (void)cciWriteReg16(cci1, sid7, 0x0074u, static_cast<uint16_t>(aeExp));
                    (void)cciWriteReg8(cci1, sid7, 0x0077u, aeGain);
                } else if (mean > 140u && (aeExp > 0x0100u || aeGain > 0x10u)) {
                    aeExp = (aeExp > 0x0100u) ? (aeExp / 2u) : 0x0080u;
                    aeGain = (aeGain > 0x10u) ? static_cast<uint8_t>(aeGain / 2u) : 0x08u;
                    (void)cciWriteReg16(cci1, sid7, 0x0074u, static_cast<uint16_t>(aeExp));
                    (void)cciWriteReg8(cci1, sid7, 0x0077u, aeGain);
                }
                ctl->exposure = aeExp;
                ctl->gain = aeGain;
            }
        }
        IOLog("[OPD2101 cam] stream STOPPED frames=%u timeouts=%u\n", frameNo, ctl->timeouts);
    }

    (void)cciWriteReg8(cci1, sid7, 0x0a00u, 0x00u);
    csidRdiConfig(csid, 0x2bu, false);
    camWmStop(vfe);
    camCsiphy3Off(phy3);
    if (smmuG) {
        const uint32_t gsFsr = rd32(smmuG, 0x48u);
        wr32(smmuG, 0x48u, gsFsr);
        wr32(smmuG, 0x0u, smmuScr0Orig);
        mSmmuG->release();
    }
    opd2101_cam_smmu_unmap(baseIova, mapBytes);
    framesDesc->complete();
    mCci->release(); mPhy->release(); mVfe->release(); mCc->release();
    if (ctl->state != Opd2101CameraFailed) ctl->state = Opd2101CameraStopped;
    __atomic_store_n(&gCamStreamBusy, 0u, __ATOMIC_RELEASE);
}

// ---- v129: staged camera probe, each stage returns a reply over the console ----
volatile uint32_t *gStepCamcc = nullptr;
IOMemoryMap *gStepCamccMap = nullptr;
volatile uint32_t *gStepVfe = nullptr;
IOMemoryMap *gStepVfeMap = nullptr;

volatile uint32_t *stepCamcc() {
    if (!gStepCamcc) gStepCamccMap = mapPhys(kCamCcBase, 0x10000u, &gStepCamcc);
    return gStepCamcc;
}
volatile uint32_t *stepVfe() {
    if (!gStepVfe) gStepVfeMap = mapPhys(kVfeLite1Base, 0x2200u, &gStepVfe);
    return gStepVfe;
}

int stepBranchBit(volatile uint32_t *camcc, uint32_t cbcr, bool on) {
    if (on) camBranchOn(camcc, cbcr);
    return (rd32(camcc, cbcr) & (1u << 31)) ? 1 : 0;   // 0 = clock on (CLK_OFF clear)
}

volatile char gCamStepLive[96] = {0};

int runCamStep(int step, char *out, size_t cap) {
    if (!out || cap < 64u) return -1;
    snprintf((char *)gCamStepLive, sizeof(gCamStepLive), "entering %d", step);
    camMark((char *)gCamStepLive);
    out[0] = '\0';
    volatile uint32_t *c = nullptr;
    switch (step) {
    case 0: {
        c = stepCamcc();
        snprintf(out, cap, "[usb] CAMSTEP0 camcc=%d pll0_mode=0x%x opmode=0x%x titan=0x%x cfg=0x%x\r\n",
                 c ? 1 : 0, c ? rd32(c, 0) : 0, c ? rd32(c, 0x38) : 0,
                 c ? rd32(c, 0xc144) : 0, c ? rd32(c, 0xc148) : 0);
        return 0;
    }
    case 1: {
        c = stepCamcc();
        const bool a = c && enableCbcr(c, kCamCcCoreAhbCbcr, nullptr);
        const bool b = c && enableCbcr(c, kCamCcCpasAhbCbcr, nullptr);
        snprintf(out, cap, "[usb] CAMSTEP1 core/cpas ahb cbcr=%d/%d cbcr=(0x%x,0x%x)\r\n",
                 a ? 1 : 0, b ? 1 : 0, c ? rd32(c, kCamCcCoreAhbCbcr) : 0, c ? rd32(c, kCamCcCpasAhbCbcr) : 0);
        return 0;
    }
    case 2: {
        c = stepCamcc();
        if (c) {
            uint32_t v = rd32(c, 0xc144);
            if (v & 1u) wr32(c, 0xc144, v & ~1u);
            for (unsigned i = 0; i < 500u; ++i) {
                if ((rd32(c, 0xc144) & (1u << 31)) || (rd32(c, 0xc148) & (1u << 16))) break;
                IODelay(10);
            }
        }
        snprintf(out, cap, "[usb] CAMSTEP2 titan gdscr=0x%x cfg=0x%x\r\n",
                 c ? rd32(c, 0xc144) : 0, c ? rd32(c, 0xc148) : 0);
        return 0;
    }
    case 3: {
        c = stepCamcc();
        const int b0 = c ? stepBranchBit(c, 0xc16c, true) : -1;
        const int b1 = c ? stepBranchBit(c, 0xc150, true) : -1;
        const int b2 = c ? stepBranchBit(c, 0xc0f4, true) : -1;
        const int b3 = c ? stepBranchBit(c, 0xc114, true) : -1;
        snprintf(out, cap, "[usb] CAMSTEP3 branches 0xc16c/0xc150/0xc0f4/0xc114 cloff=(%d,%d,%d,%d)\r\n", b0, b1, b2, b3);
        return 0;
    }
    case 4: {
        c = stepCamcc();
        bool ok = c && camPll0On(c);
        snprintf(out, cap, "[usb] CAMSTEP4 pll0 ok=%d mode=0x%x opmode=0x%x userctl=0x%x\r\n",
                 ok ? 1 : 0, c ? rd32(c, 0) : 0, c ? rd32(c, 0x38) : 0, c ? rd32(c, 0xc) : 0);
        return 0;
    }
    case 5: {
        c = stepCamcc();
        const bool r0 = c && camRootSet(c, 0xa068, 3, 1);
        const bool r1 = c && camRootSet(c, 0x6060, 2, 3);
        const bool r2 = c && camRootSet(c, 0xc000, 3, 1);
        const bool r3 = c && camRootSet(c, 0xc01c, 3, 1);
        snprintf(out, cap, "[usb] CAMSTEP5 roots cphy=%d timer=%d ifelite=%d csid=%d cmd=(0x%x,0x%x,0x%x,0x%x)\r\n",
                 r0, r1, r2, r3, c ? rd32(c, 0xa068) : 0, c ? rd32(c, 0x6060) : 0,
                 c ? rd32(c, 0xc000) : 0, c ? rd32(c, 0xc01c) : 0);
        return 0;
    }
    case 6: {
        c = stepCamcc();
        const uint32_t brs[6] = {0x607c, 0x6078, 0xc040, 0xc018, 0xc034, 0xc03c};
        int b[6];
        for (unsigned i = 0; i < 6u; ++i) b[i] = c ? stepBranchBit(c, brs[i], true) : -1;
        snprintf(out, cap, "[usb] CAMSTEP6 branches cloff=(%d,%d,%d,%d,%d,%d)\r\n",
                 b[0], b[1], b[2], b[3], b[4], b[5]);
        return 0;
    }
    case 7: {
        c = stepCamcc();
        const int iax = c ? stepBranchBit(c, 0xc044, true) : -1;
        const bool rnoc = c && (camRootSet(c, 0xc0f8, 3, 1) || camRootSet(c, 0xc0f8, 3, 3));
        snprintf(out, cap, "[usb] CAMSTEP7 ife_axi cloff=%d camnoc_root=%d cmd=0x%x\r\n",
                 iax, rnoc ? 1 : 0, c ? rd32(c, 0xc0f8) : 0);
        return 0;
    }
    case 8: {
        volatile uint32_t *f = stepVfe();
        snprintf(out, cap, "[usb] CAMSTEP8 vfe mmio vfe=0x%08x csid=0x%08x\r\n",
                 f ? rd32(f, 0) : 0, f ? rd32(f, kCsidLite1Off) : 0);
        return 0;
    }
    case 9: {
        const int route = camRouteStreams();
        snprintf(out, cap, "[usb] CAMSTEP9 smmu route=%d mask=0x%x bank=%u matches=%u\r\n",
                 route, gCamRoutedMask, gCamBank, g.smmuMatches);
        return 0;
    }
    case 10: {
        volatile uint32_t *f = stepVfe();
        volatile uint32_t *d = f ? (f + kCsidLite1Off / 4u) : nullptr;
        bool ok = d ? csidResetOn(d) : false;
        snprintf(out, cap, "[usb] CAMSTEP10 csid reset ok=%d topirq=0x%x\r\n", ok ? 1 : 0, d ? rd32(d, 0x70) : 0);
        return 0;
    }
    case 11: {
        volatile uint32_t *f = stepVfe();
        bool ok = f ? ifeReset(f) : false;
        snprintf(out, cap, "[usb] CAMSTEP11 ife-lite reset ok=%d irq=0x%x\r\n", ok ? 1 : 0, f ? rd32(f, 0x40) : 0);
        return 0;
    }
    case 12: {
        camMark("step12_begin");
        camCaptureWorker(false, false);
        camMark("step12_done");
        snprintf(out, cap, "[usb] CAMSTEP12 done tpgDone=%u changed=%u\r\n", g.tpgDone, g.tpgChanged);
        return 0;
    }
    case 13: {
        volatile uint32_t *c = stepCamcc();
        volatile uint32_t *f = stepVfe();
        if (!c || !f) { snprintf(out, cap, "[usb] CSIDTPG: mmio map failed\r\n"); return -1; }
        const bool clkOk = camEnableCaptureClocks(c);
        camMark("csidtpg_clocks");
        volatile uint32_t *d = f + kCsidLite1Off / 4u;
        const uint32_t hw = rd32(d, 0);
        const bool rst = csidResetOn(d);
        csidRxConfig(d, 4, 3, 0x2b);
        wr32(d, 0x34, 0);
        wr32(d, 0x24, 0);
        const uint32_t baseTotal = rd32(d, 0x160), baseEcc = rd32(d, 0x164), baseCrc = rd32(d, 0x168);
        const uint32_t baseLong = rd32(d, 0x130);
        wr32(d, 0x604, (1u << 10));
        wr32(d, 0x608, 0x740u | (0x3ffu << 12));
        wr32(d, 0x60c, 0x12345678u);
        wr32(d, 0x610, 480u | (640u << 16));
        wr32(d, 0x614, 0x2bu);
        wr32(d, 0x618, (0xBEu << 4) | (0x2u << 16));
        wr32(d, 0x640, 0);
        wr32(d, 0x644, 0);
        const uint32_t ctrl = 1u | (1u << 1) | (1u << 2) | ((4u - 1u) << 4) | (0x64u << 8) | (0xAu << 20);
        wr32(d, 0x600, ctrl);
        camMark("csidtpg_running");
        IOSleep(300);
        const uint32_t tCtrl = rd32(d, 0x600);
        wr32(d, 0x600, 0);
        IOSleep(20);
        const uint32_t tTotal = rd32(d, 0x160), tEcc = rd32(d, 0x164), tCrc = rd32(d, 0x168);
        const uint32_t tLong = rd32(d, 0x130), tShort = rd32(d, 0x128);
        wr32(d, 0x108, 0);
        camMark("csidtpg_done");
        snprintf(out, cap, "[usb] CSIDTPG clk=%d hw=0x%08x rst=%d tpg_ctrl=0x%x tot=+%u long=+%u short=%u ecc=+%u crc=+%u\r\n",
                 clkOk ? 1 : 0, hw, rst ? 1 : 0, tCtrl, tTotal - baseTotal, tLong - baseLong, tShort, tEcc - baseEcc, tCrc - baseCrc);
        return 0;
    }
    case 14: {
        // SMR write capability probe on ONE free SMR slot (non-destructive; original S2CR restored)
        volatile uint32_t *smmu = nullptr;
        IOMemoryMap *mS = mapPhys(kAppsSmmuBase, 0x10000u, &smmu);
        if (!mS || !smmu) { if (mS) mS->release(); snprintf(out, cap, "[usb] SMRPROB map failed\r\n"); return -1; }
        const uint32_t id0 = rd32(smmu, 0x20u);
        const uint32_t groups = id0 & 0xffu;
        int slot = -1;
        for (unsigned i = 0; i < groups && i < 128u; ++i) {
            if (!(rd32(smmu, 0x800u + i * 4u) & 0x80000000u)) { slot = static_cast<int>(i); break; }
        }
        if (slot < 0) { mS->release(); snprintf(out, cap, "[usb] SMRPROB no free slot\r\n"); return -1; }
        const uint32_t base = static_cast<uint32_t>(slot) * 4u;
        const uint32_t oldS2 = rd32(smmu, 0xc00u + base);
        const uint32_t probeS2 = (oldS2 & 0xffff00ffu) | 73u;   // keep type bits of old S2CR, bank 73 bypass
        const uint32_t cands[8] = {
            0x80000000u | 0x800u,
            0x80000000u | 0x801u,
            0x80000000u | 0x840u,
            0x80000000u | (0x400u << 16) | 0x800u,
            0x80000000u | (0x401u << 16) | 0x800u,
            0x80000000u | (0x001u << 16) | 0x800u,
            0x80000000u | (0x403u << 16) | 0x800u,
            0x80000000u | (0x0fffu << 16) | 0x800u
        };
        char line[640]; size_t off = 0;
        off += snprintf(line + off, sizeof(line) - off, "[usb] SMRPROB slot=%d oldS2=0x%x tries:", slot, oldS2);
        for (unsigned k = 0; k < 8u; ++k) {
            wr32(smmu, 0x800u + base, 0u);
            wr32(smmu, 0xc00u + base, probeS2);
            wr32(smmu, 0x800u + base, cands[k]);
            const uint32_t rb = rd32(smmu, 0x800u + base);
            off += snprintf(line + off, sizeof(line) - off, " %08x:%s", cands[k], (rb == cands[k]) ? "OK" : "NO");
            wr32(smmu, 0x800u + base, 0u);
        }
        wr32(smmu, 0xc00u + base, oldS2);
        mS->release();
        snprintf(out, cap, "%s\r\n", line);
        return 0;
    }
    default: {
        snprintf(out, cap, "[usb] CAMSTEP: unknown step %d (valid 0..14)\r\n", step);
        return -1;
    }
}

}
} // namespace


static volatile uint32_t gCamStepBusy = 0;
static int gCamStepNumCur = -1;
static char gCamStepResult[512] = {0};

namespace {
void camStepAsyncThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 cam-step");
    runCamStep(gCamStepNumCur, gCamStepResult, sizeof(gCamStepResult));
    __atomic_store_n(&gCamStepBusy, 0u, __ATOMIC_RELEASE);
}
}

extern "C" int opd2101_cam_step_async(int step) {
    if (__atomic_exchange_n(&gCamStepBusy, 1u, __ATOMIC_ACQ_REL) != 0u) return -16;
    gCamStepNumCur = step;
    gCamStepResult[0] = '\0';
    thread_t th = nullptr;
    if (kernel_thread_start(camStepAsyncThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
        return 0;
    }
    __atomic_store_n(&gCamStepBusy, 0u, __ATOMIC_RELEASE);
    return -1;
}

extern "C" int opd2101_cam_step_async_status(char *out, size_t cap) {
    if (!out || cap < 64u) return -1;
    const bool busy = __atomic_load_n(&gCamStepBusy, __ATOMIC_ACQUIRE) != 0u;
    if (busy) {
        snprintf(out, cap, "[usb] CAMSTEP status=busy step=%d live=%s\r\n", gCamStepNumCur, gCamStepLive);
    } else {
        snprintf(out, cap, "[usb] CAMSTEP status=done step=%d res=%s\r\n", gCamStepNumCur, gCamStepResult);
    }
    return 0;
}

extern "C" int opd2101_cam_step(int step, char *out, size_t cap) {
    return runCamStep(step, out, cap);
}

extern "C" void opd2101_cam_tpg_test(void) {
    if (__atomic_exchange_n(&gCapBusy, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    thread_t th = nullptr;
    if (kernel_thread_start(camTpgThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    } else {
        __atomic_store_n(&gCapBusy, 0u, __ATOMIC_RELEASE);
    }
}

extern "C" void opd2101_cam_tpg_ro_test(void) {
    if (__atomic_exchange_n(&gCapBusy, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    thread_t th = nullptr;
    if (kernel_thread_start(camTpgRoThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    } else {
        __atomic_store_n(&gCapBusy, 0u, __ATOMIC_RELEASE);
    }
}

extern "C" void opd2101_cam_cap_test_cfg(uint32_t settle, uint32_t assign, uint32_t lanes) {
    if (__atomic_exchange_n(&gCapBusy, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    gCapSettle = settle ? settle : 0x20u;
    gCapAssign = assign;
    gCapLanes = (lanes >= 1u && lanes <= 4u) ? lanes : 2u;
    gCapResult[0] = '\0';
    thread_t th = nullptr;
    if (kernel_thread_start(camCapThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    } else {
        __atomic_store_n(&gCapBusy, 0u, __ATOMIC_RELEASE);
    }
}

extern "C" void opd2101_cam_cap_test(void) {
    opd2101_cam_cap_test_cfg(0x20u, 0x3210u, 2u);
}

extern "C" int opd2101_cam_cap_status(char *out, size_t cap) {
    if (!out || cap < 64u) return -1;
    const bool busy = __atomic_load_n(&gCapBusy, __ATOMIC_ACQUIRE) != 0u;
    if (busy) {
        snprintf(out, cap, "[usb] CAP busy cfg=(0x%x,0x%x,%u)\r\n", gCapSettle, gCapAssign, gCapLanes);
    } else {
        snprintf(out, cap, "[usb] %s\r\n", gCapResult[0] ? gCapResult : "CAP (none)");
    }
    return 0;
}
