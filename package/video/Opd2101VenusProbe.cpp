// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2101 (SM8250-AC) Venus VPU (Iris2 / HFI v6) bring-up probe.
//
// Split into two safe COM5-triggered stages:
//   - video.pas / video.probe: RPMh mmcx/mx + GCC_VIDEO_AHB + VideoCC + MVS0C/MVS0
//     + qcom_mdt_parse/span/place + TZ PAS 9 + SMMU scan (never writes VIDC_CTRL_INIT)
//   - video.hfi: configures APPS SMMU bypass bank for SID 0x2100 via J716fSmmuBypass.h
//     and only then writes UC_REGION + VIDC_CTRL_INIT to handshake HFI v6.
#include "J716fQcomRpmh.h"
#include "J716fSmmuBypass.h"
#include "J716fUsbDebugCdc.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "J716fFat16.h"
#include "QcomIrisMmu.h"
#include "QcomMdt.h"
#include "QcomScm.h"
extern int native_ufs_read_lun_lba(uint8_t lun, uint64_t lba, uint32_t blocks, void *dst) __attribute__((weak_import));
extern bool j716f_venus_dma_arena(uint64_t *outPa, uint64_t *outBytes) __attribute__((weak_import));
}

extern "C" int opd2101_venus_vcodec0_power(int mode, char *out, size_t cap);

namespace {

constexpr uint64_t kGccBase      = 0x00100000ULL;
constexpr uint64_t kVideoCcBase  = 0x0abf0000ULL;
constexpr uint64_t kVenusBase    = 0x0aa00000ULL;
constexpr uint64_t kAppsSmmuBase = 0x15000000ULL;
constexpr uint64_t kAppsSmmuSize = 0x00100000ULL;

constexpr uint32_t kGccVideoAhbCbcr  = 0xb004u;
constexpr uint32_t kGccVideoAxi0Cbcr = 0xb024u;
constexpr uint32_t kGccVideoXoCbcr   = 0xb03cu;

constexpr uint32_t kVccPll0Base   = 0x42cu;
constexpr uint32_t kVccMvs0CmdRcg = 0xb94u;
constexpr uint32_t kVccMvs0CfgRcg = 0xb98u;
constexpr uint32_t kVccMvs0cGdscr = 0xbf8u;
constexpr uint32_t kVccMvs0cCbcr  = 0xc34u;
constexpr uint32_t kVccMvs0Gdscr  = 0xd18u;
constexpr uint32_t kVccMvs0Cbcr   = 0xd34u;
constexpr uint32_t kVccAhbCbcr    = 0xe58u;
constexpr uint32_t kVccXoCbcr     = 0xeecu;

constexpr uint32_t kVenusCpuCsBase     = 0xa0000u;
constexpr uint32_t kVenusA2hSoftIntClr = kVenusCpuCsBase + 0x1cu;
constexpr uint32_t kVenusVidcCtrlInit  = kVenusCpuCsBase + 0x48u;
constexpr uint32_t kVenusSciaArg0      = kVenusCpuCsBase + 0x4cu;
constexpr uint32_t kVenusSciaArg1      = kVenusCpuCsBase + 0x50u;
constexpr uint32_t kVenusSciaArg2      = kVenusCpuCsBase + 0x54u;
constexpr uint32_t kVenusSciaArg3      = kVenusCpuCsBase + 0x58u;
constexpr uint32_t kVenusSfrAddr       = kVenusCpuCsBase + 0x5cu;
constexpr uint32_t kVenusUcRegionAddr  = kVenusCpuCsBase + 0x64u;
constexpr uint32_t kVenusUcRegionSize  = kVenusCpuCsBase + 0x68u;
constexpr uint32_t kVenusH2xSoftIntEn  = kVenusCpuCsBase + 0x148u;
constexpr uint32_t kVenusSoftIntV6     = kVenusCpuCsBase + 0x150u;
constexpr uint32_t kVenusAhbBridgeSyncReset = kVenusCpuCsBase + 0x160u;
constexpr uint32_t kCoreBridgeSwReset       = (1u << 0);
constexpr uint32_t kCoreBridgeHwResetDisable = (1u << 1);
constexpr uint32_t kVenusX2Rpmh        = kVenusCpuCsBase + 0x168u;

constexpr uint32_t kVenusWrapBase      = 0xb0000u;
constexpr uint32_t kVenusHwVer         = kVenusWrapBase + 0x00u;
constexpr uint32_t kVenusIntrStatus    = kVenusWrapBase + 0x0cu;
constexpr uint32_t kVenusIntrMask      = kVenusWrapBase + 0x10u;
constexpr uint32_t kVenusIntrClear     = kVenusWrapBase + 0x14u;
constexpr uint32_t kVenusWrapCorePwrSts = kVenusWrapBase + 0x80u;
constexpr uint32_t kVenusWrapCorePwrCtl = kVenusWrapBase + 0x84u;
constexpr uint32_t kVenusWrapCoreClkCfg = kVenusWrapBase + 0x88u;
constexpr uint32_t kVenusCoreClkCfg     = kVenusWrapBase + 0x88u;
constexpr uint32_t kVenusTzCpuStatus    = 0xc0010u;
constexpr uint32_t kHfiPropSysPowerCtrl = 5u;

constexpr uint64_t kPilVideoPa   = 0x8e800000ULL;
constexpr uint64_t kPilVideoSize = 0x00500000ULL;
constexpr uint32_t kPasVenus     = 9u;
constexpr uint16_t kVenusNsSid     = 0x2100u;
constexpr uint16_t kVenusNsSidMask = 0x0400u;
constexpr unsigned kRpmhTcs      = 0u;

constexpr size_t   kUcRegionSize     = 0x300000u; // 3 MiB = SHARED_QSIZE (1 MiB aligned)
constexpr uint32_t kIfaceQNum        = 3u;
constexpr uint32_t kIfaceQCmdIdx     = 0u;
constexpr uint32_t kIfaceQMsgIdx     = 1u;
constexpr uint32_t kIfaceQDbgIdx     = 2u;
constexpr uint32_t kIfaceQSize       = 1024u * 50u * 16u; // 819200 B (204800 dwords)
constexpr uint32_t kIfaceQDfltQhdr   = 0x01010000u;
constexpr uint32_t kHfiCmdSysInit    = 0x10001u;
constexpr uint32_t kHfiCmdSysGetProp = 0x10006u;
constexpr uint32_t kHfiVideoArchOx   = 1u;
constexpr uint32_t kHfiPropSysImgVer = 6u;

struct HfiQueueTableHeader {
    uint32_t version;
    uint32_t size;
    uint32_t qhdr0_offset;
    uint32_t qhdr_size;
    uint32_t num_q;
    uint32_t num_active_q;
};
static_assert(sizeof(HfiQueueTableHeader) == 24u, "HfiQueueTableHeader size mismatch");

struct HfiQueueHeader {
    uint32_t status;
    uint32_t start_addr;
    uint32_t type;
    uint32_t q_size;
    uint32_t pkt_size;
    uint32_t pkt_drop_cnt;
    uint32_t rx_wm;
    uint32_t tx_wm;
    uint32_t rx_req;
    uint32_t tx_req;
    uint32_t rx_irq_status;
    uint32_t tx_irq_status;
    uint32_t read_idx;
    uint32_t write_idx;
};
static_assert(sizeof(HfiQueueHeader) == 56u, "HfiQueueHeader size mismatch");

constexpr uint32_t kIfaceQTableSize  = sizeof(HfiQueueTableHeader) + sizeof(HfiQueueHeader) * kIfaceQNum; // 192 B
constexpr uint32_t kAlignedQueueSize = (kIfaceQTableSize + kIfaceQSize * kIfaceQNum + 4095u) & ~4095u;   // 0x259000
constexpr uint32_t kSfrSize          = 4096u;

struct State {
    volatile uint32_t started = 0;
    volatile uint32_t hfiStarted = 0;
    volatile uint32_t stage = 0; // 0=idle 1=clk 2=fw 3=pas 4=smmu 5=hfi_ok
    volatile int32_t err = 0;
    uint32_t mmcxAddr = 0;
    uint32_t mmcxIdx = 0;
    uint32_t mmcxOk = 0;
    uint32_t mxOk = 0;
    uint32_t mm2Ok = 0;
    uint32_t mm3Ok = 0;
    uint32_t gccAhbVal = 0;
    uint32_t mvs0cGdscr = 0;
    uint32_t mvs0Gdscr = 0;
    uint32_t hwVer = 0;
    uint32_t fwFound = 0; // 0=none 1=mdt 2=mbn
    uint32_t fwPieces = 0;
    uint32_t fwBytes = 0;
    int32_t pasInitRc = -99;
    int32_t pasSetupRc = -99;
    int32_t pasAuthRc = -99;
    uint32_t pasInitX1 = 0;
    uint32_t pasSetupX1 = 0;
    uint32_t pasAuthX1 = 0;
    uint32_t pasResumes = 0;
    uint32_t smmuSlot = 0xFFFFFFFFu;
    uint32_t smmuSmr = 0;
    uint32_t smmuS2cr = 0;
    uint32_t smmuBypassOk = 0;
    char smmuErr[48] = {};
    uint32_t ucPa = 0;
    uint32_t tzCpuSts = 0;
    uint32_t sciaArg0 = 0;
    uint32_t sysInitMsgType = 0;
    uint32_t sysInitErr = 0;
    uint32_t sysInitCount = 0;
    uint32_t intrStatus = 0;
    uint32_t smmuGfsr = 0;
    uint32_t smmuGfsynr1 = 0;
    char fwVerStr[64] = {};
    uint32_t ringSkip = 0;
    uint32_t ringSkipLastType = 0;
    volatile uint32_t ringAlways = 0;   // 0 = v125 rule (ring only when cmd rx_req != 0); 1 = always ring (runtime switch via video.ring)
    uint64_t span = 0;
    bool mvs0cOk = false;
};

State g;
J716fFat16Vol gVol;
IOMemoryMap *gUcMap = nullptr;
uint8_t *gUcVa = nullptr;
uint64_t gUcPa = 0;
uint32_t gUcIova = 0;

IOMemoryMap *gVenusMap = nullptr;
volatile uint32_t *gVenusVa = nullptr;
IOMemoryMap *gSmmuMap = nullptr;
volatile uint32_t *gSmmuVa = nullptr;
IOLock *gVenusLock = nullptr;
void (*gMsgCb)(const uint8_t *pkt, uint32_t bytes) = nullptr;
volatile uint32_t gMsgThreadStarted = 0;

// Stage-1 SMMU page-table pool (4 KiB pages, up to 256 pages = 1 MiB)
struct VenusTblPage {
    IOBufferMemoryDescriptor *desc;
    uint64_t pa;
    volatile uint64_t *va;
};
constexpr unsigned kMaxTblPages = 256u;
VenusTblPage gTblPages[kMaxTblPages];
unsigned gTblCount = 0;
struct qcom_iris_mmu gIrisMmu = {};
bool gStage1Active = false;

IOLock *gMmuLock = nullptr;

IOLock *ensureVenusLock() {
    if (!gVenusLock) gVenusLock = IOLockAlloc();
    return gVenusLock;
}

IOLock *ensureMmuLock() {
    if (!gMmuLock) gMmuLock = IOLockAlloc();
    return gMmuLock;
}

inline void barrier();
inline uint32_t rd32(volatile uint32_t *base, uint32_t off);
inline void wr32(volatile uint32_t *base, uint32_t off, uint32_t v);
void cleanCache(const void *p, size_t len);
int hfiReadMsgQ(volatile uint32_t *venus, uint8_t *ucVa, uint8_t *outBuf, uint32_t cap);

void *mmuMemAlloc(void *, size_t bytes) {
    void *p = IOMallocData(bytes);
    if (p) bzero(p, bytes);
    return p;
}
void mmuMemFree(void *, void *ptr, size_t bytes) {
    if (ptr) IOFreeData(ptr, bytes);
}

int tblPageAlloc(void *, uint64_t *outPa, volatile uint64_t **outVa) {
    if (gTblCount >= kMaxTblPages) return -1;
    IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous, 4096u,
        ((UINT64_C(1) << 36) - 1ULL) & ~4095ULL);
    if (!d || d->prepare() != kIOReturnSuccess) {
        if (d) d->release();
        return -1;
    }
    IOByteCount segLen = 0;
    const addr64_t pa = d->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    void *va = d->getBytesNoCopy();
    if (!pa || (pa & 4095u) || !va || segLen < 4096u) {
        d->complete();
        d->release();
        return -1;
    }
    bzero(va, 4096u);
    cleanCache(va, 4096u);
    gTblPages[gTblCount++] = {d, pa, static_cast<volatile uint64_t *>(va)};
    if (outPa) *outPa = pa;
    if (outVa) *outVa = static_cast<volatile uint64_t *>(va);
    return 0;
}

volatile uint64_t *tblPageFind(void *, uint64_t pa) {
    for (unsigned i = 0; i < gTblCount; ++i) {
        if (gTblPages[i].pa == pa) return gTblPages[i].va;
    }
    return nullptr;
}

int tblPageOverlaps(void *, uint64_t pa, uint64_t bytes) {
    const uint64_t end = pa + bytes;
    for (unsigned i = 0; i < gTblCount; ++i) {
        const uint64_t p0 = gTblPages[i].pa;
        const uint64_t p1 = p0 + 4096u;
        if (pa < p1 && end > p0) return 1;
    }
    return 0;
}

int tblPagePublish(void *, volatile uint64_t *va, size_t bytes) {
    cleanCache(const_cast<const uint64_t *>(va), bytes);
    return 0;
}

int mmuIoRead32(void *cookie, size_t off, uint32_t *val) {
    if (!cookie || off + 4u > kAppsSmmuSize) return -1;
    *val = rd32(static_cast<volatile uint32_t *>(cookie), static_cast<uint32_t>(off));
    return 0;
}
int mmuIoRead64(void *cookie, size_t off, uint64_t *val) {
    if (!cookie || off + 8u > kAppsSmmuSize) return -1;
    volatile uint32_t *b = static_cast<volatile uint32_t *>(cookie);
    const uint32_t lo = rd32(b, static_cast<uint32_t>(off));
    const uint32_t hi = rd32(b, static_cast<uint32_t>(off + 4u));
    *val = (static_cast<uint64_t>(hi) << 32) | lo;
    return 0;
}
int mmuIoWrite32(void *cookie, size_t off, uint32_t val) {
    if (!cookie || off + 4u > kAppsSmmuSize) return -1;
    wr32(static_cast<volatile uint32_t *>(cookie), static_cast<uint32_t>(off), val);
    return 0;
}
int mmuIoWrite64(void *cookie, size_t off, uint64_t val) {
    if (!cookie || off + 8u > kAppsSmmuSize) return -1;
    volatile uint32_t *b = static_cast<volatile uint32_t *>(cookie);
    wr32(b, static_cast<uint32_t>(off), static_cast<uint32_t>(val & 0xFFFFFFFFu));
    wr32(b, static_cast<uint32_t>(off + 4u), static_cast<uint32_t>(val >> 32));
    return 0;
}
int mmuIoBarrier(void *) {
    barrier();
    return 0;
}

int setupVenusStage1(volatile uint32_t *smmu, uint32_t *outSlot, uint32_t *outBank, uint32_t *outUcIova) {
    if (gStage1Active) {
        if (outUcIova) *outUcIova = gUcIova;
        return 0;
    }
    const uint32_t idr0 = rd32(smmu, 0x20u);
    const uint32_t idr1 = rd32(smmu, 0x24u);
    const uint32_t idr2 = rd32(smmu, 0x28u);
    const unsigned groups = idr0 & 0xffu;
    const unsigned banks = idr1 & 0xffu;
    const unsigned pages = 1u << (((idr1 >> 28) & 7u) + 1u);
    if (groups == 0 || banks < 4 || pages > 128) return -1;
    const unsigned oas = smmu_bits((idr2 >> 4) & 0xfu);
    if (!oas) return -2;

    // Pick a free SMR slot (avoid used ones)
    int freeSlot = -1;
    for (unsigned i = 0; i < groups && i < 128u; ++i) {
        const uint32_t smr = rd32(smmu, 0x800u + i * 4u);
        if (!(smr & 0x80000000u)) { freeSlot = static_cast<int>(i); break; }
    }
    if (freeSlot < 0) return -3;

    // Pick a free disabled Stage-1 context bank from low indices (skip bank 0 used by ADSP & last bank 73 bypass)
    int freeBank = -1;
    bool used[128] = {};
    used[0] = true;
    used[banks - 1] = true;
    for (unsigned i = 0; i < groups && i < 128u; ++i) {
        const uint32_t smr = rd32(smmu, 0x800u + i * 4u);
        if (!(smr & 0x80000000u)) continue;
        const uint32_t s2 = rd32(smmu, 0xc00u + i * 4u);
        if (((s2 >> 16) & 3u) == 0u && (s2 & 0xffu) < 128u) used[s2 & 0xffu] = true;
    }
    for (unsigned b = 1; b + 1 < banks && b < 128u; ++b) {
        if (used[b]) continue;
        const uint32_t sctlr = rd32(smmu, (pages + b) * 4096u);
        if (sctlr & 1u) continue;
        freeBank = static_cast<int>(b);
        break;
    }
    if (freeBank < 0) return -4;

    static const struct qcom_iris_mmu_memory mm = {nullptr, mmuMemAlloc, mmuMemFree};
    static const ArmSmmu4KTablePages tp = {nullptr, tblPageAlloc, tblPageFind, tblPageOverlaps};
    static const ArmSmmu4KLiveVisibility vis = {nullptr, tblPagePublish};
    int rc = qcom_iris_mmu_prepare(&gIrisMmu, &mm, &tp, &vis, oas);
    if (rc != 0) {
        IOLog("[OPD2101 venus] stage1 prepare rc=%d st=%d\n", rc, static_cast<int>(gIrisMmu.last_status));
        return rc;
    }
    gIrisMmu.context.id0 = idr0;
    gIrisMmu.context.id2 = idr2;
    ArmSmmu4KIo io = {const_cast<uint32_t *>(smmu), kAppsSmmuSize,
                       mmuIoRead32, mmuIoRead64, mmuIoWrite32, mmuIoWrite64, mmuIoBarrier};
    rc = qcom_iris_mmu_program(&gIrisMmu, &io, static_cast<unsigned>(freeBank), 0x41u, 10000u);
    if (rc != 0) {
        IOLog("[OPD2101 venus] stage1 program bank=%d rc=%d st=%d\n",
              freeBank, rc, static_cast<int>(gIrisMmu.last_status));
        return rc;
    }

    // Map 3 MiB UC_REGION at 1 MiB-aligned IOVA
    struct qcom_iris_segment seg = {gUcPa, kUcRegionSize};
    uint32_t ucIova = 0;
    rc = qcom_iris_mmu_map(&gIrisMmu, &seg, 1u, 0x100000u, &ucIova);
    if (rc != 0) {
        IOLog("[OPD2101 venus] stage1 map uc rc=%d st=%d\n", rc, static_cast<int>(gIrisMmu.last_status));
        return rc;
    }

    // Route SID 0x2100 / mask 0x0400 -> freeBank (S2CR before SMR)
    // Clear CB_SCTLR.CFIE (bit6) while keeping CFRE (bit5) so faults record to CB_FSR/CB_FAR without IRQ storm.
    const uint32_t cbSctlrOff = (pages + static_cast<unsigned>(freeBank)) * 4096u;
    const uint32_t cbSctlr = rd32(smmu, cbSctlrOff);
    wr32(smmu, cbSctlrOff, (cbSctlr & ~(1u << 6)) | (1u << 5));
    wr32(smmu, 0xc00u + static_cast<unsigned>(freeSlot) * 4u, static_cast<uint32_t>(freeBank));
    const uint32_t smrVal = 0x80000000u | (static_cast<uint32_t>(kVenusNsSidMask) << 16) | kVenusNsSid;
    wr32(smmu, 0x800u + static_cast<unsigned>(freeSlot) * 4u, smrVal);
    gStage1Active = true;
    gUcIova = ucIova;
    if (outSlot) *outSlot = static_cast<uint32_t>(freeSlot);
    if (outBank) *outBank = static_cast<uint32_t>(freeBank);
    if (outUcIova) *outUcIova = ucIova;
    IOLog("[OPD2101 venus] stage1 ACTIVE slot=%d bank=%d smr=0x%08x uc_pa=0x%llx -> iova=0x%08x\n",
          freeSlot, freeBank, smrVal, static_cast<unsigned long long>(gUcPa), ucIova);
    return 0;
}

void venusMsgThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 venus-msg");
    uint8_t msgBuf[4096];
    for (;;) {
        if (!gVenusVa || !gUcVa) {
            IOSleep(10);
            continue;
        }
        bool got = false;
        IOLockLock(ensureVenusLock());
        const uint32_t ist = rd32(gVenusVa, kVenusIntrStatus);
        if (ist & ((1u << 2) | (1u << 3))) {
            wr32(gVenusVa, kVenusA2hSoftIntClr, 1u);
            wr32(gVenusVa, kVenusIntrClear, ist);
        }
        int rlen = hfiReadMsgQ(gVenusVa, gUcVa, msgBuf, sizeof(msgBuf));
        void (*cb)(const uint8_t *, uint32_t) = gMsgCb;
        IOLockUnlock(ensureVenusLock());
        if (rlen > 0) {
            got = true;
            if (cb) cb(msgBuf, static_cast<uint32_t>(rlen));
        }
        if (!got) IOSleep(2);
    }
}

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

uint32_t smmuRdCb(void *ctx, unsigned off) {
    return rd32(static_cast<volatile uint32_t *>(ctx), off);
}

void smmuWrCb(void *ctx, unsigned off, uint32_t val) {
    wr32(static_cast<volatile uint32_t *>(ctx), off, val);
}

void cleanCache(const void *p, size_t len) {
    const uint8_t *b = static_cast<const uint8_t *>(p);
    for (size_t off = 0; off < len; off += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(b + off) : "memory");
    }
    barrier();
}

IOMemoryMap *mapPhys(uint64_t pa, size_t sz, volatile uint32_t **outVa) {
    IODeviceMemory *m = IODeviceMemory::withRange(pa, sz);
    IOMemoryMap *map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    if (map && outVa) *outVa = reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress());
    return map;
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
            g.mmcxAddr = res.address;
            uint32_t idx = 0u;
            if (qcom_rpmh_level_index(&res, 256u, &idx) == QcomRpmhOk ||
                qcom_rpmh_level_index(&res, 192u, &idx) == QcomRpmhOk) {
                g.mmcxIdx = idx;
                if (rpmhSendActive(rscVa, &res.address, &idx, 1u)) {
                    g.mmcxOk = 1u;
                    ok = true;
                }
            }
        }
        if (qcom_cmd_db_find(db, J716F_CMD_DB_SIZE, "mx.lvl", &res) == QcomRpmhOk && res.address) {
            uint32_t idx = 0u;
            if (qcom_rpmh_level_index(&res, 256u, &idx) == QcomRpmhOk ||
                qcom_rpmh_level_index(&res, 192u, &idx) == QcomRpmhOk) {
                if (rpmhSendActive(rscVa, &res.address, &idx, 1u)) {
                    g.mxOk = 1u;
                }
            }
        }
        // SM8250 MASTER_VIDEO_P0 (qnm_video0) depends on non-keepalive BCM MM3 and MM2 (qns_mem_noc_sf).
        constexpr uint32_t kBcmVote = (1u << 30) | (1u << 29) | (200u << 14) | 200u;
        if (qcom_cmd_db_find(db, J716F_CMD_DB_SIZE, "MM2", &res) == QcomRpmhOk && res.address) {
            uint32_t v = kBcmVote;
            if (rpmhSendActive(rscVa, &res.address, &v, 1u)) g.mm2Ok = 1u;
        }
        if (qcom_cmd_db_find(db, J716F_CMD_DB_SIZE, "MM3", &res) == QcomRpmhOk && res.address) {
            uint32_t v = kBcmVote;
            if (rpmhSendActive(rscVa, &res.address, &v, 1u)) g.mm3Ok = 1u;
        }
        IOLog("[OPD2101 venus] voteMmcx mmcx=(%u,%u) mx=%u MM2=%u MM3=%u\n",
              g.mmcxOk, g.mmcxIdx, g.mxOk, g.mm2Ok, g.mm3Ok);
    }
    if (mDb) mDb->release();
    if (mRsc) mRsc->release();
    IOFreeData(db, J716F_CMD_DB_SIZE);
    return ok;
}

int ufsLun4Read(void *, uint64_t lba4k, uint32_t count4k, uint8_t *dst) {
    if (!&native_ufs_read_lun_lba) return -1;
    return native_ufs_read_lun_lba(4u, lba4k, count4k, dst);
}

struct ScmRes {
    int64_t x0;
    uint64_t x1;
    uint32_t resumes;
};

ScmRes callPasScm(uint32_t cmd, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c) {
    ScmRes r = {-1, 0, 0};
    for (unsigned busy = 0; busy < 20u; ++busy) {
        uint64_t fn = qcom_scm_fn(QCOM_SCM_SVC_PIL, cmd);
        uint64_t session = 0;
        unsigned resumes = 0;
        for (;;) {
            register uint64_t x0 __asm__("x0") = fn;
            register uint64_t x1 __asm__("x1") = arginfo;
            register uint64_t x2 __asm__("x2") = a;
            register uint64_t x3 __asm__("x3") = b;
            register uint64_t x4 __asm__("x4") = c;
            register uint64_t x5 __asm__("x5") = 0;
            register uint64_t x6 __asm__("x6") = session;
            register uint64_t x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0"
                             : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3),
                               "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :
                             : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            r.x0 = static_cast<int64_t>(x0);
            r.x1 = x1;
            if (r.x0 != QCOM_SCM_INTERRUPTED || ++resumes > 100000u) break;
            fn = QCOM_SCM_INTERRUPTED;
            session = x6;
        }
        r.resumes += resumes;
        if (r.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(30);
    }
    return r;
}

bool enableGdsc(volatile uint32_t *cc, uint32_t off, uint32_t *outVal) {
    uint32_t v = rd32(cc, off);
    if (v & (1u << 31)) {
        if (outVal) *outVal = v;
        return true;
    }
    wr32(cc, off, v & ~1u);
    for (unsigned i = 0; i < 200u; ++i) {
        v = rd32(cc, off);
        if (v & (1u << 31)) {
            if (outVal) *outVal = v;
            return true;
        }
        IODelay(100);
    }
    if (outVal) *outVal = v;
    return false;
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

void scanVenusSmmu() {
    volatile uint32_t *smmu = nullptr;
    IOMemoryMap *map = mapPhys(kAppsSmmuBase, 0x10000u, &smmu);
    if (!map || !smmu) { if (map) map->release(); return; }
    const uint32_t idr0 = rd32(smmu, 0x20u);
    const uint32_t groups = idr0 & 0xffu;
    for (uint32_t i = 0; i < groups && i < 128u; ++i) {
        const uint32_t smr = rd32(smmu, 0x800u + i * 4u);
        if (!(smr & (1u << 31))) continue;
        const uint32_t id = smr & 0x7fffu;
        const uint32_t mask = (smr >> 16) & 0x7fffu;
        if (((kVenusNsSid ^ id) & ~mask) == 0u) {
            g.smmuSlot = i;
            g.smmuSmr = smr;
            g.smmuS2cr = rd32(smmu, 0xc00u + i * 4u);
            break;
        }
    }
    map->release();
}

int scanModemForVenus(J716fFat16File *outMdt, bool *outIsSplit) {
    J716fGptRange rng = {};
    int rc = j716f_gpt_find_partition(ufsLun4Read, nullptr, "modem", &rng);
    if (rc != 0) rc = j716f_gpt_find_partition(ufsLun4Read, nullptr, "modem_a", &rng);
    if (rc != 0) {
        g.err = rc;
        return rc;
    }
    rc = j716f_fat16_mount(&gVol, ufsLun4Read, nullptr, rng.first_lba, rng.last_lba - rng.first_lba + 1ULL);
    if (rc != 0) {
        g.err = rc;
        return rc;
    }

    J716fFat16File mdtFile = {};
    bool isSplit = false;
    uint32_t found = 0;
    if (j716f_fat16_find(&gVol, "/image/venus.mdt", &mdtFile) == 0 && mdtFile.size > 0) {
        found = 1;
        isSplit = true;
    } else if (j716f_fat16_find(&gVol, "/image/venus.mbn", &mdtFile) == 0 && mdtFile.size > 0) {
        found = 2;
        isSplit = false;
    }
    g.fwFound = found;
    g.fwBytes = found ? mdtFile.size : 0u;
    if (found && isSplit) {
        J716fFat16File b00 = {};
        if (j716f_fat16_find(&gVol, "/image/venus.b00", &b00) == 0) {
            g.fwPieces = 1u;
        }
    }
    if (!found) {
        g.err = -2;
        return -2;
    }
    g.err = 0;
    if (outMdt) *outMdt = mdtFile;
    if (outIsSplit) *outIsSplit = isSplit;
    return 0;
}

struct MemReadCtx {
    const uint8_t *buf;
    size_t len;
};

int memMdtRead(void *ctx, uint64_t off, void *to, size_t len) {
    const MemReadCtx *m = static_cast<const MemReadCtx *>(ctx);
    if (off > m->len || len > m->len - off) return -1;
    memcpy(to, m->buf + off, len);
    return 0;
}

bool enableVideoPll0AndRoot(volatile uint32_t *vcc) {
    bool locked = ((rd32(vcc, kVccPll0Base + 0x38u) & 1u) && (rd32(vcc, kVccPll0Base) & 1u));
    if (!locked) {
        wr32(vcc, kVccPll0Base + 0x04u, 0x25u);       // L = 37
        wr32(vcc, kVccPll0Base + 0x08u, 0x44u);       // TRION_PLL_CAL_VAL = 0x44
        wr32(vcc, kVccPll0Base + 0x40u, 0x8000u);     // ALPHA = 0.5 -> 720 MHz
        wr32(vcc, kVccPll0Base + 0x18u, 0x20485699u); // CONFIG_CTL
        wr32(vcc, kVccPll0Base + 0x1cu, 0x00002261u);
        wr32(vcc, kVccPll0Base + 0x20u, 0x329A699Cu);
        wr32(vcc, kVccPll0Base + 0x0cu, 0x00000000u); // USER_CTL
        wr32(vcc, kVccPll0Base + 0x10u, 0x00000805u); // USER_CTL_U
        wr32(vcc, kVccPll0Base + 0x00u, rd32(vcc, kVccPll0Base) | (1u << 23)); // UPDATE_BYPASS
        wr32(vcc, kVccPll0Base + 0x00u, rd32(vcc, kVccPll0Base) & ~1u);        // OUTCTRL=0
        wr32(vcc, kVccPll0Base + 0x38u, 0u);                                   // STANDBY
        wr32(vcc, kVccPll0Base + 0x00u, rd32(vcc, kVccPll0Base) | (1u << 2));  // RESET_N
        wr32(vcc, kVccPll0Base + 0x38u, 1u);                                   // RUN
        for (unsigned i = 0; i < 2000u; ++i) {
            if (rd32(vcc, kVccPll0Base) & (1u << 31)) { locked = true; break; }
            IODelay(5);
        }
        if (locked) {
            wr32(vcc, kVccPll0Base + 0x0cu, rd32(vcc, kVccPll0Base + 0x0cu) | 0x7u); // PLL_OUT_MASK
            wr32(vcc, kVccPll0Base + 0x00u, rd32(vcc, kVccPll0Base) | 1u);           // OUTCTRL
        }
    }
    uint32_t rcgOn = 0;
    if (locked) {
        // Follow Linux clk_rcg2_shared_enable(): force ROOT_EN, wait ROOT_OFF==0, write CFG, UPDATE, clear ROOT_EN.
        wr32(vcc, kVccMvs0CmdRcg, rd32(vcc, kVccMvs0CmdRcg) | (1u << 1));
        for (unsigned i = 0; i < 500u; ++i) {
            if (!(rd32(vcc, kVccMvs0CmdRcg) & (1u << 31))) break;
            IODelay(5);
        }
        wr32(vcc, kVccMvs0CfgRcg, (1u << 8) | 1u); // P_VIDEO_PLL0_OUT_MAIN, div=1 -> 720 MHz
        wr32(vcc, kVccMvs0CmdRcg, rd32(vcc, kVccMvs0CmdRcg) | 1u);
        for (unsigned i = 0; i < 200u; ++i) {
            if (!(rd32(vcc, kVccMvs0CmdRcg) & 1u)) break;
            IODelay(5);
        }
        rcgOn = rd32(vcc, kVccMvs0CmdRcg);
        wr32(vcc, kVccMvs0CmdRcg, rcgOn & ~(1u << 1));
    }
    IOLog("[OPD2101 venus] pll0 locked=%d mode=0x%x user=0x%x rcg_on=0x%x rcg=0x%x/0x%x div=(0x%x,0x%x)\n",
          locked ? 1 : 0, rd32(vcc, kVccPll0Base), rd32(vcc, kVccPll0Base + 0x0cu), rcgOn,
          rd32(vcc, kVccMvs0CmdRcg), rd32(vcc, kVccMvs0CfgRcg),
          rd32(vcc, 0xc54u), rd32(vcc, 0xd54u));
    return locked;
}

void venusPasThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 venus-pas");

    if (!voteMmcx()) {
        g.err = -101;
        IOLog("[OPD2101 venus] RPMh mmcx vote failed addr=0x%08x idx=%u mx=%u\n",
              g.mmcxAddr, g.mmcxIdx, g.mxOk);
    }

    volatile uint32_t *gcc = nullptr, *vcc = nullptr, *venus = nullptr;
    IOMemoryMap *mGcc = mapPhys(kGccBase, 0x10000u, &gcc);
    IOMemoryMap *mVcc = mapPhys(kVideoCcBase, 0x10000u, &vcc);
    IOMemoryMap *mVen = mapPhys(kVenusBase, 0x100000u, &venus);
    if (!mGcc || !mVcc || !mVen) {
        g.stage = 0xFFFFFFF1u;
        g.err = -12;
        if (mGcc) mGcc->release();
        if (mVcc) mVcc->release();
        if (mVen) mVen->release();
        __atomic_store_n(&g.started, 0u, __ATOMIC_RELEASE);
        return;
    }

    const bool ahbOk = enableCbcr(gcc, kGccVideoAhbCbcr, &g.gccAhbVal);
    if (!ahbOk) {
        g.err = -102;
        IOLog("[OPD2101 venus] GCC_VIDEO_AHB_CLK timeout val=0x%08x\n", g.gccAhbVal);
        mGcc->release();
        mVcc->release();
        mVen->release();
        __atomic_store_n(&g.started, 0u, __ATOMIC_RELEASE);
        return;
    }
    (void)enableCbcr(gcc, kGccVideoAxi0Cbcr, nullptr);
    (void)enableCbcr(gcc, kGccVideoXoCbcr, nullptr);

    (void)enableCbcr(vcc, kVccAhbCbcr, nullptr);
    (void)enableCbcr(vcc, kVccXoCbcr, nullptr);
    (void)enableVideoPll0AndRoot(vcc);
    const bool mvs0cOk = enableGdsc(vcc, kVccMvs0cGdscr, &g.mvs0cGdscr);
    g.mvs0cOk = mvs0cOk;
    (void)enableCbcr(vcc, kVccMvs0cCbcr, nullptr);
    g.mvs0Gdscr = rd32(vcc, kVccMvs0Gdscr);
    const bool mvs0Ok = (g.mvs0Gdscr & (1u << 31)) != 0u;
    g.stage = 1;
    if (mvs0cOk) {
        g.hwVer = rd32(venus, kVenusHwVer);
    }
    IOLog("[OPD2101 venus] mmcx=%u(idx=%u) mx=%u gcc_ahb=0x%08x mvs0c=0x%08x(%d) mvs0=0x%08x(%d) hwver=0x%08x\n",
          g.mmcxOk, g.mmcxIdx, g.mxOk, g.gccAhbVal,
          g.mvs0cGdscr, mvs0cOk ? 1 : 0, g.mvs0Gdscr, mvs0Ok ? 1 : 0, g.hwVer);

    do {
        J716fFat16File mdtFile = {};
        bool isSplit = false;
        int rc = scanModemForVenus(&mdtFile, &isSplit);
        g.stage = 2;
        if (rc != 0 || !g.fwFound) {
            IOLog("[OPD2101 venus] firmware not found rc=%d\n", rc);
            scanVenusSmmu();
            break;
        }

        const size_t metaAlloc = ((mdtFile.size + 4095u) & ~4095u);
        IOBufferMemoryDescriptor *metaBuf = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous, metaAlloc, 0xFFFFFFF000ULL);
        if (!metaBuf || metaBuf->prepare() != kIOReturnSuccess) {
            if (metaBuf) metaBuf->release();
            g.err = -12;
            break;
        }
        uint8_t *metaVa = static_cast<uint8_t *>(metaBuf->getBytesNoCopy());
        bzero(metaVa, metaAlloc);
        addr64_t segLen = 0;
        const uint64_t metaPa = metaBuf->getPhysicalSegment(0, &segLen);
        rc = j716f_fat16_read(&gVol, &mdtFile, 0, metaVa, mdtFile.size);
        if (rc != 0) {
            g.err = rc;
            metaBuf->complete();
            metaBuf->release();
            break;
        }
        cleanCache(metaVa, metaAlloc);

        // Parse ELF headers directly from in-memory metaVa (zero extra FAT16 scanning)
        QcomMdtImage mdt = {};
        MemReadCtx mctx = {metaVa, mdtFile.size};
        rc = qcom_mdt_parse(&mdt, mdtFile.size, memMdtRead, &mctx);
        if (rc != 0) {
            g.err = rc;
            IOLog("[OPD2101 venus] qcom_mdt_parse(mem) rc=%d\n", rc);
            metaBuf->complete();
            metaBuf->release();
            break;
        }
        g.fwPieces = mdt.count;
        g.fwBytes = static_cast<uint32_t>(mdt.max_address - mdt.min_address);
        g.span = qcom_mdt_span(&mdt);
        IOLog("[OPD2101 venus] mdt segs=%u min=0x%llx max=0x%llx reloc=%u span=0x%llx\n",
              mdt.count,
              static_cast<unsigned long long>(mdt.min_address),
              static_cast<unsigned long long>(mdt.max_address),
              mdt.relocatable,
              static_cast<unsigned long long>(g.span));
        if (g.span == 0u || g.span > kPilVideoSize) {
            IOLog("[OPD2101 venus] span invalid 0x%llx (max=0x%llx), refuse\n",
                  static_cast<unsigned long long>(g.span),
                  static_cast<unsigned long long>(kPilVideoSize));
            g.err = -34;
            metaBuf->complete();
            metaBuf->release();
            break;
        }

        // 1) PAS_INIT_IMAGE(9, metaPa)
        IOLog("[OPD2101 venus] PAS_INIT_IMAGE start pas=%u metaPa=0x%llx span=0x%llx\n",
              kPasVenus, static_cast<unsigned long long>(metaPa), static_cast<unsigned long long>(g.span));
        ScmRes sr = callPasScm(QCOM_SCM_PAS_INIT_IMAGE,
                               qcom_scm_args(2u, QCOM_SCM_VAL, QCOM_SCM_RW, 0u),
                               kPasVenus, metaPa, 0u);
        g.pasResumes += sr.resumes;
        g.pasInitX1 = static_cast<uint32_t>(sr.x1);
        g.pasInitRc = (sr.x0 == 0 && sr.x1 == 0) ? 0 : static_cast<int32_t>(sr.x0 ? sr.x0 : -static_cast<int64_t>(sr.x1));
        IOLog("[OPD2101 venus] PAS_INIT_IMAGE done x0=%lld x1=0x%llx res=%u rc=%d\n",
              static_cast<long long>(sr.x0), static_cast<unsigned long long>(sr.x1), sr.resumes, g.pasInitRc);

        // 2) PAS_MEM_SETUP(9, kPilVideoPa, span)
        if (g.pasInitRc == 0) {
            sr = callPasScm(QCOM_SCM_PAS_MEM_SETUP,
                            qcom_scm_args(3u, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL),
                            kPasVenus, kPilVideoPa, g.span);
            g.pasResumes += sr.resumes;
            g.pasSetupX1 = static_cast<uint32_t>(sr.x1);
            g.pasSetupRc = (sr.x0 == 0 && sr.x1 == 0) ? 0 : static_cast<int32_t>(sr.x0 ? sr.x0 : -static_cast<int64_t>(sr.x1));
            IOLog("[OPD2101 venus] PAS_MEM_SETUP done x0=%lld x1=0x%llx res=%u rc=%d\n",
                  static_cast<long long>(sr.x0), static_cast<unsigned long long>(sr.x1), sr.resumes, g.pasSetupRc);
        }

        // 3) Copy loadable segments into PIL_VIDEO carveout using qcom_mdt_place, unmap before AUTH
        if (g.pasInitRc == 0 && g.pasSetupRc == 0) {
            IODeviceMemory *pilMem = IODeviceMemory::withRange(kPilVideoPa, kPilVideoSize);
            IOMemoryMap *pilMap = pilMem ? pilMem->map(kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;
            if (pilMem) pilMem->release();
            if (!pilMap) {
                g.err = -12;
                metaBuf->complete();
                metaBuf->release();
                break;
            }
            uint8_t *pilVa = reinterpret_cast<uint8_t *>(pilMap->getVirtualAddress());
            bzero(pilVa, kPilVideoSize);
            if (isSplit) {
                for (unsigned i = 0; i < mdt.count; ++i) {
                    const QcomMdtSegment *seg = &mdt.segment[i];
                    if (!seg->load) continue;
                    uint64_t off = 0u;
                    if (mdt.relocatable) off = seg->address - mdt.min_address;
                    else if (seg->address >= kPilVideoPa) off = seg->address - kPilVideoPa;
                    else continue;
                    if (off + seg->memory_size > kPilVideoSize) continue;
                    if (seg->file_size > 0u) {
                        char ppath[48];
                        snprintf(ppath, sizeof(ppath), "/image/venus.b%02u", i);
                        J716fFat16File pf = {};
                        if (j716f_fat16_find(&gVol, ppath, &pf) == 0 && off + pf.size <= kPilVideoSize) {
                            (void)j716f_fat16_read(&gVol, &pf, 0, pilVa + off, pf.size);
                        }
                    }
                }
            } else {
                const size_t n = mdtFile.size <= kPilVideoSize ? mdtFile.size : kPilVideoSize;
                memcpy(pilVa, metaVa, n);
            }
            cleanCache(pilVa, kPilVideoSize);
            pilMap->release();

            // 4) PAS_AUTH_AND_RESET(9)
            sr = callPasScm(QCOM_SCM_PAS_AUTH_AND_RESET,
                            qcom_scm_args(1u, QCOM_SCM_VAL, 0u, 0u),
                            kPasVenus, 0u, 0u);
            g.pasResumes += sr.resumes;
            g.pasAuthX1 = static_cast<uint32_t>(sr.x1);
            g.pasAuthRc = (sr.x0 == 0 && sr.x1 == 0) ? 0 : static_cast<int32_t>(sr.x0 ? sr.x0 : -static_cast<int64_t>(sr.x1));
            IOLog("[OPD2101 venus] PAS_AUTH_AND_RESET done x0=%lld x1=0x%llx res=%u rc=%d\n",
                  static_cast<long long>(sr.x0), static_cast<unsigned long long>(sr.x1), sr.resumes, g.pasAuthRc);
        }

        metaBuf->complete();
        metaBuf->release();
        g.stage = 3;

        // Read-only status & SMMU scan ONLY; HFI handshake is gated behind `video.hfi`
        scanVenusSmmu();
        if (g.pasAuthRc == 0 && mvs0cOk) {
            g.tzCpuSts = rd32(venus, kVenusTzCpuStatus);
            g.sciaArg0 = rd32(venus, kVenusSciaArg0);
        }
        g.stage = 4;
        IOLog("[OPD2101 venus] pas-done stg=4 pas=(%d,%d,%d) res=%u smmu=(slot=%d,s2=%08x) tz=0x%08x scia=0x%08x\n",
              g.pasInitRc, g.pasSetupRc, g.pasAuthRc, g.pasResumes,
              static_cast<int>(g.smmuSlot), g.smmuS2cr, g.tzCpuSts, g.sciaArg0);
    } while (0);

    mGcc->release();
    mVcc->release();
    mVen->release();
    __atomic_store_n(&g.started, 0u, __ATOMIC_RELEASE);
}

volatile HfiQueueHeader *queueHeader(uint8_t *base, uint32_t idx) {
    return reinterpret_cast<volatile HfiQueueHeader *>(
        base + sizeof(HfiQueueTableHeader) + idx * sizeof(HfiQueueHeader));
}

uint8_t *queueMem(uint8_t *base, uint32_t idx) {
    return base + kIfaceQTableSize + idx * kIfaceQSize;
}

int hfiWriteCmdQ(volatile uint32_t *venus, uint8_t *ucVa, const void *pkt, uint32_t bytes) {
    if (!ucVa || bytes == 0 || (bytes & 3u) != 0) return -22;
    const uint32_t dwords = bytes >> 2;
    volatile HfiQueueHeader *q = queueHeader(ucVa, kIfaceQCmdIdx);
    uint8_t *qmem = queueMem(ucVa, kIfaceQCmdIdx);
    const uint32_t rd = q->read_idx;
    const uint32_t wr = q->write_idx;
    const uint32_t qsize = q->q_size;
    barrier();
    if (qsize == 0 || qsize > kIfaceQSize / 4u) return -22;
    const uint32_t empty = (wr >= rd) ? (qsize - (wr - rd)) : (rd - wr);
    if (empty <= dwords) {
        q->tx_req = 1u;
        barrier();
        return -28;
    }
    q->tx_req = 0u;
    barrier();
    uint32_t newWr = wr + dwords;
    const uint8_t *src = static_cast<const uint8_t *>(pkt);
    if (newWr < qsize) {
        memcpy(qmem + (wr << 2), src, bytes);
    } else {
        newWr -= qsize;
        const uint32_t first = (dwords - newWr) << 2;
        memcpy(qmem + (wr << 2), src, first);
        memcpy(qmem, src + first, newWr << 2);
    }
    barrier();
    q->write_idx = newWr;
    barrier();
    if (g.ringAlways || q->rx_req) {
        wr32(venus, kVenusSoftIntV6, 1u);
    } else {
        g.ringSkip = g.ringSkip + 1u;
        g.ringSkipLastType = (dwords >= 2u)
            ? *reinterpret_cast<const uint32_t *>(static_cast<const uint8_t *>(pkt) + 4)
            : 0u;
    }
    return 0;
}

int hfiReadMsgQ(volatile uint32_t *venus, uint8_t *ucVa, uint8_t *outBuf, uint32_t cap) {
    if (!ucVa || !outBuf || cap < 8u) return -22;
    volatile HfiQueueHeader *q = queueHeader(ucVa, kIfaceQMsgIdx);
    uint8_t *qmem = queueMem(ucVa, kIfaceQMsgIdx);
    const uint32_t rd = q->read_idx;
    const uint32_t wr = q->write_idx;
    const uint32_t qsize = q->q_size;
    barrier();
    if (qsize == 0 || qsize > kIfaceQSize / 4u) return -22;
    if (rd == wr) {
        q->rx_req = 1u;
        barrier();
        return 0;
    }
    uint32_t pktSize = 0;
    memcpy(&pktSize, qmem + (rd << 2), 4u);
    const uint32_t dwords = pktSize >> 2;
    if (dwords == 0 || (dwords << 2) > cap || rd > qsize) {
        q->read_idx = wr;
        barrier();
        return -74;
    }
    uint32_t newRd = rd + dwords;
    if (newRd < qsize) {
        memcpy(outBuf, qmem + (rd << 2), dwords << 2);
    } else {
        newRd -= qsize;
        const uint32_t first = (dwords - newRd) << 2;
        memcpy(outBuf, qmem + (rd << 2), first);
        memcpy(outBuf + first, qmem, newRd << 2);
    }
    barrier();
    q->read_idx = newRd;
    barrier();
    const uint32_t nr = q->read_idx;
    const uint32_t nw = q->write_idx;
    q->rx_req = (nr != nw) ? 0u : 1u;
    const uint32_t txReq = q->tx_req;
    barrier();
    if (txReq) {
        wr32(venus, kVenusSoftIntV6, 1u);
    }
    return static_cast<int>(dwords << 2);
}

void venusHfiThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 venus-hfi");
    if (g.pasAuthRc != 0 || !g.mvs0cOk) {
        g.err = -103;
        IOLog("[OPD2101 venus] HFI refused: run video.pas first (pasAuth=%d mvs0c=%u)\n",
              g.pasAuthRc, g.mvs0cOk ? 1u : 0u);
        __atomic_store_n(&g.hfiStarted, 0u, __ATOMIC_RELEASE);
        return;
    }

    // Use dedicated 3 MiB 1 MiB-aligned <4 GiB slice reserved from early WCN DMA arena.
    if (!gUcMap || !gUcVa) {
        uint64_t ucPa = 0;
        uint64_t ucBytes = 0;
        if (&j716f_venus_dma_arena && j716f_venus_dma_arena(&ucPa, &ucBytes) &&
            ucPa && ucBytes >= kUcRegionSize && (ucPa & 0xFFFFFULL) == 0ULL &&
            ucPa + kUcRegionSize <= 0x100000000ULL) {
            IODeviceMemory *ucMem = IODeviceMemory::withRange(ucPa, kUcRegionSize);
            IOMemoryMap *ucMap = ucMem ? ucMem->map(kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;
            if (ucMem) ucMem->release();
            if (ucMap) {
                gUcMap = ucMap;
                gUcVa = reinterpret_cast<uint8_t *>(ucMap->getVirtualAddress());
                gUcPa = ucPa;
            }
        }
    }
    g.ucPa = static_cast<uint32_t>(gUcPa);
    IOLog("[OPD2101 venus] hfi step1 ucPa=0x%llx size=0x%zx qsz=0x%x\n",
          static_cast<unsigned long long>(gUcPa), kUcRegionSize, kAlignedQueueSize);
    if (!gUcPa || !gUcVa || gUcPa >= 0x100000000ULL) {
        g.err = -12;
        IOLog("[OPD2101 venus] HFI aborted: 3 MiB aligned venus DMA arena unavailable\n");
        __atomic_store_n(&g.hfiStarted, 0u, __ATOMIC_RELEASE);
        return;
    }

    // Initialize HFI queue table + 3 queues + SFR after choosing Stage-1 IOVA (or PA fallback).
    if (!gSmmuMap || !gSmmuVa) {
        volatile uint32_t *smmuTmp = nullptr;
        IOMemoryMap *mTmp = mapPhys(kAppsSmmuBase, kAppsSmmuSize, &smmuTmp);
        if (!mTmp || !smmuTmp) {
            if (mTmp) mTmp->release();
            g.err = -12;
            __atomic_store_n(&g.hfiStarted, 0u, __ATOMIC_RELEASE);
            return;
        }
        gSmmuMap = mTmp;
        gSmmuVa = smmuTmp;
    }
    volatile uint32_t *smmu = gSmmuVa;
    const uint32_t idr1 = rd32(smmu, 0x24u);
    const unsigned smmuPages = 1u << (((idr1 >> 28) & 7u) + 1u);

    uint32_t slot = 0, bank = 0, ucBaseAddr = static_cast<uint32_t>(gUcPa);
    IOLockLock(ensureVenusLock());
    const int s1rc = setupVenusStage1(smmu, &slot, &bank, &ucBaseAddr);
    IOLockUnlock(ensureVenusLock());
    if (s1rc != 0) {
        IOLog("[OPD2101 venus] stage1 failed rc=%d, falling back to bypass\n", s1rc);
        struct smmu_io sio = {const_cast<uint32_t *>(smmu), smmuRdCb, smmuWrCb};
        struct smmu_plan plan = smmu_plan_bypass(&sio, kVenusNsSid, gUcPa, kUcRegionSize);
        const char *err = smmu_configure_bypass(&sio, &plan, kVenusNsSid);
        if (err != nullptr) {
            snprintf(g.smmuErr, sizeof(g.smmuErr), "%s", err);
            g.smmuBypassOk = 0u;
            g.err = -104;
            IOLog("[OPD2101 venus] SMMU bypass failed: %s (slot=%u bank=%u)\n", err, plan.slot, plan.bank);
            __atomic_store_n(&g.hfiStarted, 0u, __ATOMIC_RELEASE);
            return;
        }
        const uint32_t smrVal = 0x80000000u | (static_cast<uint32_t>(kVenusNsSidMask) << 16) | kVenusNsSid;
        wr32(smmu, 0x800u + plan.slot * 4u, smrVal);
        slot = plan.slot;
        bank = plan.bank;
        ucBaseAddr = static_cast<uint32_t>(gUcPa);
        gUcIova = ucBaseAddr;
    }
    g.smmuBypassOk = 1u;
    g.smmuSlot = slot;
    g.smmuSmr = rd32(smmu, 0x800u + slot * 4u);
    g.smmuS2cr = bank;
    const uint32_t preGfsr = rd32(smmu, 0x48u);
    if (preGfsr != 0u) wr32(smmu, 0x48u, preGfsr);
    IOLog("[OPD2101 venus] hfi step4 smmu ok mode=%s slot=%u bank=%u smr=0x%08x uc_da=0x%08x\n",
          gStage1Active ? "s1" : "bypass", slot, bank, g.smmuSmr, ucBaseAddr);

    // Initialize HFI queue table + 3 queues + SFR per mainline venus_interface_queues_init().
    bzero(gUcVa, kAlignedQueueSize + kSfrSize);
    auto *tbl = reinterpret_cast<HfiQueueTableHeader *>(gUcVa);
    tbl->version = 0u;
    tbl->size = kIfaceQTableSize;
    tbl->qhdr0_offset = sizeof(HfiQueueTableHeader);
    tbl->qhdr_size = sizeof(HfiQueueHeader);
    tbl->num_q = kIfaceQNum;
    tbl->num_active_q = kIfaceQNum;
    for (uint32_t i = 0; i < kIfaceQNum; ++i) {
        volatile HfiQueueHeader *qh = queueHeader(gUcVa, i);
        qh->status = 1u;
        qh->start_addr = ucBaseAddr + kIfaceQTableSize + i * kIfaceQSize;
        qh->type = kIfaceQDfltQhdr | i;
        qh->q_size = kIfaceQSize / 4u;
        qh->pkt_size = 0u;
        qh->pkt_drop_cnt = 0u;
        qh->rx_wm = 1u;
        qh->tx_wm = 1u;
        qh->rx_req = (i == kIfaceQDbgIdx) ? 0u : 1u;
        qh->tx_req = 0u;
        qh->rx_irq_status = 0u;
        qh->tx_irq_status = 0u;
        qh->read_idx = 0u;
        qh->write_idx = 0u;
    }
    const uint32_t sfrAddr32 = ucBaseAddr + kAlignedQueueSize;
    *reinterpret_cast<volatile uint32_t *>(gUcVa + kAlignedQueueSize) = kSfrSize;
    cleanCache(gUcVa, kAlignedQueueSize + kSfrSize);
    barrier();

    if (!gVenusMap || !gVenusVa) {
        volatile uint32_t *venTmp = nullptr;
        IOMemoryMap *mVenTmp = mapPhys(kVenusBase, 0x100000u, &venTmp);
        if (mVenTmp && venTmp) {
            gVenusMap = mVenTmp;
            gVenusVa = venTmp;
        } else if (mVenTmp) {
            mVenTmp->release();
        }
    }
    volatile uint32_t *venus = gVenusVa;
    if (venus) {
        const uint32_t ucAddr32 = ucBaseAddr;
        wr32(venus, kVenusCoreClkCfg, 0u);
        IOLog("[OPD2101 venus] hfi step5 write UC_REGION/SCIA/SFR uc=0x%08x sfr=0x%08x\n",
              ucAddr32, sfrAddr32);
        wr32(venus, kVenusUcRegionAddr, ucAddr32);
        wr32(venus, kVenusUcRegionSize, static_cast<uint32_t>(kUcRegionSize));
        wr32(venus, kVenusSciaArg2, ucAddr32);
        wr32(venus, kVenusSciaArg1, 1u);
        wr32(venus, kVenusSfrAddr, sfrAddr32);
        uint32_t mask = rd32(venus, kVenusIntrMask);
        wr32(venus, kVenusIntrMask, mask & ~((1u << 3) | (1u << 2)));
        IOLog("[OPD2101 venus] hfi step6 write VIDC_CTRL_INIT=1 mask=0x%08x\n", mask);
        wr32(venus, kVenusVidcCtrlInit, 1u);
        IOLog("[OPD2101 venus] hfi step7 polling SCIACMDARG0 (up to 2000ms)\n");
        g.sciaArg0 = 0u;
        for (unsigned i = 0; i < 400u; ++i) {
            g.sciaArg0 = rd32(venus, kVenusSciaArg0);
            if (g.sciaArg0 != 0u) break;
            IOSleep(5);
        }
        g.tzCpuSts = rd32(venus, kVenusTzCpuStatus);
        g.intrStatus = rd32(venus, kVenusIntrStatus);
        const uint32_t cbFsr = rd32(smmu, (smmuPages + bank) * 4096u + 0x58u);
        g.smmuGfsr = rd32(smmu, 0x48u);
        g.smmuGfsynr1 = rd32(smmu, 0x54u);
        IOLog("[OPD2101 venus] hfi step8 poll done scia=0x%08x intr=0x%08x tz=0x%08x cb%u_fsr=0x%08x gfsr=(0x%08x,0x%08x)\n",
              g.sciaArg0, g.intrStatus, g.tzCpuSts, bank, cbFsr, g.smmuGfsr, g.smmuGfsynr1);
        wr32(venus, kVenusH2xSoftIntEn, 1u);
        wr32(venus, kVenusX2Rpmh, 0u);
        g.stage = 5;

        if ((g.sciaArg0 & 0xfeu) == 0u && (g.sciaArg0 & 1u) != 0u) {
            uint8_t msgBuf[1024];
            const uint32_t sysInitPkt[3] = {12u, kHfiCmdSysInit, kHfiVideoArchOx};
            const int wrc = hfiWriteCmdQ(venus, gUcVa, sysInitPkt, sizeof(sysInitPkt));
            IOLog("[OPD2101 venus] HFI_CMD_SYS_INIT write rc=%d\n", wrc);
            if (wrc == 0) {
                for (unsigned i = 0; i < 400u; ++i) {
                    const uint32_t ist = rd32(venus, kVenusIntrStatus);
                    if (ist & ((1u << 2) | (1u << 3))) {
                        wr32(venus, kVenusA2hSoftIntClr, 1u);
                        wr32(venus, kVenusIntrClear, ist);
                    }
                    bzero(msgBuf, sizeof(msgBuf));
                    const int rlen = hfiReadMsgQ(venus, gUcVa, msgBuf, sizeof(msgBuf));
                    if (rlen >= 12) {
                        uint32_t w[3] = {};
                        memcpy(w, msgBuf, 12u);
                        g.sysInitMsgType = w[1];
                        g.sysInitErr = w[2];
                        g.sysInitCount++;
                        IOLog("[OPD2101 venus] SYS_INIT rsp len=%d type=0x%x err=%u\n", rlen, w[1], w[2]);
                        if (w[1] == 0x20001u) break;
                    }
                    IOSleep(2);
                }
            }

            const uint32_t pwrPkt[5] = {20u, 0x10005u, 1u, kHfiPropSysPowerCtrl, 1u};
            const int prc = hfiWriteCmdQ(venus, gUcVa, pwrPkt, sizeof(pwrPkt));
            IOLog("[OPD2101 venus] HFI_PROPERTY_SYS_CODEC_POWER_PLANE_CTRL=1 write rc=%d\n", prc);
            {
                char vbuf[256];
                vbuf[0] = '\0';
                (void)opd2101_venus_vcodec0_power(2, vbuf, sizeof(vbuf));
                IOLog("[OPD2101 venus] auto vcodec0(2): %s\n", vbuf);
            }

            const uint32_t getVerPkt[4] = {16u, kHfiCmdSysGetProp, 1u, kHfiPropSysImgVer};
            const int vrc = hfiWriteCmdQ(venus, gUcVa, getVerPkt, sizeof(getVerPkt));
            IOLog("[OPD2101 venus] HFI_CMD_SYS_GET_PROPERTY(ver) write rc=%d\n", vrc);
            if (vrc == 0) {
                for (unsigned i = 0; i < 400u; ++i) {
                    const uint32_t ist = rd32(venus, kVenusIntrStatus);
                    if (ist & ((1u << 2) | (1u << 3))) {
                        wr32(venus, kVenusA2hSoftIntClr, 1u);
                        wr32(venus, kVenusIntrClear, ist);
                    }
                    bzero(msgBuf, sizeof(msgBuf));
                    const int rlen = hfiReadMsgQ(venus, gUcVa, msgBuf, sizeof(msgBuf));
                    if (rlen >= 16) {
                        uint32_t type = 0;
                        memcpy(&type, msgBuf + 4, 4u);
                        if (type == 0x2000au) {
                            char s[64] = {};
                            size_t k = 0;
                            for (int j = 16; j < rlen && k + 1 < sizeof(s); ++j) {
                                const uint8_t ch = msgBuf[j];
                                if (ch >= 0x20 && ch <= 0x7e) s[k++] = static_cast<char>(ch);
                                else if (ch == 0 && k > 0) break;
                            }
                            if (k > 0) snprintf(g.fwVerStr, sizeof(g.fwVerStr), "%s", s);
                            IOLog("[OPD2101 venus] SYS_PROP rsp len=%d type=0x%x ver='%s'\n",
                                  rlen, type, g.fwVerStr);
                            break;
                        }
                    }
                    IOSleep(2);
                }
            }
            g.intrStatus = rd32(venus, kVenusIntrStatus);
            // Start background MSGQ polling thread for IrisMedia sessions
            if (__atomic_exchange_n(&gMsgThreadStarted, 1u, __ATOMIC_ACQ_REL) == 0u) {
                thread_t mth = nullptr;
                if (kernel_thread_start(venusMsgThread, nullptr, &mth) == KERN_SUCCESS && mth) {
                    thread_deallocate(mth);
                } else {
                    __atomic_store_n(&gMsgThreadStarted, 0u, __ATOMIC_RELEASE);
                }
            }
        }
    }

    __atomic_store_n(&g.hfiStarted, 0u, __ATOMIC_RELEASE);
}

} // namespace

extern "C" IOLock *opd2101_venus_lock(void) {
    return ensureVenusLock();
}

static volatile uint32_t gForceMsgRxReq = 0;

extern "C" int opd2101_venus_msg_rxreq(int mode) {
    if (mode == 0 || mode == 1) {
        __atomic_store_n(&gForceMsgRxReq, static_cast<uint32_t>(mode), __ATOMIC_RELEASE);
    }
    return static_cast<int>(__atomic_load_n(&gForceMsgRxReq, __ATOMIC_ACQUIRE));
}

extern "C" int opd2101_venus_send_cmd(const void *pkt, uint32_t bytes) {
    if (!gVenusVa || !gUcVa) return -19;
    IOLockLock(ensureVenusLock());
    if (gForceMsgRxReq) {
        // mainline venus_iface_cmdq_write(sync=true) requests a message interrupt for synchronous commands
        volatile HfiQueueHeader *mq = queueHeader(gUcVa, kIfaceQMsgIdx);
        mq->rx_req = 1u;
        barrier();
    }
    const int rc = hfiWriteCmdQ(gVenusVa, gUcVa, pkt, bytes);
    IOLockUnlock(ensureVenusLock());
    return rc;
}

extern "C" void opd2101_venus_set_msg_cb(void (*cb)(const uint8_t *pkt, uint32_t bytes)) {
    IOLockLock(ensureVenusLock());
    gMsgCb = cb;
    IOLockUnlock(ensureVenusLock());
}

extern "C" int opd2101_venus_mmu_map(IOMemoryDescriptor *mem, uint64_t offset, uint64_t length,
                                     uint32_t *outIova, uint32_t *outMapBytes) {
    if (!mem || !length || !outIova || !outMapBytes) return -22;
    const uint64_t pageOff = offset & 4095ULL;
    const uint64_t alignedOff = offset & ~4095ULL;
    const uint64_t mapBytes = (length + pageOff + 4095ULL) & ~4095ULL;
    if (!gStage1Active) {
        // Fallback: return direct physical segment when running in bypass mode
        addr64_t segLen = 0;
        const uint64_t pa = mem->getPhysicalSegment(alignedOff, &segLen);
        if (!pa || segLen < mapBytes || pa >= 0x100000000ULL) return -12;
        *outIova = static_cast<uint32_t>(pa);
        *outMapBytes = static_cast<uint32_t>(mapBytes);
        return 0;
    }
    const size_t maxSegs = static_cast<size_t>(mapBytes / 4096ULL) + 1u;
    struct qcom_iris_segment *segs = static_cast<struct qcom_iris_segment *>(
        IOMallocData(maxSegs * sizeof(struct qcom_iris_segment)));
    if (!segs) return -12;
    size_t nSegs = 0;
    uint64_t cur = alignedOff;
    uint64_t rem = mapBytes;
    while (rem > 0 && nSegs < maxSegs) {
        IOByteCount segLen = 0;
        const addr64_t pa = mem->getPhysicalSegment(cur, &segLen, kIOMemoryMapperNone);
        if (!pa || !segLen) { IOFreeData(segs, maxSegs * sizeof(struct qcom_iris_segment)); return -14; }
        const uint64_t take = (segLen < rem) ? segLen : rem;
        const uint64_t paAligned = pa & ~4095ULL;
        const uint64_t szAligned = (take + 4095ULL) & ~4095ULL;
        if (nSegs > 0 && segs[nSegs - 1].physical + segs[nSegs - 1].bytes == paAligned) {
            segs[nSegs - 1].bytes += szAligned;
        } else {
            segs[nSegs++] = {paAligned, szAligned};
        }
        cur += take;
        rem = (rem > take) ? (rem - take) : 0ULL;
    }
    IOLog("[OPD2101 venus] mmu_map enter bytes=%llu nSegs=%zu\n",
          static_cast<unsigned long long>(mapBytes), nSegs);
    IOLockLock(ensureMmuLock());
    uint32_t iova = 0;
    const int rc = qcom_iris_mmu_map(&gIrisMmu, segs, nSegs, 4096u, &iova);
    IOLockUnlock(ensureMmuLock());
    IOLog("[OPD2101 venus] mmu_map done bytes=%llu nSegs=%zu rc=%d iova=0x%x st=%d\n",
          static_cast<unsigned long long>(mapBytes), nSegs, rc, iova,
          static_cast<int>(gIrisMmu.last_status));
    IOFreeData(segs, maxSegs * sizeof(struct qcom_iris_segment));
    if (rc != 0) return rc;
    *outIova = iova;
    *outMapBytes = static_cast<uint32_t>(mapBytes);
    return 0;
}

extern "C" void opd2101_venus_mmu_unmap(uint32_t iova, uint32_t mapBytes) {
    if (!gStage1Active || !iova || !mapBytes) return;
    IOLockLock(ensureMmuLock());
    (void)qcom_iris_mmu_unmap(&gIrisMmu, iova, mapBytes);
    IOLockUnlock(ensureMmuLock());
}

extern "C" bool opd2101_venus_hfi_ready(void) {
    return (g.stage >= 5u && (g.sciaArg0 & 0xffu) == 1u);
}

extern "C" int opd2101_venus_fw_scan(void) {
    return scanModemForVenus(nullptr, nullptr);
}

extern "C" void opd2101_venus_probe(void) {
    if (__atomic_exchange_n(&g.started, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    thread_t th = nullptr;
    if (kernel_thread_start(venusPasThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    } else {
        __atomic_store_n(&g.started, 0u, __ATOMIC_RELEASE);
    }
}

extern "C" void opd2101_venus_clean_cache(const void *p, size_t len) {
    cleanCache(p, len);
}

extern "C" void opd2101_venus_probe(void);
extern "C" void opd2101_venus_hfi_start(void);
extern "C" bool opd2101_venus_hfi_ready(void);
extern "C" void opd2101_vt_paravirt_static_init(void) __asm__("__GLOBAL__sub_I_VtParavirt.cpp") __attribute__((weak_import));
extern "C" int vt_paravirt_attach(void) __attribute__((weak_import));

extern "C" int opd2101_venus_vcodec0_power(int mode, char *out, size_t cap);

namespace {
volatile uint32_t gAutostartDone = 0;

void venusAutostartThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 venus-auto");
    IOSleep(15000);
    opd2101_venus_probe();
    for (unsigned i = 0; i < 100u; ++i) {
        if (g.pasAuthRc == 0 && g.stage >= 3u) break;
        IOSleep(100);
    }
    if (g.pasAuthRc != 0 || g.stage < 3u) {
        IOLog("[OPD2101 venus] autostart skipped: pasAuth=%d stg=%u err=%d\n",
              g.pasAuthRc, g.stage, g.err);
        return;
    }
    opd2101_venus_hfi_start();
    for (unsigned i = 0; i < 80u; ++i) {
        if (opd2101_venus_hfi_ready()) break;
        IOSleep(100);
    }
    if (!opd2101_venus_hfi_ready()) {
        IOLog("[OPD2101 venus] autostart hfi not ready: stg=%u scia=0x%x err=%d\n",
              g.stage, g.sciaArg0, g.err);
        return;
    }
    int vtRc = -1;
    if (&vt_paravirt_attach) vtRc = vt_paravirt_attach();
    IOLog("[OPD2101 venus] autostart ready vt_rc=%d s1=%u ver=%s\n",
          vtRc, gStage1Active ? 1u : 0u, g.fwVerStr[0] ? g.fwVerStr : "-");
}
} // namespace

extern "C" void opd2101_venus_autostart(void) {
    if (__atomic_exchange_n(&gAutostartDone, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    thread_t th = nullptr;
    if (kernel_thread_start(venusAutostartThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    } else {
        __atomic_store_n(&gAutostartDone, 0u, __ATOMIC_RELEASE);
    }
}

extern "C" void opd2101_venus_hfi_start(void) {
    if (__atomic_exchange_n(&g.hfiStarted, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    thread_t th = nullptr;
    if (kernel_thread_start(venusHfiThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    } else {
        __atomic_store_n(&g.hfiStarted, 0u, __ATOMIC_RELEASE);
    }
}

extern "C" int opd2101_venus_ring_mode(int setVal) {
    if (setVal == 0 || setVal == 1) {
        __atomic_store_n(&g.ringAlways, static_cast<uint32_t>(setVal), __ATOMIC_RELEASE);
    }
    return static_cast<int>(__atomic_load_n(&g.ringAlways, __ATOMIC_ACQUIRE));
}

static uint32_t gSmmuVaPages() {
    if (!gSmmuVa) return 1u;
    const uint32_t idr1 = rd32(gSmmuVa, 0x24u);
    return 2u << ((idr1 >> 28) & 7u);
}

extern "C" void opd2101_venus_snapshot(char *out, size_t cap) {
    if (!out || cap < 64u) return;
    snprintf(out, cap,
             "[usb] VENUS: stg=%u err=%d mmcx=(%u,%u) mx=%u mm=(%u,%u) gcc_ahb=0x%08x hwver=0x%08x "
             "mvs=(0x%08x,0x%08x) fw=%u(pcs=%u,%uB) pas=(%d,%d,%d) res=%u "
             "smmu=(slot=%d,smr=0x%08x,s2=0x%08x,s1=%u,ok=%u) uc=0x%08x scia=0x%08x intr=0x%08x tz=0x%08x "
             "gfsr=(0x%x,0x%x) sys=(0x%x,err=%u,n=%u) ring=(%u,0x%x,%u) cb=(fsr=0x%x,far=0x%x) ver=%s\r\n",
             g.stage, g.err, g.mmcxOk, g.mmcxIdx, g.mxOk, g.mm2Ok, g.mm3Ok, g.gccAhbVal, g.hwVer,
             g.mvs0cGdscr, g.mvs0Gdscr, g.fwFound, g.fwPieces, g.fwBytes,
             g.pasInitRc, g.pasSetupRc, g.pasAuthRc, g.pasResumes,
             static_cast<int>(g.smmuSlot), g.smmuSmr, g.smmuS2cr,
             gStage1Active ? 1u : 0u, g.smmuBypassOk,
             g.ucPa, g.sciaArg0, g.intrStatus, g.tzCpuSts,
             g.smmuGfsr, g.smmuGfsynr1,
             g.sysInitMsgType, g.sysInitErr, g.sysInitCount,
             g.ringSkip, g.ringSkipLastType, g.ringAlways,
             (gSmmuVa && g.smmuS2cr) ? rd32(gSmmuVa, (gSmmuVaPages() + g.smmuS2cr) * 4096u + 0x58u) : 0u,
             (gSmmuVa && g.smmuS2cr) ? rd32(gSmmuVa, (gSmmuVaPages() + g.smmuS2cr) * 4096u + 0xf8u) : 0u,
             g.fwVerStr[0] ? g.fwVerStr : "-");
}


// ---- v132: Camera Stage-1 SMMU domain (maps scattered pages to a contiguous IOVA for IFE-lite DMA) ----
extern "C" int opd2101_venus_vcodec0_power(int mode, char *out, size_t cap);

namespace {
constexpr unsigned kMaxCamTblPages = 96u;
struct CamTblPage { IOBufferMemoryDescriptor *desc; uint64_t pa; volatile uint64_t *va; };
CamTblPage gCamTblPages[kMaxCamTblPages] = {};
unsigned gCamTblCount = 0;
struct qcom_iris_mmu gCamMmu;
bool gCamS1Active = false;
int gCamS1Bank = -1;
int gCamS1Slots[4] = {-1, -1, -1, -1};
uint32_t gCamS1OldS2cr[4] = {}, gCamS1OldSmr[4] = {};
unsigned gCamS1SlotN = 0;

void *camMmuMemAlloc(void *, size_t bytes) { void *p = IOMallocData(bytes); if (p) bzero(p, bytes); return p; }
void camMmuMemFree(void *, void *ptr, size_t bytes) { if (ptr) IOFreeData(ptr, bytes); }

int camTblPageAlloc(void *, uint64_t *outPa, volatile uint64_t **outVa) {
    if (gCamTblCount >= kMaxCamTblPages) return -1;
    IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        4096u, ((UINT64_C(1) << 36) - 1ULL) & ~4095ULL);
    if (!d || d->prepare() != kIOReturnSuccess) { if (d) d->release(); return -1; }
    IOByteCount segLen = 0;
    const addr64_t pa = d->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    void *va = d->getBytesNoCopy();
    if (!pa || (pa & 4095u) || !va || segLen < 4096u) { d->complete(); d->release(); return -1; }
    bzero(va, 4096u);
    cleanCache(va, 4096u);
    gCamTblPages[gCamTblCount++] = {d, pa, static_cast<volatile uint64_t *>(va)};
    if (outPa) *outPa = pa;
    if (outVa) *outVa = static_cast<volatile uint64_t *>(va);
    return 0;
}
volatile uint64_t *camTblPageFind(void *, uint64_t pa) {
    for (unsigned i = 0; i < gCamTblCount; ++i) if (gCamTblPages[i].pa == pa) return gCamTblPages[i].va;
    return nullptr;
}
int camTblPageOverlaps(void *, uint64_t pa, uint64_t bytes) {
    const uint64_t end = pa + bytes;
    for (unsigned i = 0; i < gCamTblCount; ++i) {
        const uint64_t p0 = gCamTblPages[i].pa, p1 = p0 + 4096u;
        if (pa < p1 && end > p0) return 1;
    }
    return 0;
}
int camTblPagePublish(void *, volatile uint64_t *va, size_t bytes) {
    cleanCache(const_cast<const uint64_t *>(va), bytes);
    return 0;
}
} // namespace

extern "C" int opd2101_cam_smmu_init(void) {
    if (gCamS1Active) return 0;
    if (!gSmmuVa) {
        volatile uint32_t *tmp = nullptr;
        IOMemoryMap *m = mapPhys(kAppsSmmuBase, kAppsSmmuSize, &tmp);
        if (!m || !tmp) { if (m) m->release(); return -12; }
        gSmmuMap = m;
        gSmmuVa = tmp;
    }
    volatile uint32_t *smmu = gSmmuVa;
    const uint32_t idr0 = rd32(smmu, 0x20u), idr1 = rd32(smmu, 0x24u), idr2 = rd32(smmu, 0x28u);
    const unsigned groups = idr0 & 0xffu, banks = idr1 & 0xffu;
    const unsigned pages = 2u << ((idr1 >> 28) & 7u);
    if (!groups || banks < 4u || pages > 128u) return -1;
    const unsigned oas = smmu_bits((idr2 >> 4) & 0xfu);
    if (!oas) return -2;

    bool used[128] = {};
    used[0] = true;
    used[banks - 1] = true;
    for (unsigned i = 0; i < groups && i < 128u; ++i) {
        const uint32_t smr = rd32(smmu, 0x800u + i * 4u);
        if (!(smr & 0x80000000u)) continue;
        const uint32_t s2 = rd32(smmu, 0xc00u + i * 4u);
        if (((s2 >> 16) & 3u) == 0u && (s2 & 0xffu) < 128u) used[s2 & 0xffu] = true;
    }
    int freeBank = -1;
    for (unsigned b = 2u; b + 1u < banks && b < 128u; ++b) {
        if (used[b]) continue;
        if (rd32(smmu, (pages + b) * 4096u) & 1u) continue;
        freeBank = static_cast<int>(b);
        break;
    }
    if (freeBank < 0) { IOLog("[OPD2101 cam] S1: no free context bank\n"); return -3; }

    static const ArmSmmu4KTablePages tp = {nullptr, camTblPageAlloc, camTblPageFind, camTblPageOverlaps};
    static const ArmSmmu4KLiveVisibility vis = {nullptr, camTblPagePublish};
    static const struct qcom_iris_mmu_memory mm = {nullptr, camMmuMemAlloc, camMmuMemFree};
    int rc = qcom_iris_mmu_prepare(&gCamMmu, &mm, &tp, &vis, oas);
    if (rc != 0) { IOLog("[OPD2101 cam] S1 prepare rc=%d st=%d\n", rc, static_cast<int>(gCamMmu.last_status)); return rc; }
    gCamMmu.context.id0 = idr0;
    gCamMmu.context.id2 = idr2;
    ArmSmmu4KIo io = {const_cast<uint32_t *>(smmu), kAppsSmmuSize,
                      mmuIoRead32, mmuIoRead64, mmuIoWrite32, mmuIoWrite64, mmuIoBarrier};
    rc = qcom_iris_mmu_program(&gCamMmu, &io, static_cast<unsigned>(freeBank), 0x43u, 10000u);
    if (rc != 0) { IOLog("[OPD2101 cam] S1 program bank=%d rc=%d st=%d\n", freeBank, rc, static_cast<int>(gCamMmu.last_status)); return rc; }

    // This SMMU cannot match SMR ID bit 0 (exact 0x801 / 0x841 writes are refused).
    // mask 0x401 (ignore bit0 and bit10): 0x800/0x401 covers {0x800,0x801,0xc00,0xc01},
    // 0x840/0x401 covers {0x840,0x841,0xc40,0xc41} -> all 8 FDT msm_cam_smmu_ife streams with 2 SMRs.
    const uint32_t baseSids[2] = {0x800u, 0x840u};
    unsigned slotCursor = 0, nSlots = 0;
    for (unsigned k = 0; k < 2u; ++k) {
        while (slotCursor < groups && slotCursor < 128u &&
               (rd32(smmu, 0x800u + slotCursor * 4u) & 0x80000000u)) ++slotCursor;
        if (slotCursor >= groups || slotCursor >= 128u) break;
        const unsigned slot = slotCursor++;
        const uint32_t oldS2 = rd32(smmu, 0xc00u + slot * 4u), oldSmr = rd32(smmu, 0x800u + slot * 4u);
        const uint32_t wantSmr = 0x80000000u | (0x400u << 16) | baseSids[k];
        wr32(smmu, 0xc00u + slot * 4u, static_cast<uint32_t>(freeBank));
        wr32(smmu, 0x800u + slot * 4u, wantSmr);
        if (rd32(smmu, 0x800u + slot * 4u) != wantSmr ||
            rd32(smmu, 0xc00u + slot * 4u) != static_cast<uint32_t>(freeBank)) {
            IOLog("[OPD2101 cam] S1 SMR slot=%u base=0x%x/mask401 refused (smr=0x%x s2cr=0x%x)\n",
                  slot, baseSids[k], rd32(smmu, 0x800u + slot * 4u), rd32(smmu, 0xc00u + slot * 4u));
            wr32(smmu, 0x800u + slot * 4u, 0u);
            wr32(smmu, 0xc00u + slot * 4u, oldS2);
            continue;
        }
        gCamS1Slots[nSlots] = static_cast<int>(slot);
        gCamS1OldS2cr[nSlots] = oldS2;
        gCamS1OldSmr[nSlots] = oldSmr;
        ++nSlots;
    }
    gCamS1SlotN = nSlots;
    if (!nSlots) { IOLog("[OPD2101 cam] S1: no SMR routed\n"); return -4; }
    gCamS1Bank = freeBank;
    gCamS1Active = true;
    IOLog("[OPD2101 cam] S1 ACTIVE bank=%d slots=%u asid=0x43\n", freeBank, nSlots);
    return 0;
}

extern "C" int opd2101_cam_smmu_map(IOMemoryDescriptor *mem, uint32_t length, uint32_t *outIova, uint32_t *outMapBytes) {
    if (!gCamS1Active || !mem || !length || !outIova || !outMapBytes) return -22;
    const uint32_t mapBytes = (length + 4095u) & ~4095u;
    const size_t maxSegs = static_cast<size_t>(mapBytes / 4096u) + 1u;
    struct qcom_iris_segment *segs = static_cast<struct qcom_iris_segment *>(
        IOMallocData(maxSegs * sizeof(struct qcom_iris_segment)));
    if (!segs) return -12;
    size_t nSegs = 0;
    uint64_t cur = 0, rem = mapBytes;
    while (rem > 0 && nSegs < maxSegs) {
        IOByteCount segLen = 0;
        const addr64_t pa = mem->getPhysicalSegment(cur, &segLen, kIOMemoryMapperNone);
        if (!pa || !segLen) { IOFreeData(segs, maxSegs * sizeof(struct qcom_iris_segment)); return -14; }
        const uint64_t take = (segLen < rem) ? segLen : rem;
        const uint64_t paAligned = pa & ~4095ULL;
        const uint64_t szAligned = (take + ((pa & 4095ULL) ? 4096ULL : 0ULL) + 4095ULL) & ~4095ULL;
        if (nSegs > 0 && segs[nSegs - 1].physical + segs[nSegs - 1].bytes == paAligned) {
            segs[nSegs - 1].bytes += szAligned;
        } else if (nSegs < maxSegs) {
            segs[nSegs++] = {paAligned, szAligned};
        }
        cur += take;
        rem = (rem > take) ? (rem - take) : 0ULL;
    }
    uint32_t iova = 0;
    const int rc = qcom_iris_mmu_map(&gCamMmu, segs, nSegs, 4096u, &iova);
    IOFreeData(segs, maxSegs * sizeof(struct qcom_iris_segment));
    if (rc != 0) {
        IOLog("[OPD2101 cam] S1 map rc=%d st=%d segs=%u\n", rc, static_cast<int>(gCamMmu.last_status), static_cast<unsigned>(nSegs));
        return rc;
    }
    *outIova = iova;
    *outMapBytes = mapBytes;
    return 0;
}

extern "C" void opd2101_cam_smmu_unmap(uint32_t iova, uint32_t mapBytes) {
    if (!gCamS1Active || !iova || !mapBytes) return;
    const int rc = qcom_iris_mmu_unmap(&gCamMmu, iova, mapBytes);
    if (rc != 0) IOLog("[OPD2101 cam] S1 unmap rc=%d\n", rc);
}

extern "C" void opd2101_cam_smmu_read_fsr(uint32_t *outFsr, uint32_t *outFar) {
    if (outFsr) *outFsr = 0;
    if (outFar) *outFar = 0;
    if (!gCamS1Active || !gSmmuVa || gCamS1Bank < 0) return;
    const uint32_t idr1 = rd32(gSmmuVa, 0x24u);
    const uint32_t pages = 2u << ((idr1 >> 28) & 7u);
    const uint32_t base = (pages + static_cast<uint32_t>(gCamS1Bank)) * 4096u;
    if (outFsr) *outFsr = rd32(gSmmuVa, base + 0x58u);
    if (outFar) *outFar = rd32(gSmmuVa, base + 0xf8u);
}


char gDbgLogBuf[24576] = {};
size_t gDbgLogLen = 0;

extern "C" int opd2101_venus_set_pwrplane(uint32_t en) {
    if (!gVenusVa || !gUcVa) return -19;
    const uint32_t pkt[5] = {20u, 0x10005u, 1u, kHfiPropSysPowerCtrl, en ? 1u : 0u};
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

extern "C" int opd2101_venus_dbgq_on(uint32_t level) {
    if (!gVenusVa || !gUcVa) return -19;
    const uint32_t pkt[7] = {28u, 0x10005u, 1u, 1u, 1u, level, 1u};
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

static int readDbgQOne(uint8_t *outBuf, uint32_t cap) {
    if (!gUcVa || !outBuf || cap < 8u) return -22;
    volatile uint32_t *venus = gVenusVa;
    uint8_t *ucVa = gUcVa;
    volatile HfiQueueHeader *q = queueHeader(ucVa, kIfaceQDbgIdx);
    uint8_t *qmem = queueMem(ucVa, kIfaceQDbgIdx);
    const uint32_t rd = q->read_idx;
    const uint32_t wr = q->write_idx;
    const uint32_t qsize = q->q_size;
    barrier();
    if (qsize == 0 || qsize > kIfaceQSize / 4u) return -22;
    if (rd == wr) {
        q->rx_req = 1u;
        barrier();
        return 0;
    }
    uint32_t pktSize = 0;
    memcpy(&pktSize, qmem + (rd << 2), 4u);
    const uint32_t dwords = pktSize >> 2;
    if (dwords == 0 || (dwords << 2) > cap || rd > qsize) {
        q->read_idx = wr;
        barrier();
        return -74;
    }
    uint32_t newRd = rd + dwords;
    if (newRd < qsize) {
        memcpy(outBuf, qmem + (rd << 2), dwords << 2);
    } else {
        newRd -= qsize;
        const uint32_t first = (dwords - newRd) << 2;
        memcpy(outBuf, qmem + (rd << 2), first);
        memcpy(outBuf + first, qmem, newRd << 2);
    }
    barrier();
    q->read_idx = newRd;
    barrier();
    const uint32_t nr = q->read_idx;
    const uint32_t nw = q->write_idx;
    q->rx_req = (nr != nw) ? 0u : 1u;
    const uint32_t txReq = q->tx_req;
    barrier();
    if (txReq && venus) wr32(venus, kVenusSoftIntV6, 1u);
    return static_cast<int>(dwords << 2);
}

extern "C" int opd2101_venus_dbgq_poll(char *out, size_t cap) {
    if (!out || cap < 128u) return -1;
    static size_t gDbgCursor = 0;
    if (gDbgCursor >= gDbgLogLen) { gDbgLogLen = 0; gDbgCursor = 0; }
    if (!gDbgLogLen) {
        size_t off = 0;
        uint8_t pkt[1024];
        int pkts = 0;
        for (unsigned i = 0; i < 512u; ++i) {
            int n = readDbgQOne(pkt, sizeof(pkt));
            if (n <= 0) break;
            ++pkts;
            const uint32_t t = *reinterpret_cast<uint32_t *>(pkt + 4);
            if (t == 0x20004u && n > 12) {
                for (int j = 12; j < n; ++j) {
                    const char c = static_cast<char>(pkt[j]);
                    if (off + 4u >= sizeof(gDbgLogBuf)) break;
                    if (c == 0) {
                        if (off && gDbgLogBuf[off - 1] != 10) gDbgLogBuf[off++] = 10;
                        continue;
                    }
                    if ((c >= 32 && c < 127) || c == 10) {
                        gDbgLogBuf[off++] = c;
                    }
                }
            }
        }
        gDbgLogBuf[off] = 0;
        gDbgLogLen = off;
        if (!off) {
            const uint32_t qw = gUcVa ? queueHeader(gUcVa, kIfaceQDbgIdx)->write_idx : 0u;
            const uint32_t qr = gUcVa ? queueHeader(gUcVa, kIfaceQDbgIdx)->read_idx : 0u;
            snprintf(out, cap, "[usb] DBGQ: empty (pkts=%d, qwr=%u qrd=%u)\r\n", pkts, qw, qr);
            return static_cast<int>(strlen(out));
        }
    }
    const size_t remain = gDbgLogLen - gDbgCursor;
    const size_t n = (remain < cap - 16u) ? remain : (cap - 16u);
    memcpy(out, gDbgLogBuf + gDbgCursor, n);
    gDbgCursor += n;
    out[n] = 0;
    if (gDbgCursor >= gDbgLogLen) { gDbgLogLen = 0; gDbgCursor = 0; }
    return static_cast<int>(n);
}


extern "C" size_t j716f_vfs_put(const char *arg, char *out, size_t cap);
extern "C" void opd2101_iris_raw_dump(uint8_t *out, size_t cap);

static void vpB64(const uint8_t *src, size_t n, char *dst) {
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
    dst[o] = 0;
}

extern "C" int opd2101_venus_vcodec0_power(int mode, char *out, size_t cap) {
    volatile uint32_t *vcc = nullptr, *venus = nullptr;
    IOMemoryMap *mVcc = mapPhys(kVideoCcBase, 0x10000u, &vcc);
    IOMemoryMap *mVen = gVenusVa ? nullptr : mapPhys(kVenusBase, 0x100000u, &venus);
    if (gVenusVa) venus = gVenusVa;
    if (!mVcc || !vcc || !venus) {
        if (mVcc) mVcc->release();
        if (mVen) mVen->release();
        if (out && cap) snprintf(out, cap, "vcodec0: mmio map failed");
        return -12;
    }
    bool pwrOn = false, pwrOff = false, cbcrOk = false;
    if (mode == 1 || mode == 2 || mode == 3) {
        // Clear HW_CONTROL (bit 1) before SW enable
        wr32(vcc, kVccMvs0Gdscr, rd32(vcc, kVccMvs0Gdscr) & ~(1u << 1));
        (void)enableGdsc(vcc, kVccMvs0Gdscr, &g.mvs0Gdscr);
        wr32(venus, kVenusWrapCorePwrCtl, 0u);
        for (unsigned i = 0; i < 200u; ++i) {
            if (rd32(venus, kVenusWrapCorePwrSts) & (1u << 1)) { pwrOn = true; break; }
            IODelay(10);
        }
        cbcrOk = enableCbcr(vcc, kVccMvs0Cbcr, nullptr);
        wr32(venus, kVenusWrapCoreClkCfg, 0u);
        if (mode == 2 || mode == 3) {
            wr32(venus, kVenusWrapCorePwrCtl, 1u);
            for (unsigned i = 0; i < 200u; ++i) {
                if (!(rd32(venus, kVenusWrapCorePwrSts) & (1u << 1))) { pwrOff = true; break; }
                IODelay(10);
            }
            if (mode == 2) {
                // Mainline iris_vpu_set_hwmode(): reset AHB bridge before handing MVS0_GDSC to HW control.
                wr32(venus, kVenusAhbBridgeSyncReset, kCoreBridgeSwReset | kCoreBridgeHwResetDisable);
                wr32(venus, kVenusAhbBridgeSyncReset, kCoreBridgeHwResetDisable);
                wr32(venus, kVenusAhbBridgeSyncReset, 0u);
                wr32(vcc, kVccMvs0Gdscr, rd32(vcc, kVccMvs0Gdscr) | (1u << 1));
            }
        }
        g.mvs0Gdscr = rd32(vcc, kVccMvs0Gdscr);
    }
    if (out && cap) {
        snprintf(out, cap,
                 "m=%d on=%d off=%d cb=%d pll=0x%x rcg=0x%x/0x%x mvs0c=0x%x/0x%x mvs0=0x%x/0x%x wctl=0x%x wsts=0x%x",
                 mode, pwrOn ? 1 : 0, pwrOff ? 1 : 0, cbcrOk ? 1 : 0,
                 rd32(vcc, kVccPll0Base), rd32(vcc, kVccMvs0CmdRcg), rd32(vcc, kVccMvs0CfgRcg),
                 rd32(vcc, kVccMvs0cGdscr), rd32(vcc, kVccMvs0cCbcr),
                 rd32(vcc, kVccMvs0Gdscr), rd32(vcc, kVccMvs0Cbcr),
                 rd32(venus, kVenusWrapCorePwrCtl), rd32(venus, kVenusWrapCorePwrSts));
    }
    mVcc->release();
    if (mVen) mVen->release();
    return 0;
}

extern "C" uint32_t opd2101_venus_smmu_gfie_mask(void) {
    if (!gSmmuVa) return 0u;
    const uint32_t orig = rd32(gSmmuVa, 0x0u);
    wr32(gSmmuVa, 0x0u, orig & ~(1u << 2)); // mask GFIE (bit 2)
    return orig;
}

extern "C" void opd2101_venus_smmu_gfie_restore(uint32_t origScr0,
                                                uint32_t *outGfsr, uint32_t *outSynr0, uint32_t *outSynr1,
                                                uint32_t *outCbFsr, uint32_t *outCbFar) {
    if (!gSmmuVa) return;
    const uint32_t gfsr = rd32(gSmmuVa, 0x48u);
    const uint32_t synr0 = rd32(gSmmuVa, 0x68u);
    const uint32_t synr1 = rd32(gSmmuVa, 0x6cu);
    if (outGfsr) *outGfsr = gfsr;
    if (outSynr0) *outSynr0 = synr0;
    if (outSynr1) *outSynr1 = synr1;
    if (gfsr) wr32(gSmmuVa, 0x48u, gfsr);
    if (g.smmuS2cr) {
        const uint32_t cbBase = (gSmmuVaPages() + g.smmuS2cr) * 4096u;
        const uint32_t cbFsr = rd32(gSmmuVa, cbBase + 0x58u);
        const uint32_t cbFar = rd32(gSmmuVa, cbBase + 0xf8u);
        if (outCbFsr) *outCbFsr = cbFsr;
        if (outCbFar) *outCbFar = cbFar;
        if (cbFsr) wr32(gSmmuVa, cbBase + 0x58u, cbFsr);
    }
    wr32(gSmmuVa, 0x0u, origScr0);
}

extern "C" int opd2101_venus_dbgq_drain(void) {
    if (!gUcVa) return 0;
    uint8_t pkt[1024];
    int pkts = 0;
    for (unsigned i = 0; i < 512u; ++i) {
        int n = readDbgQOne(pkt, sizeof(pkt));
        if (n <= 0) break;
        ++pkts;
        const uint32_t t = *reinterpret_cast<uint32_t *>(pkt + 4);
        if (t == 0x20004u && n > 12) {
            for (int j = 12; j < n; ++j) {
                const char c = static_cast<char>(pkt[j]);
                if (gDbgLogLen + 4u >= sizeof(gDbgLogBuf)) break;
                if (c == 0) {
                    if (gDbgLogLen && gDbgLogBuf[gDbgLogLen - 1] != 10) gDbgLogBuf[gDbgLogLen++] = 10;
                    continue;
                }
                if ((c >= 32 && c < 127) || c == 10) {
                    gDbgLogBuf[gDbgLogLen++] = c;
                }
            }
        }
    }
    gDbgLogBuf[gDbgLogLen] = 0;
    return pkts;
}

extern "C" int opd2101_debug_save_to_disk(void) {
    (void)opd2101_venus_dbgq_drain();
    static uint8_t blob[32768];
    size_t total = 0;
    // [magic 'DBG1'][dbgTextLen u32][dbgText bytes][irisRaw 6404 bytes]
    memcpy(blob, "DBG1", 4);
    uint32_t dlen = static_cast<uint32_t>(gDbgLogLen);
    memcpy(blob + 4, &dlen, 4);
    if (dlen > 24000u) dlen = 24000u;
    if (dlen) memcpy(blob + 8, gDbgLogBuf, dlen);
    total = 8u + dlen;
    memset(blob + total, 0, 6404u);
    opd2101_iris_raw_dump(blob + total, 6404u);
    total += 6404u;
    // pad to 4 bytes
    total = (total + 3u) & ~3u;

    char b64[512], arg[600], out[256];
    size_t written = 0;
    for (size_t off = 0; off < total; off += 96u) {
        size_t n = total - off;
        if (n > 96u) n = 96u;
        vpB64(blob + off, n, b64);
        snprintf(arg, sizeof(arg), "/private/var/mobile/iris_dbg.bin %u %s", static_cast<unsigned>(off), b64);
        out[0] = 0;
        if (!&j716f_vfs_put) return -1;
        j716f_vfs_put(arg, out, sizeof(out));
        written += n;
    }
    return static_cast<int>(written);
}
