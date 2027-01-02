// SPDX-License-Identifier: BSD-2-Clause-Patent
// Stage S1/S2 SLPI (SSC / DSPS) sensor subsystem bring-up driver for Lenovo
// Xiaoxin Pad Pro 2021 (TB-J716F, SM8250-AC).
//
// Strictly opt-in:
//   - Boot-arg j716f-sensors=1: read-only survey (SMEM 0<->3, SMP2P, LUN4 slpi.mdt+.bNN).
//   - Boot-arg j716f-sensors=2: boot SLPI via TZ PAS 12 (0x88C00000), SMP2P sleepstate=1,
//                               GLINK "IPCRTR" + "fastrpcglink-apps-dsp" reverse listener
//                               (apps_std backed by read-only UFS LUN 0 persist/vendor ext4)
//                               + QMI SNS Client SUID discovery & streaming.
//   - Interactive COM9 commands: sensor, sensor.survey, sensor.boot, sensor.suid, sensor.stream.

#include "J716fExt4Ro.h"
#include "J716fFastRpcCore.h"
#include "J716fQrtrCore.h"
#include "J716fSlpiBoard.h"

#include "J716fAudioBoard.h"
#include "J716fFat16.h"
#include "J716fSmmuBypass.h"

extern "C" {
#include "QcomGlink.h"
#include "QcomMdt.h"
#include "QcomScm.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
}

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
extern int j716f_ufs_read_lun4(uint64_t lba4k, uint32_t count4k, uint8_t *dst)
    __attribute__((weak_import));
extern int j716f_ufs_read_lun0(uint64_t lba4k, uint32_t count4k, uint8_t *dst)
    __attribute__((weak_import));
extern int j716f_qcom_ipcc_enable(uint32_t client, uint32_t signal)
    __attribute__((weak_import));
extern void j716f_qcom_ipcc_ring(uint32_t client, uint32_t signal)
    __attribute__((weak_import));
extern void j716f_qcom_ipcc_drain(void)
    __attribute__((weak_import));
extern int j716f_qcom_aoss_qmp_send(const char *json)
    __attribute__((weak_import));
extern int j716f_qcom_vote_proxy_rails(int enable)
    __attribute__((weak_import));
extern int j716f_qcom_vrm_enable(const char *name, uint32_t mv)
    __attribute__((weak_import));
extern bool j716f_slpi_dma_arena(uint64_t *outPa, uint64_t *outBytes)
    __attribute__((weak_import));
struct Opd2101EmbFile { const char *path; const uint8_t *data; uint32_t size; };
extern const struct Opd2101EmbFile opd2101_slpi_emb_files[] __attribute__((weak_import));
extern const uint32_t opd2101_slpi_emb_file_count __attribute__((weak_import));
extern void opd2101_als_hid_push(uint32_t mlux) __attribute__((weak_import));
extern void opd2101_backlight_on_sleep(void) __attribute__((weak_import));
extern void opd2101_backlight_on_wake(void) __attribute__((weak_import));
}

extern "C" volatile uint32_t native_sensor_hid_reports[4] __attribute__((weak_import));
extern "C" volatile uint32_t native_gyro_hid_reports[4] __attribute__((weak_import));
extern "C" volatile uint32_t native_orient_hid_reports[4] __attribute__((weak_import));
extern "C" volatile uint32_t j716f_hid_sensor_diag[5] __attribute__((weak_import));

namespace {
using SensorHidSinkFn = void (*)(void *, int32_t, int32_t, int32_t, uint32_t);
using GyroHidSinkFn   = void (*)(void *, int32_t, int32_t, int32_t);
using OrientHidSinkFn = void (*)(void *, uint32_t);
SensorHidSinkFn gHidSinkFn = nullptr;
void *gHidSinkCtx = nullptr;
GyroHidSinkFn gGyroSinkFn = nullptr;
void *gGyroSinkCtx = nullptr;
OrientHidSinkFn gOrientSinkFn = nullptr;
void *gOrientSinkCtx = nullptr;
J716fOrientFilter gOrientFilter = {};
bool gOrientFilterInited = false;
uint32_t gSensorBootMode = 0u;
volatile uint32_t gHidPendingAccel = 0u;
volatile uint32_t gHidPendingGyro = 0u;
volatile uint32_t gHidPendingOrient = 0xFFu;
volatile uint32_t gOrientOverride = 0u; /* 0 = live BMI220, 1..6 = synthetic gravity test */
uint32_t gHidLastAccelMs = 0u;
uint32_t gHidLastGyroMs = 0u;
} // namespace

namespace {

struct Window {
    IOMemoryMap *map = nullptr;
    volatile uint8_t *va = nullptr;
};

bool mapWindow(Window &w, uint64_t phys, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    if (w.va) return true;
    IODeviceMemory *mem = IODeviceMemory::withRange(phys, size);
    if (!mem) return false;
    w.map = mem->map(kIOMapAnywhere | cache);
    mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

void unmapWindow(Window &w) {
    if (w.map) w.map->release();
    w.map = nullptr;
    w.va = nullptr;
}

inline uint32_t rd32(const Window &w, uint64_t off) {
    return *reinterpret_cast<volatile uint32_t *>(w.va + off);
}

inline void wr32(const Window &w, uint64_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(w.va + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t smmuRdCb(void *ctx, unsigned o) {
    return *reinterpret_cast<volatile uint32_t *>(static_cast<volatile uint8_t *>(ctx) + o);
}

void smmuWrCb(void *ctx, unsigned o, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(static_cast<volatile uint8_t *>(ctx) + o) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

void cacheRange(const void *start, size_t len, int op) {
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
    uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(start) + len;
    for (; a < end; a += line) {
        if (op == 0)      __asm__ volatile("dc cvac, %0"  :: "r"(a) : "memory");
        else if (op == 1) __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
        else              __asm__ volatile("dc ivac, %0"  :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return static_cast<uint32_t>(ns / 1000000ULL);
}

enum SlpiStage : int32_t {
    kStIdle = 0,
    kStMapped = 1,
    kStSurveyed = 2,
    kStFwMounted = 3,
    kStSmp2pReady = 4,
    kStDoorbells = 5,
    kStQmpSent = 6,
    kStRailsVoted = 7,
    kStPilLoaded = 8,
    kStPasStarted = 9,
    kStSlpiUp = 10,
    kStGlinkUp = 11,
    kStQrtrOpen = 12,
};

struct KnownSensor {
    const char *name;
    bool found;
    J716fSnsSuid suid;
    uint32_t count;
};

struct SlpiState {
    IOLock *opLock = nullptr;
    IOLock *glinkLock = nullptr;
    int32_t stage = kStIdle;
    int32_t lastErr = 0;
    char crashText[80] = {};

    Window smemW, mutexW, smmuW;
    QcomSmem smem = {};
    QcomSmemPartition part = {};
    QcomSmp2p p2p = {};
    int masterEntry = -1;
    int sleepEntry = -1;

    uint32_t smemBits = 0;
    int32_t smp2pSlaveBits = -1;
    int32_t smp2pSleepSeeBits = -1;
    uint32_t bootMs = 0;
    int64_t lastScmX0 = 0;
    uint64_t lastScmX1 = 0;
    uint32_t ipccIrqs = 0;
    volatile uint32_t pendingEv = 0;

    bool modemMounted = false;
    uint32_t slpiSplitCount = 0;
    uint32_t slpiJoinedKiB = 0;

    /* Read-only UFS LUN0 ext4 mounts for apps_std */
    bool persistMounted = false;
    bool vendorMounted = false;

    /* GLINK channels */
    QcomGlink glink = {};
    QcomGlinkChannel *ipcrtrCh = nullptr;
    QcomGlinkChannel *frpcCh = nullptr;
    bool ipcrtrOpen = false;
    bool frpcOpen = false;
    bool glinkRunning = false;
    bool pollThreadStarted = false;
    uint32_t glinkRx = 0;
    uint32_t glinkTx = 0;

    /* FastRPC reverse listener telemetry */
    bool smmuReady = false;
    int smmuSlot = -1;
    int smmuBank = -1;
    IOBufferMemoryDescriptor *frpcDmaMem = nullptr;
    IOMemoryMap *frpcDmaMap = nullptr;
    uint8_t *frpcDmaVa = nullptr;
    uint64_t frpcDmaPa = 0;
    uint64_t frpcDmaIova = 0;
    uint32_t frpcSeq = 1u;
    int32_t frpcStage = 0;      /* 1=smmu, 2=attached, 3=reg, 4=init2, 5=looping */
    int32_t frpcLastErr = 0;
    uint32_t frpcCalls = 0u;
    uint32_t frpcOpensOk = 0u;
    uint32_t frpcOpensFail = 0u;
    bool frpcThreadStarted = false;
    char frpcLastPath[64] = {};
    uint32_t frpcEmbOpens = 0u, frpcEmbReadBytes = 0u, frpcPersistOpens = 0u;
    uint32_t frpcRamWrites = 0u, frpcRamWriteBytes = 0u, frpcRamTruncs = 0u;
    uint32_t frpcVfsRenames = 0u, frpcVfsRemoves = 0u;
    int32_t railL10Rc = -99, railL8Rc = -99;
    int32_t railL11Rc = -99, railL9Rc = -99, railL17Rc = -99, railL15Rc = -99;
    int32_t railL6Rc = -99, railL7Rc = -99, railL16Rc = -99;
    int32_t smem130Rc = -99;
    uint32_t smem130Size = 0u;
    uint32_t smem130Mode = 0u;
    uint32_t frpcMethodCnt[40] = {};
    uint32_t frpcUnhandledCnt = 0u, frpcLastUnhandledM = 0u, frpcLastUnhandledSc = 0u;
    struct FrpcTrace { uint8_t h, m; uint32_t sc, rc; char info[40]; } frpcTrace[16] = {};
    uint32_t frpcTraceHead = 0u;

    J716fQrtrState qrtr = {};
    uint16_t qmiTxnSeq = 1u;
    uint32_t qmiRespRx = 0u;
    uint32_t qmiIndRx = 0u;
    uint16_t lastQmiRes = 0u;
    uint16_t lastQmiErr = 0u;
    uint64_t lastClientId = 0u;

    KnownSensor sensors[10] = {
        {"accel",         false, {0, 0}, 0},
        {"gyro",          false, {0, 0}, 0},
        {"ambient_light", false, {0, 0}, 0},
        {"device_orient", false, {0, 0}, 0},
        {"gravity",       false, {0, 0}, 0},
        {"hall",          false, {0, 0}, 0},
        {"sar",           false, {0, 0}, 0},
        {"rgb",           false, {0, 0}, 0},
        {"als",           false, {0, 0}, 0},
        {"mag",           false, {0, 0}, 0},
    };

    /* Live decoded sensor samples (fixed-point milli-units, zero FP instructions) */
    uint32_t accelSamples = 0u;
    int32_t accelMilli[3] = {0, 0, 0};
    uint32_t accelStatus = 0u;
    uint32_t gyroSamples = 0u;
    int32_t gyroMilli[3] = {0, 0, 0};
    uint32_t alsSamples = 0u;
    int32_t alsMilliLux = 0;
    uint32_t alsStatus = 0u;
    uint32_t orientSamples = 0u;
    int32_t orientVal = -1;
    uint32_t hallSamples = 0u;
    int32_t hallVal = -1;
};

SlpiState g;

/* ---- BSS storage (keeps all kernel thread stacks small!) ---- */
J716fFat16Vol gSlpiVol;
QcomMdtSplit gSlpiSplit;
J716fFat16File gSlpiPieces[QCOM_MDT_MAX_SEGMENTS];
uint8_t gSlpiPieceValid[QCOM_MDT_MAX_SEGMENTS];

J716fExt4Vol gPersistVol;
J716fExt4Vol gVendorVol;

/* GLINK receive intent storage: IPCRTR (8x4096) + fastrpcglink-apps-dsp (8x256) */
uint8_t gIpcrtrStorage[4096u * 8u];
uint8_t gFrpcStorage[256u * 8u];

/* Reverse listener wire buffers (in BSS, never on stack) */
constexpr uint32_t kFrpcDmaBytes    = 128u * 1024u;
constexpr uint32_t kFrpcInWireCap   = 4096u;
constexpr uint32_t kFrpcOutWireCap  = 16384u;
uint8_t gFrpcInWire[kFrpcInWireCap];
uint8_t gFrpcOutWire[kFrpcOutWireCap];

/* FastRPC response sync (single in-flight listener invoke at a time) */
volatile uint32_t gFrpcRspFlag = 0u;
J716fFrpcRsp gFrpcRsp = {};

/* ---- UFS block read adapters ---- */
int ufsLun4ReadAdapter(void *, uint64_t lba4k, uint32_t count4k, uint8_t *dst) {
    if (!&j716f_ufs_read_lun4) return -38;
    return j716f_ufs_read_lun4(lba4k, count4k, dst);
}

int ufsLun0ReadAdapter(void *, uint64_t lba4k, uint32_t count4k, uint8_t *dst) {
    if (!&j716f_ufs_read_lun0) return -38;
    return j716f_ufs_read_lun0(lba4k, count4k, dst);
}

int slpiPieceRead(void *, unsigned piece, uint64_t offset, void *to, size_t length) {
    if (piece >= QCOM_MDT_MAX_SEGMENTS || !gSlpiPieceValid[piece]) return -2;
    return j716f_fat16_read(&gSlpiVol, &gSlpiPieces[piece], offset, to, length);
}

int slpiJoinedRead(void *ctx, uint64_t offset, void *to, size_t length) {
    return qcom_mdt_split_read(&gSlpiSplit, slpiPieceRead, ctx, offset, to, length);
}

int mountModemAndFindSlpi() {
    if (g.modemMounted && g.slpiSplitCount > 0u) return 0;
    if (!&j716f_ufs_read_lun4) return -38;

    J716fGptRange rng = {0, 0};
    int rc = j716f_gpt_find_partition(ufsLun4ReadAdapter, nullptr, "modem_a", &rng);
    if (rc != J716F_FAT_OK) {
        rc = j716f_gpt_find_partition(ufsLun4ReadAdapter, nullptr, "modem_b", &rng);
    }
    if (rc != J716F_FAT_OK) {
        rc = j716f_gpt_find_partition(ufsLun4ReadAdapter, nullptr, "modem", &rng);
    }
    if (rc != J716F_FAT_OK) {
        rng.first_lba = J716F_MODEM_A_FALLBACK_LBA;
        rng.last_lba = J716F_MODEM_A_FALLBACK_LAST;
    }
    const uint64_t blocks = rng.last_lba - rng.first_lba + 1ULL;
    rc = j716f_fat16_mount(&gSlpiVol, ufsLun4ReadAdapter, nullptr, rng.first_lba, blocks);
    if (rc != J716F_FAT_OK) return rc;
    g.modemMounted = true;

    J716fFat16File mdtFile = {};
    rc = j716f_fat16_find(&gSlpiVol, "/image/slpi.mdt", &mdtFile);
    if (rc != J716F_FAT_OK || mdtFile.size < 64u || mdtFile.size > 65536u) {
        return rc != J716F_FAT_OK ? rc : -71;
    }
    static uint8_t mdtHdr[65536];
    rc = j716f_fat16_read(&gSlpiVol, &mdtFile, 0u, mdtHdr, mdtFile.size);
    if (rc != J716F_FAT_OK) return rc;

    rc = qcom_mdt_split(&gSlpiSplit, mdtHdr, mdtFile.size);
    if (rc != QcomMdtOk) return rc;

    memset(gSlpiPieceValid, 0, sizeof(gSlpiPieceValid));
    for (unsigned i = 0; i < gSlpiSplit.count && i < QCOM_MDT_MAX_SEGMENTS; ++i) {
        if (gSlpiSplit.piece[i].size == 0u) continue;
        char path[32];
        snprintf(path, sizeof(path), "/image/slpi.b%02u", i);
        rc = j716f_fat16_find(&gSlpiVol, path, &gSlpiPieces[i]);
        if (rc != J716F_FAT_OK) return rc;
        gSlpiPieceValid[i] = 1u;
    }
    g.slpiSplitCount = gSlpiSplit.count;
    g.slpiJoinedKiB = static_cast<uint32_t>(gSlpiSplit.size / 1024ULL);
    return 0;
}

void mountSensorExt4() {
    if (!&j716f_ufs_read_lun0) return;
    if (!g.persistMounted) {
        J716fGptRange rng = {0, 0};
        uint64_t lba = J716F_LUN0_PERSIST_FALLBACK_LBA;
        uint64_t blks = J716F_LUN0_PERSIST_FALLBACK_BLOCKS;
        if (j716f_gpt_find_partition(ufsLun0ReadAdapter, nullptr, "persist", &rng) == J716F_FAT_OK &&
            rng.last_lba > rng.first_lba) {
            lba = rng.first_lba;
            blks = rng.last_lba - rng.first_lba + 1ULL;
        }
        if (j716f_ext4_mount(&gPersistVol, ufsLun0ReadAdapter, nullptr, lba, blks) == 0) {
            g.persistMounted = true;
            IOLog("[J716F slpi] mounted RO persist ext4 @ LUN0 lba=%llu blks=%llu\n",
                  static_cast<unsigned long long>(lba), static_cast<unsigned long long>(blks));
        }
    }
    if (!g.vendorMounted) {
        if (j716f_ext4_mount(&gVendorVol, ufsLun0ReadAdapter, nullptr,
                             J716F_LUN0_VENDOR_FALLBACK_LBA,
                             J716F_LUN0_VENDOR_FALLBACK_BLOCKS) == 0) {
            g.vendorMounted = true;
            IOLog("[J716F slpi] mounted RO vendor ext4 @ LUN0 lba=%llu\n",
                  static_cast<unsigned long long>(J716F_LUN0_VENDOR_FALLBACK_LBA));
        }
    }
}

/* ================= Virtual + RO ext4 VFS for apps_std ================= */
struct VirtFile {
    const char *path;
    const char *data;
};

constexpr VirtFile kSysSocFiles[] = {
    {"/sys/devices/soc0/hw_platform",         "MTP\n"},
    {"/sys/devices/soc0/platform_subtype",    "0\n"},
    {"/sys/devices/soc0/platform_subtype_id", "0\n"},
    {"/sys/devices/soc0/platform_version",    "65536\n"},
    {"/sys/devices/soc0/soc_id",              "356\n"},
    {"/sys/devices/soc0/revision",            "2.1\n"},
};

const Opd2101EmbFile *findEmbFile(const char *path) {
    if (!path || !&opd2101_slpi_emb_files || !&opd2101_slpi_emb_file_count) return nullptr;
    for (uint32_t i = 0; i < opd2101_slpi_emb_file_count; ++i) {
        const char *ep = opd2101_slpi_emb_files[i].path;
        if (ep && strcmp(ep, path) == 0) return &opd2101_slpi_emb_files[i];
    }
    return nullptr;
}

bool isEmbDir(const char *dirPath) {
    if (!dirPath || !&opd2101_slpi_emb_files || !&opd2101_slpi_emb_file_count) return false;
    size_t len = strlen(dirPath);
    while (len > 1u && dirPath[len - 1u] == '/') --len;
    for (uint32_t i = 0; i < opd2101_slpi_emb_file_count; ++i) {
        const char *ep = opd2101_slpi_emb_files[i].path;
        if (!ep) continue;
        if (len == 1u && dirPath[0] == '/') return true;
        if (strncmp(ep, dirPath, len) == 0 && ep[len] == '/') return true;
    }
    return false;
}

/* Small in-RAM write overlay so SLPI registry writes never touch physical UFS persist */
constexpr unsigned kRamFilesMax = 160u;
constexpr uint32_t kRamFileCap  = 12u * 1024u;
struct RamFile {
    bool used;
    char path[128];
    uint32_t size;
    uint8_t data[kRamFileCap];
};
RamFile gRamFiles[kRamFilesMax];
uint32_t gRamNextEvict = 0u;

enum OpenKind : uint8_t {
    kOpenNone = 0,
    kOpenVirt = 1,
    kOpenRam  = 2,
    kOpenPersist = 3,
    kOpenVendor  = 4,
};

struct OpenFile {
    OpenKind kind;
    uint32_t ramIdx;
    const char *virtPtr;
    uint64_t size;
    uint64_t pos;
    J716fExt4Node node;
};

struct OpenDir {
    bool used;
    bool isPersist;
    bool isEmb;
    bool isRamDir;
    char embPrefix[128];
    uint32_t embIdx;
    J716fExt4Node node;
    uint64_t cursor;
};

constexpr unsigned kMaxFds = 16u;
constexpr unsigned kMaxDirs = 8u;
OpenFile gFds[kMaxFds];
OpenDir  gDirs[kMaxDirs];

const char *stripPrefix(const char *path, const char *prefix) {
    const size_t n = strlen(prefix);
    if (strncmp(path, prefix, n) == 0) {
        const char *rest = path + n;
        if (*rest == '\0') return "/";
        if (*rest == '/') return rest;
    }
    return nullptr;
}

void normalizePath(const char *in, char *out, size_t cap) {
    if (!out || cap == 0u) return;
    if (!in || !in[0]) { out[0] = '\0'; return; }
    const bool abs = (in[0] == '/');
    size_t segStart[24];
    size_t segLen[24];
    unsigned nseg = 0u;
    size_t len = 0u;
    const char *p = in;
    while (*p) {
        while (*p == '/') ++p;
        if (!*p) break;
        const char *s = p;
        while (*p && *p != '/') ++p;
        const size_t sl = static_cast<size_t>(p - s);
        if (sl == 1u && s[0] == '.') continue;
        if (sl == 2u && s[0] == '.' && s[1] == '.') {
            if (nseg > 0u) {
                --nseg;
                len = segStart[nseg];
                if (len > 0u && out[len - 1u] == '/' && !(len == 1u && abs)) --len;
                out[len] = '\0';
            }
            continue;
        }
        size_t need = ((len > 0u || abs) ? 1u : 0u) + sl;
        if (len + need + 1u > cap || nseg >= 24u) break;
        if (len == 0u && abs) {
            out[len++] = '/';
        } else if (len > 0u) {
            out[len++] = '/';
        }
        segStart[nseg] = (abs && nseg == 0u) ? 1u : len;
        segLen[nseg] = sl;
        ++nseg;
        memcpy(out + len, s, sl);
        len += sl;
        out[len] = '\0';
    }
    if (len == 0u) {
        if (abs && cap >= 2u) { out[0] = '/'; out[1] = '\0'; }
        else { out[0] = '\0'; }
    }
    (void)segLen;
}

int findRamFile(const char *path) {
    if (!path) return -1;
    char norm[128];
    normalizePath(path, norm, sizeof(norm));
    for (unsigned i = 0; i < kRamFilesMax; ++i) {
        if (gRamFiles[i].used && strcmp(gRamFiles[i].path, norm) == 0) return static_cast<int>(i);
    }
    return -1;
}

bool isVirtualRegistryDir(const char *path) {
    if (!path) return false;
    char norm[128];
    normalizePath(path, norm, sizeof(norm));
    const size_t len = strlen(norm);
    static const char *const kDirs[] = {
        "/mnt/vendor/persist/sensors/registry",
        "/mnt/vendor/persist/sensors/registry/registry",
        "/persist/sensors/registry",
        "/persist/sensors/registry/registry",
    };
    for (unsigned i = 0; i < sizeof(kDirs) / sizeof(kDirs[0]); ++i) {
        if (strlen(kDirs[i]) == len && strncmp(norm, kDirs[i], len) == 0) return true;
    }
    return false;
}

bool resolveExt4Path(const char *path, bool *outIsPersist, J716fExt4Node *outNode) {
    if (!path) return false;
    char norm[128];
    normalizePath(path, norm, sizeof(norm));
    const char *p = norm[0] ? norm : path;
    const char *sub = nullptr;
    if ((sub = stripPrefix(p, "/mnt/vendor/persist")) != nullptr ||
        (sub = stripPrefix(p, "/persist")) != nullptr) {
        /* Skip physical ext4 persist registry lookup during boot to avoid 461+ UFS reads
         * that delay launchd/SpringBoard startup by ~50s. */
        if (stripPrefix(p, "/mnt/vendor/persist/sensors/registry") != nullptr ||
            stripPrefix(p, "/persist/sensors/registry") != nullptr) {
            return false;
        }
        if (g.persistMounted && j716f_ext4_lookup(&gPersistVol, sub, outNode) == 0) {
            *outIsPersist = true;
            return true;
        }
        return false;
    }
    if ((sub = stripPrefix(p, "/vendor")) != nullptr) {
        if (g.vendorMounted && j716f_ext4_lookup(&gVendorVol, sub, outNode) == 0) {
            *outIsPersist = false;
            return true;
        }
        return false;
    }
    if (p[0] != '/' && g.vendorMounted) {
        char cand[128];
        snprintf(cand, sizeof(cand), "/etc/sensors/%s", p);
        if (j716f_ext4_lookup(&gVendorVol, cand, outNode) == 0) {
            *outIsPersist = false;
            return true;
        }
        snprintf(cand, sizeof(cand), "/etc/sensors/config/%s", p);
        if (j716f_ext4_lookup(&gVendorVol, cand, outNode) == 0) {
            *outIsPersist = false;
            return true;
        }
    }
    return false;
}

int vfsOpenFile(void *, const char *path, const char *mode) {
    if (!path || !mode) return -22;
    const bool isWrite = (mode[0] == 'w' || mode[0] == 'a');

    int slot = -1;
    for (unsigned i = 1u; i < kMaxFds; ++i) {
        if (gFds[i].kind == kOpenNone) { slot = static_cast<int>(i); break; }
    }
    if (slot < 0) return -24;

    if (isWrite) {
        char norm[128];
        normalizePath(path, norm, sizeof(norm));
        int ri = findRamFile(norm);
        if (ri < 0) {
            for (unsigned i = 0; i < kRamFilesMax; ++i) {
                if (!gRamFiles[i].used) { ri = static_cast<int>(i); break; }
            }
        }
        if (ri < 0) ri = static_cast<int>(gRamNextEvict++ % kRamFilesMax); /* round-robin evict if full */
        gRamFiles[ri].used = true;
        strncpy(gRamFiles[ri].path, norm, sizeof(gRamFiles[ri].path) - 1u);
        gRamFiles[ri].path[sizeof(gRamFiles[ri].path) - 1u] = '\0';
        if (mode[0] == 'w') gRamFiles[ri].size = 0u;
        gFds[slot].kind = kOpenRam;
        gFds[slot].ramIdx = static_cast<uint32_t>(ri);
        gFds[slot].size = gRamFiles[ri].size;
        gFds[slot].pos = (mode[0] == 'a') ? gRamFiles[ri].size : 0u;
        ++g.frpcOpensOk;
        return slot;
    }

    /* 1. Check virtual /sys/devices/soc0 entries */
    for (unsigned i = 0; i < sizeof(kSysSocFiles) / sizeof(kSysSocFiles[0]); ++i) {
        if (strcmp(path, kSysSocFiles[i].path) == 0) {
            gFds[slot].kind = kOpenVirt;
            gFds[slot].virtPtr = kSysSocFiles[i].data;
            gFds[slot].size = strlen(kSysSocFiles[i].data);
            gFds[slot].pos = 0u;
            ++g.frpcOpensOk;
            return slot;
        }
    }

    /* 2. Check RAM overlay (files SLPI previously wrote) */
    const int ri = findRamFile(path);
    if (ri >= 0) {
        gFds[slot].kind = kOpenRam;
        gFds[slot].ramIdx = static_cast<uint32_t>(ri);
        gFds[slot].size = gRamFiles[ri].size;
        gFds[slot].pos = 0u;
        ++g.frpcOpensOk;
        return slot;
    }

    /* 2.5 Check embedded OPD2101 sensor config files */
    if (const Opd2101EmbFile *ef = findEmbFile(path)) {
        gFds[slot].kind = kOpenVirt;
        gFds[slot].virtPtr = reinterpret_cast<const char *>(ef->data);
        gFds[slot].size = ef->size;
        gFds[slot].pos = 0u;
        ++g.frpcOpensOk;
        ++g.frpcEmbOpens;
        return slot;
    }

    /* 3. Check RO ext4 (persist / vendor) */
    bool isPersist = false;
    J716fExt4Node node = {};
    if (resolveExt4Path(path, &isPersist, &node) && !node.is_dir) {
        gFds[slot].kind = isPersist ? kOpenPersist : kOpenVendor;
        gFds[slot].node = node;
        gFds[slot].size = node.size;
        gFds[slot].pos = 0u;
        ++g.frpcOpensOk;
        if (isPersist) ++g.frpcPersistOpens;
        return slot;
    }

    ++g.frpcOpensFail;
    if (g.frpcOpensFail <= 32u) {
        IOLog("[J716F slpi] vfs open FAIL path='%s' mode='%s'\n", path, mode);
    }
    return -2;
}

int vfsCloseFile(void *, int fd) {
    if (fd <= 0 || fd >= static_cast<int>(kMaxFds) || gFds[fd].kind == kOpenNone) return -9;
    gFds[fd].kind = kOpenNone;
    return 0;
}

int vfsReadFile(void *, int fd, uint8_t *dst, uint32_t cap, uint32_t *outRead, int *outEof) {
    if (fd <= 0 || fd >= static_cast<int>(kMaxFds) || gFds[fd].kind == kOpenNone) return -9;
    OpenFile &f = gFds[fd];
    uint32_t got = 0u;
    if (f.kind == kOpenVirt) {
        const uint64_t rem = (f.pos < f.size) ? (f.size - f.pos) : 0ULL;
        got = (rem < cap) ? static_cast<uint32_t>(rem) : cap;
        if (got) memcpy(dst, f.virtPtr + f.pos, got);
        f.pos += got;
        g.frpcEmbReadBytes += got;
    } else if (f.kind == kOpenRam) {
        RamFile &rf = gRamFiles[f.ramIdx];
        const uint64_t rem = (f.pos < rf.size) ? (rf.size - f.pos) : 0ULL;
        got = (rem < cap) ? static_cast<uint32_t>(rem) : cap;
        if (got) memcpy(dst, rf.data + f.pos, got);
        f.pos += got;
    } else {
        J716fExt4Vol *vol = (f.kind == kOpenPersist) ? &gPersistVol : &gVendorVol;
        size_t rd = 0u;
        if (j716f_ext4_read(vol, &f.node, f.pos, dst, cap, &rd) != 0) return -5;
        got = static_cast<uint32_t>(rd);
        f.pos += got;
    }
    *outRead = got;
    *outEof = (got < cap) ? 1 : 0;
    return 0;
}

int vfsWriteFile(void *, int fd, const uint8_t *src, uint32_t len, uint32_t *outWr) {
    if (fd <= 0 || fd >= static_cast<int>(kMaxFds) || gFds[fd].kind != kOpenRam) return -9;
    OpenFile &f = gFds[fd];
    RamFile &rf = gRamFiles[f.ramIdx];
    const uint32_t avail = (f.pos < kRamFileCap) ? (kRamFileCap - static_cast<uint32_t>(f.pos)) : 0u;
    const uint32_t take = len < avail ? len : avail;
    if (take < len) g.frpcRamTruncs += 1u;
    if (take && src) memcpy(rf.data + f.pos, src, take);
    g.frpcRamWrites += 1u;
    g.frpcRamWriteBytes += take;
    f.pos += take;
    if (f.pos > rf.size) rf.size = static_cast<uint32_t>(f.pos);
    f.size = rf.size;
    *outWr = len; /* acknowledge full write even if capped */
    return 0;
}

int vfsSeekFile(void *, int fd, int32_t off, uint32_t whence) {
    if (fd <= 0 || fd >= static_cast<int>(kMaxFds) || gFds[fd].kind == kOpenNone) return -9;
    OpenFile &f = gFds[fd];
    int64_t base = (whence == 0u) ? 0 : (whence == 1u) ? static_cast<int64_t>(f.pos) : static_cast<int64_t>(f.size);
    int64_t np = base + off;
    if (np < 0) np = 0;
    f.pos = static_cast<uint64_t>(np);
    return 0;
}

int vfsTellFile(void *, int fd, int32_t *outPos) {
    if (fd <= 0 || fd >= static_cast<int>(kMaxFds) || gFds[fd].kind == kOpenNone) return -9;
    *outPos = static_cast<int32_t>(gFds[fd].pos);
    return 0;
}

int vfsLenFile(void *, int fd, uint64_t *outLen) {
    if (fd <= 0 || fd >= static_cast<int>(kMaxFds) || gFds[fd].kind == kOpenNone) return -9;
    *outLen = gFds[fd].size;
    return 0;
}

int vfsOpenDir(void *, const char *path) {
    if (!path) return -22;
    if (isEmbDir(path)) {
        for (unsigned i = 1u; i < kMaxDirs; ++i) {
            if (!gDirs[i].used) {
                gDirs[i].used = true;
                gDirs[i].isPersist = false;
                gDirs[i].isEmb = true;
                gDirs[i].isRamDir = false;
                gDirs[i].embIdx = 0u;
                size_t len = strlen(path);
                while (len > 1u && path[len - 1u] == '/') --len;
                if (len >= sizeof(gDirs[i].embPrefix)) len = sizeof(gDirs[i].embPrefix) - 1u;
                memcpy(gDirs[i].embPrefix, path, len);
                gDirs[i].embPrefix[len] = '\0';
                return static_cast<int>(i);
            }
        }
        return -24;
    }
    bool isPersist = false;
    J716fExt4Node node = {};
    if (resolveExt4Path(path, &isPersist, &node) && node.is_dir) {
        for (unsigned i = 1u; i < kMaxDirs; ++i) {
            if (!gDirs[i].used) {
                gDirs[i].used = true;
                gDirs[i].isPersist = isPersist;
                gDirs[i].isEmb = false;
                gDirs[i].isRamDir = false;
                gDirs[i].node = node;
                gDirs[i].cursor = 0ULL;
                return static_cast<int>(i);
            }
        }
        return -24;
    }
    if (isVirtualRegistryDir(path)) {
        for (unsigned i = 1u; i < kMaxDirs; ++i) {
            if (!gDirs[i].used) {
                gDirs[i].used = true;
                gDirs[i].isPersist = false;
                gDirs[i].isEmb = false;
                gDirs[i].isRamDir = true;
                gDirs[i].embIdx = 0u;
                normalizePath(path, gDirs[i].embPrefix, sizeof(gDirs[i].embPrefix));
                return static_cast<int>(i);
            }
        }
        return -24;
    }
    return -2;
}

int vfsCloseDir(void *, int dd) {
    if (dd <= 0 || dd >= static_cast<int>(kMaxDirs) || !gDirs[dd].used) return -9;
    gDirs[dd].used = false;
    return 0;
}

int vfsReadDir(void *, int dd, char *outName, uint32_t nameCap, uint32_t *outIno, int *outEof) {
    if (dd <= 0 || dd >= static_cast<int>(kMaxDirs) || !gDirs[dd].used) return -9;
    OpenDir &d = gDirs[dd];
    if (d.isRamDir) {
        const size_t plen = strlen(d.embPrefix);
        while (d.embIdx < kRamFilesMax) {
            const uint32_t cur = d.embIdx++;
            if (!gRamFiles[cur].used) continue;
            const char *ep = gRamFiles[cur].path;
            if (strncmp(ep, d.embPrefix, plen) != 0 || ep[plen] != '/') continue;
            const char *rest = ep + plen + 1u;
            if (!rest[0]) continue;
            const char *slash = strchr(rest, '/');
            const size_t nlen = slash ? static_cast<size_t>(slash - rest) : strlen(rest);
            if (!nlen || nlen >= nameCap) continue;
            if (slash) {
                bool dup = false;
                for (uint32_t j = 0; j < cur; ++j) {
                    if (!gRamFiles[j].used) continue;
                    const char *prev = gRamFiles[j].path;
                    if (strncmp(prev, d.embPrefix, plen) != 0 || prev[plen] != '/') continue;
                    const char *prest = prev + plen + 1u;
                    const char *pslash = strchr(prest, '/');
                    if (pslash && static_cast<size_t>(pslash - prest) == nlen &&
                        memcmp(prest, rest, nlen) == 0) {
                        dup = true;
                        break;
                    }
                }
                if (dup) continue;
            }
            memcpy(outName, rest, nlen);
            outName[nlen] = '\0';
            *outIno = 2000u + cur;
            *outEof = 0;
            return 0;
        }
        outName[0] = '\0';
        *outIno = 0u;
        *outEof = 1;
        return 0;
    }
    if (d.isEmb) {
        const size_t plen = strlen(d.embPrefix);
        while (d.embIdx < opd2101_slpi_emb_file_count) {
            const uint32_t cur = d.embIdx++;
            const char *ep = opd2101_slpi_emb_files[cur].path;
            if (!ep) continue;
            const char *rest = nullptr;
            if (plen == 1u && d.embPrefix[0] == '/') {
                rest = ep + 1;
            } else if (strncmp(ep, d.embPrefix, plen) == 0 && ep[plen] == '/') {
                rest = ep + plen + 1u;
            }
            if (!rest || !rest[0]) continue;
            const char *slash = strchr(rest, '/');
            const size_t nlen = slash ? static_cast<size_t>(slash - rest) : strlen(rest);
            if (!nlen || nlen >= nameCap) continue;
            /* Deduplicate directory names already emitted */
            bool dup = false;
            if (slash) {
                for (uint32_t j = 0; j < cur; ++j) {
                    const char *prev = opd2101_slpi_emb_files[j].path;
                    if (!prev) continue;
                    const char *prest = (plen == 1u && d.embPrefix[0] == '/')
                                            ? (prev + 1)
                                            : ((strncmp(prev, d.embPrefix, plen) == 0 && prev[plen] == '/')
                                                   ? (prev + plen + 1u)
                                                   : nullptr);
                    if (!prest) continue;
                    const char *pslash = strchr(prest, '/');
                    if (pslash && static_cast<size_t>(pslash - prest) == nlen &&
                        memcmp(prest, rest, nlen) == 0) {
                        dup = true;
                        break;
                    }
                }
            }
            if (dup) continue;
            memcpy(outName, rest, nlen);
            outName[nlen] = '\0';
            *outIno = 1000u + cur;
            *outEof = 0;
            return 0;
        }
        outName[0] = '\0';
        *outIno = 0u;
        *outEof = 1;
        return 0;
    }
    J716fExt4Vol *vol = d.isPersist ? &gPersistVol : &gVendorVol;
    J716fExt4DirEnt de = {};
    const int rc = j716f_ext4_readdir(vol, &d.node, &d.cursor, &de);
    if (rc < 0) return rc;
    if (rc == 0) {
        outName[0] = '\0';
        *outIno = 0u;
        *outEof = 1;
        return 0;
    }
    strncpy(outName, de.name, nameCap - 1u);
    outName[nameCap - 1u] = '\0';
    *outIno = de.ino;
    *outEof = 0;
    return 0;
}

int vfsStatPath(void *, const char *path, J716fFrpcStat *outSt) {
    if (!path || !outSt) return -22;
    for (unsigned i = 0; i < sizeof(kSysSocFiles) / sizeof(kSysSocFiles[0]); ++i) {
        if (strcmp(path, kSysSocFiles[i].path) == 0) {
            outSt->size = strlen(kSysSocFiles[i].data);
            outSt->mode = 0100444u;
            outSt->ino = 100u + i;
            return 0;
        }
    }
    const int ri = findRamFile(path);
    if (ri >= 0) {
        outSt->size = gRamFiles[ri].size;
        outSt->mode = 0100644u;
        outSt->ino = 200u + static_cast<uint64_t>(ri);
        return 0;
    }
    if (const Opd2101EmbFile *ef = findEmbFile(path)) {
        outSt->size = ef->size;
        outSt->mode = 0100444u;
        outSt->ino = 500u + static_cast<uint64_t>(ef - opd2101_slpi_emb_files);
        return 0;
    }
    if (isEmbDir(path)) {
        outSt->size = 0u;
        outSt->mode = 0040555u;
        outSt->ino = 499u;
        return 0;
    }
    bool isPersist = false;
    J716fExt4Node node = {};
    if (resolveExt4Path(path, &isPersist, &node)) {
        outSt->size = node.size;
        outSt->mode = node.mode;
        outSt->ino = node.ino;
        return 0;
    }
    if (isVirtualRegistryDir(path)) {
        outSt->size = 0u;
        outSt->mode = 0040755u;
        outSt->ino = 299u;
        return 0;
    }
    return -2;
}

int vfsRemovePath(void *, const char *path) {
    const int ri = findRamFile(path);
    g.frpcVfsRemoves += 1u;
    if (g.frpcVfsRemoves <= 16u || ri >= 0) {
        IOLog("[J716F slpi] vfs remove '%s' hit=%d\n", path ? path : "", ri);
    }
    if (ri >= 0) gRamFiles[ri].used = false;
    return 0;
}

int vfsRenamePath(void *, const char *oldPath, const char *newPath) {
    char oldNorm[128], newNorm[128];
    normalizePath(oldPath ? oldPath : "", oldNorm, sizeof(oldNorm));
    normalizePath(newPath ? newPath : "", newNorm, sizeof(newNorm));
    const int ri = findRamFile(oldNorm);
    g.frpcVfsRenames += 1u;
    if (g.frpcVfsRenames <= 64u) {
        IOLog("[J716F slpi] vfs rename '%s' -> '%s' hit=%d\n", oldNorm, newNorm, ri);
    }
    if (ri >= 0 && newNorm[0]) {
        const int dst = findRamFile(newNorm);
        if (dst >= 0 && dst != ri) gRamFiles[dst].used = false;
        strncpy(gRamFiles[ri].path, newNorm, sizeof(gRamFiles[ri].path) - 1u);
        gRamFiles[ri].path[sizeof(gRamFiles[ri].path) - 1u] = '\0';
    }
    return 0;
}

void vfsLogCall(void *, uint32_t handle, uint32_t method, uint32_t sc, const char *info, uint32_t rc) {
    if (info && info[0]) {
        strncpy(g.frpcLastPath, info, sizeof(g.frpcLastPath) - 1u);
        g.frpcLastPath[sizeof(g.frpcLastPath) - 1u] = '\0';
    }
    if (handle == 1u) {
        if (method < 40u) g.frpcMethodCnt[method] += 1u;
        if (rc == 5u) {
            g.frpcUnhandledCnt += 1u;
            g.frpcLastUnhandledM = method;
            g.frpcLastUnhandledSc = sc;
        }
    }
    {
        SlpiState::FrpcTrace &t = g.frpcTrace[g.frpcTraceHead++ & 15u];
        t.h = static_cast<uint8_t>(handle);
        t.m = static_cast<uint8_t>(method);
        t.sc = sc;
        t.rc = rc;
        const char *s = info ? info : "";
        const char *slash = strrchr(s, '/');
        if (slash && slash[1]) s = slash + 1;
        strncpy(t.info, s, sizeof(t.info) - 1u);
        t.info[sizeof(t.info) - 1u] = '\0';
    }
    if (g.frpcCalls < 40u || rc != 0u) {
        IOLog("[J716F slpi] frpc h=%u m=%u sc=0x%08x '%s' -> %u\n",
              handle, method, sc, info ? info : "", rc);
    }
}

/* ---- SMEM / TCSR hardware mutex ---- */
bool lockSmem() {
    for (unsigned i = 0; i < 50000u; ++i) {
        wr32(g.mutexW, 0u, 1u);
        if (rd32(g.mutexW, 0u) == 1u) return true;
        IODelay(2);
    }
    return false;
}

void unlockSmem() {
    wr32(g.mutexW, 0u, 0u);
}

int allocSmemItem(uint16_t id, uint32_t size) {
    if (!lockSmem()) return -16;
    const int rc = qcom_smem_alloc(&g.smem, &g.part, id, size);
    unlockSmem();
    return (rc == QcomSmemExists) ? 0 : rc;
}

volatile uint8_t *findSmemItem(uint16_t id, uint32_t *outSize) {
    uint32_t at = 0u, bytes = 0u;
    if (qcom_smem_find(&g.smem, &g.part, id, &at, &bytes) != QcomSmemOk) return nullptr;
    if (outSize) *outSize = bytes;
    return g.smemW.va + at;
}

/* ---- OPLUS SMEM_SENSOR (item 130) devinfo table for SLPI custom drivers ----
 * Matches LineageOS/android_kernel_oneplus_sm8250 oplus_sensor_devinfo.{h,c}
 * and OPD2101 live.dts:28488-28550. */
namespace {
constexpr uint16_t kOplusSmemSensorItem = 130u;
constexpr uint8_t  kOplusDefaultConfig  = 0xFFu;

struct OplusSensorFeature {
    int32_t reg[10];
    int32_t parameter[25];
    int32_t feature[10];
};
struct OplusSensorHw {
    uint8_t sensor_name;
    uint8_t bus_number;
    uint8_t direction;
    uint8_t irq_number;
    OplusSensorFeature feature;
};
struct OplusSensorVector {
    int32_t sensor_id;
    OplusSensorHw hw[3];
};
struct OplusSensorVectorOld {
    int32_t sensor_id;
    OplusSensorHw hw[2];
};
struct OplusSensorAlgorithm {
    int32_t sensor_id;
    int32_t parameter[15];
    int32_t feature[5];
};
struct OplusSensorInfo {
    int32_t magic_num;
    OplusSensorVector s_vector[11];
    OplusSensorAlgorithm a_vector[8];
};
struct OplusSensorInfoOld {
    int32_t magic_num;
    OplusSensorVectorOld s_vector[11];
    OplusSensorAlgorithm a_vector[8];
};
static_assert(sizeof(OplusSensorInfo) == 6792, "OplusSensorInfo size mismatch");
static_assert(sizeof(OplusSensorInfoOld) == 4768, "OplusSensorInfoOld size mismatch");

OplusSensorInfo gOplusSensorBuf;
OplusSensorInfoOld gOplusSensorOldBuf;

void fillOplusSensorHwCommon(OplusSensorHw &hw, uint8_t name, uint8_t bus, uint8_t dir, uint8_t irq) {
    hw.sensor_name = name;
    hw.bus_number = bus;
    hw.direction = dir;
    hw.irq_number = irq;
}

template <typename VecT, typename InfoT>
void fillOplusDevinfo(InfoT &info) {
    static const int32_t kMag0Para[18] = {
        0x23ea, 0, 0x5fa, 0, 0x75, 1,
        0x5e4,  0, 0x2542, 0, 0xdc, 1,
        0x47e,  0, 0x51f,  1, 0x289c, 0,
    };
    static const int32_t kMag1Para[18] = {
        10000, 0, 0, 0, 0, 0,
        0, 0, 10000, 0, 0, 0,
        0, 0, 0, 0, 10000, 0,
    };
    memset(&info, 0, sizeof(info));
    info.magic_num = 0;

    /* OPLUS_ACCEL (0): gsensor@0 ICM4X6XX dir=7, gsensor@1 BMI260 dir=1 */
    VecT &accel = info.s_vector[0];
    accel.sensor_id = 0;
    fillOplusSensorHwCommon(accel.hw[0], 0x20u, kOplusDefaultConfig, 7u, kOplusDefaultConfig);
    accel.hw[0].feature.feature[0] = 0;
    fillOplusSensorHwCommon(accel.hw[1], 0x08u, kOplusDefaultConfig, 1u, kOplusDefaultConfig);
    accel.hw[1].feature.feature[0] = 0;

    /* OPLUS_MAG (2): msensor@0 AKM09918 dir=0, msensor@1 MMC5603 dir=0 */
    VecT &mag = info.s_vector[2];
    mag.sensor_id = 2;
    fillOplusSensorHwCommon(mag.hw[0], 0x01u, kOplusDefaultConfig, 0u, kOplusDefaultConfig);
    memcpy(mag.hw[0].feature.parameter, kMag0Para, sizeof(kMag0Para));
    fillOplusSensorHwCommon(mag.hw[1], 0x02u, kOplusDefaultConfig, 0u, kOplusDefaultConfig);
    memcpy(mag.hw[1].feature.parameter, kMag1Para, sizeof(kMag1Para));

    /* OPLUS_CCT (6): cctsensor@0 CCT_TCS3408 bus=5 */
    VecT &cct = info.s_vector[6];
    cct.sensor_id = 6;
    fillOplusSensorHwCommon(cct.hw[0], 0x01u, 5u, kOplusDefaultConfig, kOplusDefaultConfig);
    cct.hw[0].feature.feature[0] = 1;  /* decoupled-driver */
    cct.hw[0].feature.feature[1] = 7;  /* publish-sensors */
    cct.hw[0].feature.feature[2] = 0;  /* is-ch-dri */
    cct.hw[0].feature.feature[3] = 25; /* timer-size (0x19) */
    cct.hw[0].feature.feature[4] = 2;  /* fac-cali-sensor */
    cct.hw[0].feature.parameter[0]  = 1;      /* para-matrix */
    cct.hw[0].feature.parameter[1]  = 100000; /* atime (0x186a0) */
    cct.hw[0].feature.parameter[2]  = 50000;  /* first-atime (0xc350) */
    cct.hw[0].feature.parameter[4]  = 32;     /* first-again (0x20) */
    cct.hw[0].feature.parameter[5]  = 128;    /* fac-cali-again (0x80) */
    cct.hw[0].feature.parameter[10] = 1;      /* algo-flag */

    /* Virtual sensors: lux_aod (1), fp_display (3), free_fall (4) */
    info.a_vector[1].sensor_id = 1;
    info.a_vector[1].parameter[0] = 12; /* thrd-low (0xc) */
    info.a_vector[1].parameter[1] = 50; /* thrd-high (0x32) */
    info.a_vector[1].parameter[2] = 1;  /* als-type */
    info.a_vector[3].sensor_id = 3;
    info.a_vector[3].parameter[0] = 0;  /* prox-type */
    info.a_vector[4].sensor_id = 4;
}

void writeSmemWords(uint32_t off, const void *src, uint32_t bytes) {
    const uint8_t *p = static_cast<const uint8_t *>(src);
    for (uint32_t i = 0; i < bytes; i += 4u) {
        uint32_t w = 0u;
        memcpy(&w, p + i, 4u);
        qcom_smem_write32(&g.smem, off + i, w);
    }
}
} // namespace

void populateOplusSensorDevinfoLocked() {
    QcomSmemPartition global = {};
    int rc = qcom_smem_partition(&g.smem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global);
    if (rc != QcomSmemOk) {
        g.smem130Rc = rc;
        g.smem130Mode = 0u;
        IOLog("[J716F slpi] SMEM_SENSOR(130) global partition err=%d\n", rc);
        return;
    }
    uint32_t off = 0u, sz = 0u;
    rc = qcom_smem_find(&g.smem, &global, kOplusSmemSensorItem, &off, &sz);
    bool newlyAlloc = false;
    if (rc == QcomSmemMissing) {
        if (!lockSmem()) {
            g.smem130Rc = -16;
            return;
        }
        rc = qcom_smem_alloc(&g.smem, &global, kOplusSmemSensorItem, sizeof(OplusSensorInfo));
        unlockSmem();
        if (rc != QcomSmemOk && rc != QcomSmemExists) {
            g.smem130Rc = rc;
            IOLog("[J716F slpi] SMEM_SENSOR(130) alloc err=%d\n", rc);
            return;
        }
        newlyAlloc = (rc == QcomSmemOk);
        rc = qcom_smem_find(&g.smem, &global, kOplusSmemSensorItem, &off, &sz);
    }
    if (rc != QcomSmemOk) {
        g.smem130Rc = rc;
        return;
    }
    g.smem130Size = sz;
    if (sz == sizeof(OplusSensorInfo)) {
        fillOplusDevinfo<OplusSensorVector>(gOplusSensorBuf);
        writeSmemWords(off, &gOplusSensorBuf, sizeof(OplusSensorInfo));
        g.smem130Mode = newlyAlloc ? 3u : 1u;
        g.smem130Rc = 0;
    } else if (sz == sizeof(OplusSensorInfoOld)) {
        fillOplusDevinfo<OplusSensorVectorOld>(gOplusSensorOldBuf);
        writeSmemWords(off, &gOplusSensorOldBuf, sizeof(OplusSensorInfoOld));
        g.smem130Mode = 2u;
        g.smem130Rc = 0;
    } else {
        g.smem130Mode = 0u;
        g.smem130Rc = -22;
    }
    IOLog("[J716F slpi] SMEM_SENSOR(130) mode=%u sz=%u rc=%d\n",
          g.smem130Mode, g.smem130Size, g.smem130Rc);
}

void readCrashReason() {
    QcomSmemPartition global = {};
    uint32_t at = 0u, bytes = 0u;
    if (qcom_smem_partition(&g.smem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) != QcomSmemOk) return;
    if (qcom_smem_find(&g.smem, &global, J716F_SMEM_ITEM_SLPI_CRASH, &at, &bytes) != QcomSmemOk || !bytes) return;
    size_t n = 0;
    for (; n < sizeof(g.crashText) - 1u && n < bytes; ++n) {
        const char c = static_cast<char>(g.smemW.va[at + n]);
        if (!c) break;
        g.crashText[n] = (c >= 32 && c < 127) ? c : '.';
    }
    g.crashText[n] = '\0';
}

/* ---- SM8250 SIP SMC64 PAS call ---- */
struct ScmRes {
    int64_t x0;
    uint64_t x1;
};

ScmRes callPasScm(uint32_t cmd, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c) {
    ScmRes r = {-1, 0};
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
        if (r.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(30);
    }
    g.lastScmX0 = r.x0;
    g.lastScmX1 = r.x1;
    return r;
}

/* ---- Doorbell wrappers ---- */
void smp2pKick() {
    if (&j716f_qcom_ipcc_ring) {
        j716f_qcom_ipcc_ring(QCOM_IPCC_CLIENT_SLPI, QCOM_IPCC_SIGNAL_SMP2P);
    }
}

void glinkKickCb(void *) {
    if (&j716f_qcom_ipcc_ring) {
        j716f_qcom_ipcc_ring(QCOM_IPCC_CLIENT_SLPI, QCOM_IPCC_SIGNAL_GLINK_QMP);
    }
}

/* ---- GLINK + QRTR TX helper ---- */
int sendQrtrLocked(const uint8_t *pkt, uint32_t len) {
    if (!g.ipcrtrOpen || !g.ipcrtrCh) return -19;
    const int rc = qcom_glink_send(&g.glink, g.ipcrtrCh, pkt, len);
    if (rc == QcomGlinkOk) {
        ++g.glinkTx;
        ++g.qrtr.tx_packets;
    }
    return rc;
}

int sendQrtrRetry(const uint8_t *pkt, uint32_t len, uint32_t timeoutMs) {
    const uint32_t t0 = nowMs();
    int rc = QcomGlinkAgain;
    while (nowMs() - t0 < timeoutMs) {
        if (g.glinkLock) IOLockLock(g.glinkLock);
        rc = sendQrtrLocked(pkt, len);
        if (g.glinkLock) IOLockUnlock(g.glinkLock);
        if (rc != QcomGlinkAgain) return rc;
        IOSleep(2);
    }
    return rc;
}

/* ---- SNS event decoder callback ---- */
void onSnsEvent(void *, J716fSnsSuid suid, uint32_t msgId, uint64_t,
                const uint8_t *payload, uint32_t payloadLen) {
    if (msgId == J716F_SNS_MSGID_SUID_EVENT && payload && payloadLen > 0u) {
        J716fSnsSuidEvent ev = {};
        if (j716f_sns_decode_suid_event(payload, payloadLen, &ev) == 0) {
            for (unsigned i = 0; i < sizeof(g.sensors) / sizeof(g.sensors[0]); ++i) {
                if (strcmp(g.sensors[i].name, ev.data_type) == 0) {
                    g.sensors[i].count = ev.count;
                    if (ev.count > 0u) {
                        g.sensors[i].found = true;
                        g.sensors[i].suid = ev.suids[0];
                    }
                    IOLog("[J716F slpi] SUID '%s': count=%u first=0x%016llx:%016llx\n",
                          ev.data_type, ev.count,
                          ev.count ? static_cast<unsigned long long>(ev.suids[0].high) : 0ULL,
                          ev.count ? static_cast<unsigned long long>(ev.suids[0].low) : 0ULL);
                    break;
                }
            }
        }
        return;
    }

    if (msgId == J716F_SNS_MSGID_STD_SENSOR_EV && payload && payloadLen > 0u) {
        J716fSnsSensorSample sample = {};
        if (j716f_sns_decode_sensor_event(payload, payloadLen, &sample) != 0) return;
        if (g.sensors[0].found && suid.low == g.sensors[0].suid.low && suid.high == g.sensors[0].suid.high) {
            if (sample.count >= 3u) {
                g.accelMilli[0] = sample.milli[0];
                g.accelMilli[1] = sample.milli[1];
                g.accelMilli[2] = sample.milli[2];
                g.accelStatus = sample.status;
                ++g.accelSamples;
                if (!gOrientFilterInited) {
                    j716f_orient_filter_init(&gOrientFilter, 4u);
                    /* AdrenoMetal now supports MTLTextureDescriptor.rotation (OpdRotShadow v1):
                     * mode >= 2 enables full 4-way (0/90/180/270) auto-rotation. */
                    j716f_orient_filter_set_portrait(&gOrientFilter, (gSensorBootMode >= 2u) ? 1u : 0u);
                    gOrientFilterInited = true;
                }
                if (j716f_orient_filter_update(&gOrientFilter,
                                               sample.milli[0], sample.milli[1], sample.milli[2])) {
                    g.orientVal = static_cast<int32_t>(gOrientFilter.current);
                    ++g.orientSamples;
                    __atomic_store_n(&gHidPendingOrient, gOrientFilter.current, __ATOMIC_RELEASE);
                    IOLog("[J716F slpi] orient -> %u accel=(%d,%d,%d)\n",
                          gOrientFilter.current, sample.milli[0], sample.milli[1], sample.milli[2]);
                }
                __atomic_store_n(&gHidPendingAccel, 1u, __ATOMIC_RELEASE);
            }
        } else if (g.sensors[1].found && suid.low == g.sensors[1].suid.low && suid.high == g.sensors[1].suid.high) {
            if (sample.count >= 3u) {
                g.gyroMilli[0] = sample.milli[0];
                g.gyroMilli[1] = sample.milli[1];
                g.gyroMilli[2] = sample.milli[2];
                ++g.gyroSamples;
                __atomic_store_n(&gHidPendingGyro, 1u, __ATOMIC_RELEASE);
            }
        } else if (g.sensors[2].found && suid.low == g.sensors[2].suid.low && suid.high == g.sensors[2].suid.high) {
            if (sample.count >= 1u) {
                g.alsMilliLux = sample.milli[0];
                g.alsStatus = sample.status;
                ++g.alsSamples;
                if (&opd2101_als_hid_push && sample.milli[0] >= 0) {
                    opd2101_als_hid_push(static_cast<uint32_t>(sample.milli[0]));
                }
            }
        } else if (g.sensors[3].found && suid.low == g.sensors[3].suid.low && suid.high == g.sensors[3].suid.high) {
            if (sample.count >= 1u) {
                g.orientVal = sample.milli[0] / 1000;
                ++g.orientSamples;
            }
        } else if (g.sensors[5].found && suid.low == g.sensors[5].suid.low && suid.high == g.sensors[5].suid.high) {
            if (sample.count >= 1u) {
                const int32_t nowHall = sample.milli[0] / 1000;
                g.hallVal = nowHall;
                ++g.hallSamples;
                static int8_t sLastHall = -1;
                uint32_t hallLid = 1u;
                PE_parse_boot_argn("hall-lid", &hallLid, sizeof(hallLid));
                if (hallLid != 0u && sLastHall >= 0 && nowHall != sLastHall) {
                    if (nowHall == 1 && &opd2101_backlight_on_sleep) {
                        opd2101_backlight_on_sleep();
                        IOLog("[OPD2101 hall] lid closed -> backlight off\n");
                    } else if (nowHall == 0 && &opd2101_backlight_on_wake) {
                        opd2101_backlight_on_wake();
                        IOLog("[OPD2101 hall] lid opened -> backlight on\n");
                    }
                }
                sLastHall = static_cast<int8_t>(nowHall ? 1 : 0);
            }
        }
    }
}

/* ---- GLINK callbacks (both IPCRTR and fastrpcglink-apps-dsp) ---- */
void glinkStateCb(void *, QcomGlinkChannel *ch, int up) {
    if (strcmp(ch->name, J716F_SLPI_QRTR_CHANNEL) == 0) {
        if (up) {
            g.ipcrtrCh = ch;
            g.ipcrtrOpen = true;
            g.stage = kStQrtrOpen;
            IOLog("[J716F slpi] GLINK channel '%s' up!\n", ch->name);
        } else if (ch == g.ipcrtrCh) {
            g.ipcrtrOpen = false;
        }
    } else if (strcmp(ch->name, J716F_SLPI_FASTRPC_CHANNEL) == 0) {
        if (up) {
            g.frpcCh = ch;
            g.frpcOpen = true;
            IOLog("[J716F slpi] GLINK channel '%s' up!\n", ch->name);
        } else if (ch == g.frpcCh) {
            g.frpcOpen = false;
        }
    }
}

struct PendingResume {
    uint32_t dstNode;
    uint32_t clientNode;
    uint32_t clientPort;
};
struct PendingReply {
    bool sendHello;
    PendingResume resumes[8];
    uint32_t resumeHead;
    uint32_t resumeTail;
};
PendingReply gPendingReply = {};

void glinkReceiveCb(void *, QcomGlinkChannel *ch, const uint8_t *data, uint32_t length) {
    ++g.glinkRx;
    if (!data) return;

    if (ch == g.frpcCh) {
        J716fFrpcRsp rsp = {};
        if (j716f_frpc_parse_rsp(data, length, &rsp) == 0) {
            if ((rsp.ctx & 0xFFFFFFFFULL) == 0xABCDABCDULL) {
                return; /* DSP PD exit notification sentinel */
            }
            gFrpcRsp = rsp;
            __atomic_store_n(&gFrpcRspFlag, 1u, __ATOMIC_RELEASE);
        }
        return;
    }

    if (ch != g.ipcrtrCh || length < J716F_QRTR_HDR_BYTES) return;

    J716fQrtrRx rx = {};
    if (j716f_qrtr_ingest(&g.qrtr, data, length, &rx) != 0) return;

    if (rx.need_hello_reply) {
        gPendingReply.sendHello = true;
    }
    if (rx.need_resume_tx) {
        const uint32_t next = (gPendingReply.resumeHead + 1u) & 7u;
        if (next != gPendingReply.resumeTail) {
            gPendingReply.resumes[gPendingReply.resumeHead] = {
                rx.hdr.src_node,
                rx.hdr.dst_node,
                rx.hdr.dst_port,
            };
            gPendingReply.resumeHead = next;
        }
    }

    if (rx.hdr.type == J716F_QRTR_TYPE_NEW_SERVER && rx.payload_len >= J716F_QRTR_CTRL_BYTES) {
        const J716fQrtrService *s = (g.qrtr.server_count > 0u)
                                        ? &g.qrtr.servers[g.qrtr.server_count - 1u]
                                        : nullptr;
        if (s) {
            IOLog("[J716F slpi] QRTR NEW_SERVER svc=%u inst=0x%x node=%u port=%u\n",
                  s->service, s->instance, s->node, s->port);
        }
    } else if (rx.hdr.type == J716F_QRTR_TYPE_NEW_LOOKUP && rx.payload_len >= J716F_QRTR_CTRL_BYTES) {
        const J716fQrtrService *s = (g.qrtr.lookup_count > 0u)
                                        ? &g.qrtr.lookups[g.qrtr.lookup_count - 1u]
                                        : nullptr;
        if (s) {
            IOLog("[J716F slpi] QRTR NEW_LOOKUP svc=%u inst=0x%x node=%u port=%u\n",
                  s->service, s->instance, s->node, s->port);
        }
    } else if (rx.hdr.type == J716F_QRTR_TYPE_DATA && rx.payload_len >= J716F_QMI_HDR_BYTES) {
        J716fQmiMsg qm = {};
        if (j716f_qmi_parse(rx.payload, rx.payload_len, &qm) == 0) {
            if (qm.flags == J716F_QMI_FLAG_RESP && qm.msg_id == J716F_QMI_SNS_CLIENT_RESP_V01) {
                ++g.qmiRespRx;
                (void)j716f_qmi_sns_parse_resp(&qm, &g.lastQmiRes, &g.lastQmiErr, &g.lastClientId);
            } else if (qm.flags == J716F_QMI_FLAG_IND &&
                       (qm.msg_id == J716F_QMI_SNS_CLIENT_REPORT_IND_V01 ||
                        qm.msg_id == J716F_QMI_SNS_CLIENT_JUMBO_IND_V01)) {
                ++g.qmiIndRx;
                uint64_t cid = 0u;
                const uint8_t *pb = nullptr;
                uint32_t pbLen = 0u;
                if (j716f_qmi_sns_parse_ind(&qm, &cid, &pb, &pbLen) == 0 && pb && pbLen > 0u) {
                    (void)j716f_sns_decode_client_event_msg(pb, pbLen, onSnsEvent, nullptr);
                }
            }
        }
    }
}

/* ---- FastRPC synchronous invoke helper ---- */
static uint32_t gFrpcPd = J716F_FRPC_PD_SENSORS;

int frpcInvokeSync(int32_t clientId, uint32_t handle, uint32_t sc,
                   const J716fFrpcArg *args, uint32_t timeoutMs, int32_t *outRetval) {
    if (!g.frpcOpen || !g.frpcCh || !g.frpcDmaVa) return -19;
    const uint64_t ctx = (static_cast<uint64_t>(g.frpcSeq++) << 16) | (1ULL << 8) | (gFrpcPd & 0xFFu);
    J716fFrpcLayout lay = {};
    J716fFrpcMsg msg = {};
    int rc = j716f_frpc_pack_invoke(g.frpcDmaVa, g.frpcDmaIova, kFrpcDmaBytes,
                                    clientId, 1, ctx, handle, sc, args, &lay, &msg);
    if (rc != 0) return rc;
    cacheRange(g.frpcDmaVa, lay.aligned_size, 0);
    __atomic_store_n(&gFrpcRspFlag, 0u, __ATOMIC_RELEASE);

    const uint32_t t0 = nowMs();
    rc = QcomGlinkAgain;
    while (nowMs() - t0 < 2000u) {
        if (g.glinkLock) IOLockLock(g.glinkLock);
        rc = qcom_glink_send(&g.glink, g.frpcCh, &msg, sizeof(msg));
        if (g.glinkLock) IOLockUnlock(g.glinkLock);
        if (rc != QcomGlinkAgain) break;
        IOSleep(2);
    }
    if (rc != QcomGlinkOk) return rc;
    ++g.glinkTx;

    const uint32_t tWait = nowMs();
    while (timeoutMs == 0u || (nowMs() - tWait < timeoutMs)) {
        if (__atomic_load_n(&gFrpcRspFlag, __ATOMIC_ACQUIRE)) {
            cacheRange(g.frpcDmaVa, lay.aligned_size, 2);
            j716f_frpc_unpack_outputs(g.frpcDmaVa, &lay, args);
            if (outRetval) *outRetval = gFrpcRsp.retval;
            return 0;
        }
        IOSleep(2);
    }
    return -110;
}

bool preallocSlpiDma() {
    if ((g.frpcDmaMem || g.frpcDmaMap) && g.frpcDmaVa) return true;
    if (&j716f_slpi_dma_arena) {
        uint64_t pa = 0ULL, bytes = 0ULL;
        if (j716f_slpi_dma_arena(&pa, &bytes) &&
            pa && bytes >= kFrpcDmaBytes && pa + kFrpcDmaBytes <= 0x100000000ULL) {
            IODeviceMemory *mem = IODeviceMemory::withRange(pa, kFrpcDmaBytes);
            IOMemoryMap *map = mem ? mem->map(kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;
            if (mem) mem->release();
            if (map) {
                g.frpcDmaMap = map;
                g.frpcDmaVa = reinterpret_cast<uint8_t *>(map->getVirtualAddress());
                g.frpcDmaPa = pa;
                g.frpcDmaIova = (static_cast<uint64_t>(J716F_SLPI_SMMU_SID_IDX) << 32) | (pa & 0xFFFFFFFFULL);
                bzero(g.frpcDmaVa, kFrpcDmaBytes);
                IOLog("[J716F slpi] preallocSlpiDma OK (arena) pa=0x%llx iova=0x%llx bytes=%u\n",
                      static_cast<unsigned long long>(g.frpcDmaPa),
                      static_cast<unsigned long long>(g.frpcDmaIova),
                      kFrpcDmaBytes);
                return true;
            }
        }
    }
    static const uint64_t kMasks[2] = {0xF7FFF000ULL, 0xFFFFF000ULL};
    for (unsigned i = 0; i < 2u; ++i) {
        g.frpcDmaMem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task,
            static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
            kFrpcDmaBytes, kMasks[i]);
        if (!g.frpcDmaMem || g.frpcDmaMem->prepare() != kIOReturnSuccess) {
            if (g.frpcDmaMem) { g.frpcDmaMem->release(); g.frpcDmaMem = nullptr; }
            continue;
        }
        addr64_t segLen = 0;
        g.frpcDmaPa = g.frpcDmaMem->getPhysicalSegment(0, &segLen);
        g.frpcDmaVa = static_cast<uint8_t *>(g.frpcDmaMem->getBytesNoCopy());
        if (!g.frpcDmaVa || segLen < kFrpcDmaBytes || g.frpcDmaPa >= 0x100000000ULL) {
            g.frpcDmaMem->release();
            g.frpcDmaMem = nullptr;
            g.frpcDmaVa = nullptr;
            continue;
        }
        g.frpcDmaIova = (static_cast<uint64_t>(J716F_SLPI_SMMU_SID_IDX) << 32) | (g.frpcDmaPa & 0xFFFFFFFFULL);
        IOLog("[J716F slpi] preallocSlpiDma OK mask=0x%llx pa=0x%llx iova=0x%llx\n",
              static_cast<unsigned long long>(kMasks[i]),
              static_cast<unsigned long long>(g.frpcDmaPa),
              static_cast<unsigned long long>(g.frpcDmaIova));
        return true;
    }
    IOLog("[J716F slpi] preallocSlpiDma failed (bytes=%u)\n", kFrpcDmaBytes);
    return false;
}

int setupSlpiSmmuAndDma() {
    if (!preallocSlpiDma()) return -12;
    if (!g.smmuReady) {
        if (!mapWindow(g.smmuW, J716F_AUDIO_APPS_SMMU_PHYS, J716F_AUDIO_APPS_SMMU_SIZE)) return -12;
        struct smmu_io sio = {const_cast<uint8_t *>(g.smmuW.va), smmuRdCb, smmuWrCb};
        struct smmu_plan plan = smmu_plan_bypass(&sio, J716F_SLPI_SMMU_SID, g.frpcDmaPa, kFrpcDmaBytes);
        g.smmuSlot = static_cast<int>(plan.slot);
        g.smmuBank = static_cast<int>(plan.bank);
        if (plan.error) {
            IOLog("[J716F slpi] smmu plan failed: %s\n", plan.error);
            return -102;
        }
        if (const char *err = smmu_configure_bypass(&sio, &plan, J716F_SLPI_SMMU_SID)) {
            IOLog("[J716F slpi] smmu cfg failed: %s\n", err);
            return -102;
        }
        IOLog("[J716F slpi] FastRPC DMA pa=0x%llx iova=0x%llx smmu=(slot=%d bank=%d pages=%u)\n",
              static_cast<unsigned long long>(g.frpcDmaPa),
              static_cast<unsigned long long>(g.frpcDmaIova),
              g.smmuSlot, g.smmuBank, plan.pages);
        g.smmuReady = true;
    }
    g.frpcStage = 1;
    return 0;
}

void slpiListenerThread(void *, wait_result_t) {
    mountSensorExt4();
    int rc = setupSlpiSmmuAndDma();
    if (rc != 0) {
        g.frpcLastErr = rc;
        IOLog("[J716F slpi] FastRPC DMA/SMMU setup failed rc=%d\n", rc);
        return;
    }

    /* Wait up to 4 s for fastrpcglink-apps-dsp channel */
    const uint32_t t0 = nowMs();
    while (!g.frpcOpen && nowMs() - t0 < 4000u) IOSleep(5);
    if (!g.frpcOpen) {
        g.frpcLastErr = -110;
        IOLog("[J716F slpi] fastrpcglink-apps-dsp did not open\n");
        return;
    }

    /* Wait up to 3 s for sensorspd (QMI SNS_CLIENT_SVC = 400) before attaching */
    const uint32_t tSns = nowMs();
    while (nowMs() - tSns < 3000u) {
        if (j716f_qrtr_find_server(&g.qrtr, J716F_QMI_SVC_SNS_CLIENT)) break;
        IOSleep(15);
    }
    IOSleep(100);

    constexpr int32_t kClientId = 1;
    int32_t dspRet = -1;

    /* Step 1: INIT_ATTACH(SENSORS_PD=2) with retry (sscrpcd restarts every 25ms until ready) */
    gFrpcPd = J716F_FRPC_PD_SENSORS;
    int32_t cidArg = kClientId;
    J716fFrpcArg attachArgs[1] = { {&cidArg, sizeof(cidArg)} };
    for (unsigned attempt = 0; attempt < 12u; ++attempt) {
        dspRet = -1;
        rc = frpcInvokeSync(0, J716F_FRPC_HANDLE_INIT,
                            j716f_frpc_scalars(J716F_FRPC_RMID_INIT_ATTACH, 1u, 0u),
                            attachArgs, 3000u, &dspRet);
        if (rc == 0 && dspRet == 0) {
            IOLog("[J716F slpi] FastRPC INIT_ATTACH(SENSORS_PD) OK on attempt %u\n", attempt + 1u);
            break;
        }
        if (attempt == 0u || attempt == 11u) {
            IOLog("[J716F slpi] FastRPC INIT_ATTACH(SENSORS_PD) attempt=%u rc=%d dspRet=%d (0x%x)\n",
                  attempt + 1u, rc, dspRet, static_cast<uint32_t>(dspRet));
        }
        IOSleep(100);
    }

    if (rc != 0 || dspRet != 0) {
        /* Dump apps_smmu global & CB fault status and test ROOT_PD diagnostic */
        if (g.smmuW.va) {
            const uint32_t gfsr = smmuRdCb(const_cast<uint8_t *>(g.smmuW.va), 0x48u);
            const uint32_t gfsynr0 = smmuRdCb(const_cast<uint8_t *>(g.smmuW.va), 0x50u);
            const uint32_t gfsynr1 = smmuRdCb(const_cast<uint8_t *>(g.smmuW.va), 0x54u);
            IOLog("[J716F slpi] SMMU GFSR=0x%x GFSYNR0=0x%x GFSYNR1=0x%x\n", gfsr, gfsynr0, gfsynr1);
        }
        gFrpcPd = J716F_FRPC_PD_ROOT;
        int32_t rootRet = -1;
        int rrc = frpcInvokeSync(0, J716F_FRPC_HANDLE_INIT,
                                 j716f_frpc_scalars(J716F_FRPC_RMID_INIT_ATTACH, 1u, 0u),
                                 attachArgs, 3000u, &rootRet);
        IOLog("[J716F slpi] FastRPC INIT_ATTACH(ROOT_PD) fallback rc=%d dspRet=%d (0x%x)\n",
              rrc, rootRet, static_cast<uint32_t>(rootRet));
        if (rrc == 0 && rootRet == 0) {
            rc = 0;
            dspRet = 0;
        } else {
            g.frpcLastErr = rc ? rc : dspRet;
            return;
        }
    }
    g.frpcStage = 2;

    /* Step 2: remotectl_open("adsp_default_listener") -> register() -> close() */
    const char kDefMod[] = "adsp_default_listener";
    uint32_t openIn0[2] = {static_cast<uint32_t>(sizeof(kDefMod)), 128u};
    uint32_t openOut0[2] = {0u, 0u};
    char dlErr[128] = {};
    J716fFrpcArg openArgs[4] = {
        {openIn0, sizeof(openIn0)},
        {const_cast<char *>(kDefMod), static_cast<uint32_t>(sizeof(kDefMod))},
        {openOut0, sizeof(openOut0)},
        {dlErr, sizeof(dlErr)},
    };
    rc = frpcInvokeSync(kClientId, J716F_FRPC_HANDLE_REMOTECTL,
                        j716f_frpc_scalars(0u, 2u, 2u), openArgs, 3000u, &dspRet);
    IOLog("[J716F slpi] FastRPC remotectl_open(default_listener) rc=%d dsp=%d h=%u dl=%d\n",
          rc, dspRet, openOut0[0], static_cast<int32_t>(openOut0[1]));
    if (rc == 0 && dspRet == 0 && openOut0[1] == 0u) {
        const uint32_t regHandle = openOut0[0];
        rc = frpcInvokeSync(kClientId, regHandle,
                            j716f_frpc_scalars(0u, 0u, 0u), nullptr, 3000u, &dspRet);
        IOLog("[J716F slpi] FastRPC adsp_default_listener_register rc=%d dsp=%d\n", rc, dspRet);
        uint32_t clsIn0[2] = {regHandle, 128u};
        uint32_t clsOut0[1] = {0u};
        J716fFrpcArg clsArgs[3] = {
            {clsIn0, sizeof(clsIn0)},
            {clsOut0, sizeof(clsOut0)},
            {dlErr, sizeof(dlErr)},
        };
        (void)frpcInvokeSync(kClientId, J716F_FRPC_HANDLE_REMOTECTL,
                             j716f_frpc_scalars(1u, 1u, 2u), clsArgs, 2000u, &dspRet);
    }
    g.frpcStage = 3;

    /* Step 3: adsp_listener_init2 (handle=3, method=3) */
    rc = frpcInvokeSync(kClientId, J716F_FRPC_HANDLE_LISTENER,
                        j716f_frpc_scalars(J716F_FRPC_LISTENER_INIT2, 0u, 0u),
                        nullptr, 3000u, &dspRet);
    IOLog("[J716F slpi] FastRPC adsp_listener_init2 rc=%d dsp=%d\n", rc, dspRet);
    if (rc != 0 || dspRet != 0) {
        g.frpcLastErr = rc ? rc : dspRet;
        return;
    }
    g.frpcStage = 4;

    /* Step 4: Reverse RPC main loop (adsp_listener_next2) */
    J716fAppsStdOps ops = {};
    ops.open_file   = vfsOpenFile;
    ops.close_file  = vfsCloseFile;
    ops.read_file   = vfsReadFile;
    ops.write_file  = vfsWriteFile;
    ops.seek_file   = vfsSeekFile;
    ops.tell_file   = vfsTellFile;
    ops.len_file    = vfsLenFile;
    ops.open_dir    = vfsOpenDir;
    ops.close_dir   = vfsCloseDir;
    ops.read_dir    = vfsReadDir;
    ops.stat_path   = vfsStatPath;
    ops.remove_path = vfsRemovePath;
    ops.rename_path = vfsRenamePath;
    ops.log_call    = vfsLogCall;

    uint32_t retRctx = 0u;
    uint32_t retRes = 0xFFFFFFFFu;
    uint32_t retOutLen = 0u;
    g.frpcStage = 5;

    while (g.glinkRunning && g.frpcOpen) {
        uint32_t nextIn0[4] = {retRctx, retRes, retOutLen, kFrpcInWireCap};
        uint32_t nextOut0[4] = {0u, 0u, 0u, 0u};
        J716fFrpcArg nextArgs[4] = {
            {nextIn0, sizeof(nextIn0)},
            {gFrpcOutWire, retOutLen},
            {nextOut0, sizeof(nextOut0)},
            {gFrpcInWire, kFrpcInWireCap},
        };
        /* next2 blocks until SLPI has a reverse RPC call (timeout=0 waits cleanly) */
        rc = frpcInvokeSync(kClientId, J716F_FRPC_HANDLE_LISTENER,
                            j716f_frpc_scalars(J716F_FRPC_LISTENER_NEXT2, 2u, 2u),
                            nextArgs, 0u, &dspRet);
        if (rc != 0 || dspRet != 0) {
            g.frpcLastErr = rc ? rc : dspRet;
            IOLog("[J716F slpi] adsp_listener_next2 exited rc=%d dsp=%d\n", rc, dspRet);
            break;
        }
        const uint32_t rctx     = nextOut0[0];
        const uint32_t rhandle  = nextOut0[1];
        const uint32_t rsc      = nextOut0[2];
        const uint32_t rinLen   = nextOut0[3];
        ++g.frpcCalls;

        uint32_t outLen = 0u;
        if (rinLen <= kFrpcInWireCap) {
            retRes = j716f_frpc_dispatch_reverse(&ops, rhandle, rsc,
                                                 gFrpcInWire, rinLen,
                                                 gFrpcOutWire, kFrpcOutWireCap, &outLen);
        } else {
            retRes = J716F_FRPC_AEE_ENOMEMORY;
        }
        retRctx = rctx;
        retOutLen = outLen;
    }
}

void serviceSmp2p() {
    if (!g.p2p.in) {
        volatile uint8_t *inItem = findSmemItem(J716F_SMEM_ITEM_SLPI_SMP2P_IN, nullptr);
        if (inItem && qcom_smp2p_check_in(reinterpret_cast<const volatile uint32_t *>(inItem),
                                          0u, J716F_SLPI_REMOTE_PID) == 0) {
            g.p2p.in = reinterpret_cast<volatile uint32_t *>(inItem);
        }
    }
    if (!g.p2p.in) return;
    uint32_t val = 0u, changed = 0u;
    if (qcom_smp2p_service(&g.p2p, "slave-kernel", &val, &changed) > 0) {
        smp2pKick();
    }
    const int idx = qcom_smp2p_find_in(&g.p2p, "slave-kernel");
    if (idx >= 0) {
        g.smp2pSlaveBits = static_cast<int32_t>(val);
        if (val & J716F_SMP2P_BIT_FATAL) readCrashReason();
    }
    const int seeIdx = qcom_smp2p_find_in(&g.p2p, "sleepstate_see");
    if (seeIdx >= 0) {
        g.smp2pSleepSeeBits = static_cast<int32_t>(qcom_smp2p_in_value(&g.p2p, seeIdx));
    }
}

void serviceGlink() {
    if (g.glinkLock) IOLockLock(g.glinkLock);
    if (!g.glink.rx.data) {
        uint32_t rxSize = 0u;
        volatile uint8_t *rxFifo = findSmemItem(J716F_SMEM_ITEM_SLPI_GLINK_RX, &rxSize);
        if (rxFifo && rxSize >= 256u) {
            qcom_glink_set_rx(&g.glink, rxFifo, rxSize);
        }
    }
    (void)qcom_glink_poll(&g.glink);

    if (g.ipcrtrOpen) {
        if (gPendingReply.sendHello) {
            uint8_t hbuf[64];
            const uint32_t hlen = j716f_qrtr_build_hello(hbuf, sizeof(hbuf), g.qrtr.local_node);
            if (hlen > 0u && sendQrtrLocked(hbuf, hlen) == QcomGlinkOk) {
                g.qrtr.hello_tx = 1u;
                gPendingReply.sendHello = false;
            }
        }
        while (gPendingReply.resumeTail != gPendingReply.resumeHead) {
            const PendingResume &pr = gPendingReply.resumes[gPendingReply.resumeTail];
            uint8_t rbuf[64];
            const uint32_t rlen = j716f_qrtr_build_resume_tx(
                rbuf, sizeof(rbuf), g.qrtr.local_node,
                pr.dstNode, pr.clientNode, pr.clientPort);
            if (rlen > 0u && sendQrtrLocked(rbuf, rlen) == QcomGlinkOk) {
                ++g.qrtr.resume_tx_sent;
                gPendingReply.resumeTail = (gPendingReply.resumeTail + 1u) & 7u;
            } else {
                break;
            }
        }
    }
    if (g.glinkLock) IOLockUnlock(g.glinkLock);
}

void pumpHidDeliver() {
    const uint32_t now = nowMs();
    const uint32_t ovr = __atomic_load_n(&gOrientOverride, __ATOMIC_ACQUIRE);

    SensorHidSinkFn fn = __atomic_load_n(&gHidSinkFn, __ATOMIC_ACQUIRE);
    void *ctx = __atomic_load_n(&gHidSinkCtx, __ATOMIC_ACQUIRE);
    OrientHidSinkFn ofn = __atomic_load_n(&gOrientSinkFn, __ATOMIC_ACQUIRE);
    void *octx = __atomic_load_n(&gOrientSinkCtx, __ATOMIC_ACQUIRE);
    const uint32_t orientCmd = (fn || ofn) ? __atomic_exchange_n(&gHidPendingOrient, 0xFFu, __ATOMIC_ACQ_REL) : 0xFFu;
    if (ofn && orientCmd != 0xFFu) {
        ofn(octx, orientCmd);
    }
    if (fn) {
        bool sendAccel = false;
        if ((ovr >= 1u && ovr <= 6u) && (now - gHidLastAccelMs >= 50u)) {
            gHidLastAccelMs = now;
            sendAccel = true;
        } else if (__atomic_load_n(&gHidPendingAccel, __ATOMIC_ACQUIRE) && (now - gHidLastAccelMs >= 50u)) {
            __atomic_store_n(&gHidPendingAccel, 0u, __ATOMIC_RELEASE);
            gHidLastAccelMs = now;
            sendAccel = true;
        }
        if (sendAccel || orientCmd != 0xFFu) {
            int32_t ax = 0x7FFFFFFF, ay = 0, az = 0;
            if (sendAccel) {
                if (ovr >= 1u && ovr <= 6u) {
                    /* Apple CMAccelerometerData synthetic 1g gravity vectors (milli-g) */
                    static const int32_t kOvrMg[7][3] = {
                        {    0,     0, -1000}, /* 0: unused */
                        {    0, -1000,     0}, /* 1: Portrait */
                        {    0,  1000,     0}, /* 2: PortraitUpsideDown */
                        {-1000,     0,     0}, /* 3: LandscapeLeft */
                        { 1000,     0,     0}, /* 4: LandscapeRight */
                        {    0,     0, -1000}, /* 5: FaceUp */
                        {    0,     0,  1000}, /* 6: FaceDown */
                    };
                    ax = kOvrMg[ovr][0];
                    ay = kOvrMg[ovr][1];
                    az = kOvrMg[ovr][2];
                } else {
                    /*
                     * OPD2101 portrait-native panel (1600x2560): upright portrait puts
                     * reaction force on +Y_slpi (~+9.8 m/s^2) and face-up on +Z_slpi.
                     * Apple CoreMotion expects gravity vector (-1g on Y upright, -1g on Z face-up).
                     */
                    ax = -j716f_accel_mps2_to_mg(g.accelMilli[0]);
                    ay = -j716f_accel_mps2_to_mg(g.accelMilli[1]);
                    az = -j716f_accel_mps2_to_mg(g.accelMilli[2]);
                }
            }
            fn(ctx, ax, ay, az, orientCmd);
        }
    }

    GyroHidSinkFn gfn = __atomic_load_n(&gGyroSinkFn, __ATOMIC_ACQUIRE);
    void *gctx = __atomic_load_n(&gGyroSinkCtx, __ATOMIC_ACQUIRE);
    if (gfn) {
        bool sendGyro = false;
        if ((ovr >= 1u && ovr <= 6u) && (now - gHidLastGyroMs >= 50u)) {
            gHidLastGyroMs = now;
            sendGyro = true;
        } else if (__atomic_load_n(&gHidPendingGyro, __ATOMIC_ACQUIRE) && (now - gHidLastGyroMs >= 50u)) {
            __atomic_store_n(&gHidPendingGyro, 0u, __ATOMIC_RELEASE);
            gHidLastGyroMs = now;
            sendGyro = true;
        }
        if (sendGyro) {
            int32_t gx = 0, gy = 0, gz = 0;
            if (ovr == 0u) {
                /*
                 * BMI220 gyro is milli-rad/s (+X=up, +Y=left, +Z=out); rotate +90 deg about Z
                 * to Apple frame (+X=right=-Y_slpi, +Y=up=+X_slpi, +Z=+Z_slpi) in milli-deg/s.
                 */
                gx = static_cast<int32_t>((static_cast<int64_t>(-g.gyroMilli[1]) * 57296LL) / 1000LL);
                gy = static_cast<int32_t>((static_cast<int64_t>( g.gyroMilli[0]) * 57296LL) / 1000LL);
                gz = static_cast<int32_t>((static_cast<int64_t>( g.gyroMilli[2]) * 57296LL) / 1000LL);
            }
            gfn(gctx, gx, gy, gz);
        }
    }
}

void slpiBackgroundLoop(void *, wait_result_t) {
    while (g.glinkRunning) {
        if (&j716f_qcom_ipcc_drain) j716f_qcom_ipcc_drain();
        (void)__atomic_exchange_n(&g.pendingEv, 0u, __ATOMIC_ACQ_REL);
        serviceSmp2p();
        serviceGlink();
        pumpHidDeliver();
        IOSleep(4);
    }
}

bool ensureMapped() {
    if (!mapWindow(g.smemW, J716F_SMEM_PHYS, J716F_SMEM_SIZE)) return false;
    if (!mapWindow(g.mutexW, J716F_TCSR_MUTEX_SMEM_PHYS, 0x1000u)) return false;
    g.smem.base = g.smemW.va;
    g.smem.size = static_cast<uint32_t>(J716F_SMEM_SIZE);
    if (g.stage < kStMapped) g.stage = kStMapped;
    return true;
}

void runSurveyLocked() {
    if (!ensureMapped()) {
        g.lastErr = -12;
        return;
    }
    uint32_t bits = 0u;
    if (qcom_smem_partition(&g.smem, QCOM_SMEM_HOST_APPS, J716F_SLPI_REMOTE_PID, &g.part) == QcomSmemOk) {
        bits |= (1u << 8);
        const uint16_t ids[5] = {
            J716F_SMEM_ITEM_SLPI_SMP2P_IN,
            J716F_SMEM_ITEM_SLPI_SMP2P_OUT,
            J716F_SMEM_ITEM_SLPI_GLINK_DESC,
            J716F_SMEM_ITEM_SLPI_GLINK_TX,
            J716F_SMEM_ITEM_SLPI_GLINK_RX,
        };
        for (unsigned i = 0; i < 5u; ++i) {
            if (findSmemItem(ids[i], nullptr)) bits |= (1u << i);
        }
    }
    QcomSmemPartition global = {};
    if (qcom_smem_partition(&g.smem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) == QcomSmemOk) {
        bits |= (1u << 9);
    }
    g.smemBits = bits;
    g.smp2pSlaveBits = -1;
    if (volatile uint8_t *in = findSmemItem(J716F_SMEM_ITEM_SLPI_SMP2P_IN, nullptr)) {
        QcomSmp2p v = {};
        v.in = reinterpret_cast<volatile uint32_t *>(in);
        v.local_pid = 0u;
        v.remote_pid = J716F_SLPI_REMOTE_PID;
        if (qcom_smp2p_check_in(v.in, 0u, J716F_SLPI_REMOTE_PID) == 0) {
            const int idx = qcom_smp2p_find_in(&v, "slave-kernel");
            if (idx >= 0) g.smp2pSlaveBits = static_cast<int32_t>(qcom_smp2p_in_value(&v, idx));
        }
    }
    readCrashReason();
    (void)mountModemAndFindSlpi();
    mountSensorExt4();
    if (g.stage < kStSurveyed) g.stage = kStSurveyed;
}

int bootSlpiLocked() {
    if (g.ipcrtrOpen && g.stage >= kStQrtrOpen) return 0;

    runSurveyLocked();
    if (!g.smemW.va) return -12;

    int rc = mountModemAndFindSlpi();
    if (rc != 0) { g.lastErr = rc; g.stage = -kStFwMounted; return rc; }
    g.stage = kStFwMounted;

    if (qcom_smem_partition(&g.smem, QCOM_SMEM_HOST_APPS, J716F_SLPI_REMOTE_PID, &g.part) != QcomSmemOk) {
        g.lastErr = -2; g.stage = -kStSmp2pReady; return -2;
    }
    rc = allocSmemItem(J716F_SMEM_ITEM_SLPI_SMP2P_OUT, QCOM_SMP2P_ITEM_BYTES);
    if (rc != 0) { g.lastErr = rc; g.stage = -kStSmp2pReady; return rc; }
    volatile uint8_t *outItem = findSmemItem(J716F_SMEM_ITEM_SLPI_SMP2P_OUT, nullptr);
    if (!outItem) { g.lastErr = -2; g.stage = -kStSmp2pReady; return -2; }

    qcom_smp2p_init_out(&g.p2p, reinterpret_cast<volatile uint32_t *>(outItem),
                        0u, J716F_SLPI_REMOTE_PID);
    g.masterEntry = qcom_smp2p_add_entry(&g.p2p, "master-kernel");
    g.sleepEntry  = qcom_smp2p_add_entry(&g.p2p, "sleepstate");
    if (g.masterEntry < 0 || g.sleepEntry < 0) {
        g.lastErr = -28; g.stage = -kStSmp2pReady; return -28;
    }
    (void)qcom_smp2p_update(&g.p2p, g.sleepEntry, 1u, 1u);
    populateOplusSensorDevinfoLocked();
    g.stage = kStSmp2pReady;

    if (&j716f_qcom_ipcc_enable) {
        (void)j716f_qcom_ipcc_enable(QCOM_IPCC_CLIENT_SLPI, QCOM_IPCC_SIGNAL_SMP2P);
        (void)j716f_qcom_ipcc_enable(QCOM_IPCC_CLIENT_SLPI, QCOM_IPCC_SIGNAL_GLINK_QMP);
    }
    smp2pKick();
    g.stage = kStDoorbells;

    if (&j716f_qcom_aoss_qmp_send) {
        rc = j716f_qcom_aoss_qmp_send(J716F_SLPI_AOSS_LOAD_STATE);
        if (rc != 0) IOLog("[J716F slpi] AOSS QMP load_state rc=%d (continuing)\n", rc);
    }
    g.stage = kStQmpSent;

    if (&j716f_qcom_vote_proxy_rails) {
        (void)j716f_qcom_vote_proxy_rails(1);
    }
    if (&j716f_qcom_vrm_enable) {
        const int rcL10 = j716f_qcom_vrm_enable("ldoc10", 3000u);
        const int rcL8 = j716f_qcom_vrm_enable("ldoc8", 1800u);
        const int rcL11 = j716f_qcom_vrm_enable("ldoc11", 3000u);
        const int rcL9 = j716f_qcom_vrm_enable("ldoc9", 2856u);
        const int rcL17 = j716f_qcom_vrm_enable("ldoa17", 2856u);
        const int rcL15 = j716f_qcom_vrm_enable("ldoa15", 1800u);
        /* Safe rated init voltages from live.dts: ldoc6=1800mV, ldoc7=2856mV, ldoa16=3024mV */
        const int rcL6 = j716f_qcom_vrm_enable("ldoc6", 1800u);
        const int rcL7 = j716f_qcom_vrm_enable("ldoc7", 2856u);
        const int rcL16 = j716f_qcom_vrm_enable("ldoa16", 3024u);
        g.railL10Rc = rcL10;
        g.railL8Rc = rcL8;
        g.railL11Rc = rcL11;
        g.railL9Rc = rcL9;
        g.railL17Rc = rcL17;
        g.railL15Rc = rcL15;
        g.railL6Rc = rcL6;
        g.railL7Rc = rcL7;
        g.railL16Rc = rcL16;
        IOLog("[J716F slpi] sensor rails: ldoc10=%d ldoc8=%d ldoc11=%d ldoc9=%d ldoa17=%d ldoa15=%d ldoc6=%d ldoc7=%d ldoa16=%d\n",
              rcL10, rcL8, rcL11, rcL9, rcL17, rcL15, rcL6, rcL7, rcL16);
        IOSleep(10);
    }
    g.stage = kStRailsVoted;

    static QcomMdtImage mdt = {};
    rc = qcom_mdt_parse(&mdt, gSlpiSplit.size, slpiJoinedRead, nullptr);
    if (rc != QcomMdtOk) { g.lastErr = rc; g.stage = -kStPilLoaded; return rc; }

    const uint64_t metaBytes = qcom_mdt_metadata_size(&mdt);
    const uint64_t metaAligned = (metaBytes + 4095ULL) & ~4095ULL;
    const uint64_t span = qcom_mdt_span(&mdt);
    if (metaBytes == 0u || metaAligned > 65536ULL || span == 0u || span > J716F_SLPI_PIL_SIZE) {
        g.lastErr = -71; g.stage = -kStPilLoaded; return -71;
    }

    IOBufferMemoryDescriptor *metaBuf = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        metaAligned, 0xFFFFFFF000ULL);
    if (!metaBuf || metaBuf->prepare() != kIOReturnSuccess) {
        if (metaBuf) metaBuf->release();
        g.lastErr = -12; g.stage = -kStPilLoaded; return -12;
    }
    addr64_t segLen = 0;
    const uint64_t metaPa = metaBuf->getPhysicalSegment(0, &segLen);
    uint8_t *metaVa = static_cast<uint8_t *>(metaBuf->getBytesNoCopy());
    memset(metaVa, 0, metaAligned);
    rc = qcom_mdt_metadata(&mdt, slpiJoinedRead, nullptr, metaVa, metaAligned);
    if (rc != QcomMdtOk) {
        metaBuf->release();
        g.lastErr = rc; g.stage = -kStPilLoaded; return rc;
    }
    cacheRange(metaVa, metaAligned, 1);

    ScmRes sr = callPasScm(QCOM_SCM_PAS_INIT_IMAGE,
                           qcom_scm_args(2u, QCOM_SCM_VAL, QCOM_SCM_RW, 0u),
                           J716F_SLPI_PAS_ID, metaPa, 0u);
    if (sr.x0 != 0 || sr.x1 != 0) {
        metaBuf->release();
        g.lastErr = static_cast<int32_t>(sr.x0 ? sr.x0 : -1);
        g.stage = -kStPilLoaded;
        return g.lastErr;
    }

    sr = callPasScm(QCOM_SCM_PAS_MEM_SETUP,
                    qcom_scm_args(3u, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL),
                    J716F_SLPI_PAS_ID, J716F_SLPI_PIL_PHYS, span);
    if (sr.x0 != 0 || sr.x1 != 0) {
        metaBuf->release();
        g.lastErr = static_cast<int32_t>(sr.x0 ? sr.x0 : -2);
        g.stage = -kStPilLoaded;
        return g.lastErr;
    }

    Window pilW = {};
    if (!mapWindow(pilW, J716F_SLPI_PIL_PHYS, J716F_SLPI_PIL_SIZE, kIOMapWriteCombineCache)) {
        metaBuf->release();
        g.lastErr = -12; g.stage = -kStPilLoaded; return -12;
    }
    static uint8_t chunk[65536];
    for (unsigned i = 0; i < mdt.count; ++i) {
        const QcomMdtSegment *seg = &mdt.segment[i];
        if (!seg->load) continue;
        uint64_t off = 0u;
        rc = qcom_mdt_place(&mdt, i, J716F_SLPI_PIL_PHYS, J716F_SLPI_PIL_SIZE, &off);
        if (rc != QcomMdtOk) {
            unmapWindow(pilW); metaBuf->release();
            g.lastErr = rc; g.stage = -kStPilLoaded; return rc;
        }
        uint64_t done = 0u;
        while (done < seg->file_size) {
            const size_t take = (seg->file_size - done > sizeof(chunk))
                                    ? sizeof(chunk)
                                    : static_cast<size_t>(seg->file_size - done);
            rc = slpiJoinedRead(nullptr, seg->file_offset + done, chunk, take);
            if (rc != 0) {
                unmapWindow(pilW); metaBuf->release();
                g.lastErr = rc; g.stage = -kStPilLoaded; return rc;
            }
            memcpy(const_cast<uint8_t *>(pilW.va + off + done), chunk, take);
            done += take;
        }
        if (seg->memory_size > seg->file_size) {
            memset(const_cast<uint8_t *>(pilW.va + off + seg->file_size), 0,
                   static_cast<size_t>(seg->memory_size - seg->file_size));
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    unmapWindow(pilW);
    g.stage = kStPilLoaded;

    IOLog("[J716F slpi] PIL loaded span=0x%llx, calling PAS_AUTH_AND_RESET(12)\n",
          static_cast<unsigned long long>(span));
    const uint32_t tStart = nowMs();
    sr = callPasScm(QCOM_SCM_PAS_AUTH_AND_RESET,
                    qcom_scm_args(1u, QCOM_SCM_VAL, 0u, 0u),
                    J716F_SLPI_PAS_ID, 0u, 0u);
    metaBuf->release();
    IOLog("[J716F slpi] PAS_AUTH_AND_RESET(12) -> x0=%lld x1=0x%llx\n",
          static_cast<long long>(sr.x0), static_cast<unsigned long long>(sr.x1));
    if (sr.x0 != 0 || sr.x1 != 0) {
        g.lastErr = static_cast<int32_t>(sr.x0 ? sr.x0 : -3);
        g.stage = -kStPasStarted;
        return g.lastErr;
    }
    g.stage = kStPasStarted;

    bool slpiReady = false;
    while (nowMs() - tStart < 5000u) {
        if (&j716f_qcom_ipcc_drain) j716f_qcom_ipcc_drain();
        serviceSmp2p();
        if (g.smp2pSlaveBits >= 0) {
            const uint32_t v = static_cast<uint32_t>(g.smp2pSlaveBits);
            if (v & J716F_SMP2P_BIT_FATAL) {
                readCrashReason();
                g.lastErr = -5; g.stage = -kStSlpiUp; return -5;
            }
            if (v & J716F_SMP2P_BIT_READY) {
                slpiReady = true;
                g.bootMs = nowMs() - tStart;
                if (v & J716F_SMP2P_BIT_HANDOVER) break;
            }
        }
        IOSleep(5);
    }
    if (!slpiReady) {
        readCrashReason();
        g.lastErr = -110; g.stage = -kStSlpiUp; return -110;
    }
    if (&j716f_qcom_vote_proxy_rails) {
        (void)j716f_qcom_vote_proxy_rails(0);
    }
    g.stage = kStSlpiUp;

    rc = allocSmemItem(J716F_SMEM_ITEM_SLPI_GLINK_DESC, 32u);
    if (rc == 0) rc = allocSmemItem(J716F_SMEM_ITEM_SLPI_GLINK_TX, J716F_SLPI_GLINK_FIFO_BYTES);
    if (rc != 0) { g.lastErr = rc; g.stage = -kStGlinkUp; return rc; }

    uint32_t txSize = 0u;
    volatile uint8_t *desc = findSmemItem(J716F_SMEM_ITEM_SLPI_GLINK_DESC, nullptr);
    volatile uint8_t *txFifo = findSmemItem(J716F_SMEM_ITEM_SLPI_GLINK_TX, &txSize);
    if (!desc || !txFifo || txSize < 256u) { g.lastErr = -2; g.stage = -kStGlinkUp; return -2; }

    j716f_qrtr_init(&g.qrtr, J716F_QRTR_NODE_LOCAL);
    memset(&gPendingReply, 0, sizeof(gPendingReply));

    volatile uint32_t *d = reinterpret_cast<volatile uint32_t *>(desc);
    const QcomGlinkFifo tx = {&d[1], &d[0], txFifo, txSize};
    const QcomGlinkFifo rx = {&d[3], &d[2], nullptr, 0u};
    qcom_glink_init(&g.glink, tx, rx, glinkKickCb, nullptr);

    const QcomGlinkClient client = {glinkStateCb, glinkReceiveCb};
    g.ipcrtrCh = qcom_glink_channel(&g.glink, J716F_SLPI_QRTR_CHANNEL, 4096u, 8u,
                                    gIpcrtrStorage, &client, nullptr, 1);
    g.frpcCh = qcom_glink_channel(&g.glink, J716F_SLPI_FASTRPC_CHANNEL, 256u, 8u,
                                  gFrpcStorage, &client, nullptr, 1);
    if (!g.ipcrtrCh || !g.frpcCh) { g.lastErr = -12; g.stage = -kStGlinkUp; return -12; }
    g.stage = kStGlinkUp;

    const uint32_t tOpen = nowMs();
    while (nowMs() - tOpen < 4000u && !g.ipcrtrOpen) {
        if (&j716f_qcom_ipcc_drain) j716f_qcom_ipcc_drain();
        serviceSmp2p();
        serviceGlink();
        IOSleep(2);
    }
    if (!g.ipcrtrOpen) {
        g.lastErr = -110; g.stage = -kStQrtrOpen; return -110;
    }

    if (!g.pollThreadStarted) {
        g.glinkRunning = true;
        thread_t th = nullptr;
        if (kernel_thread_start(slpiBackgroundLoop, nullptr, &th) == KERN_SUCCESS) {
            thread_deallocate(th);
            g.pollThreadStarted = true;
        }
    }

    /* Launch FastRPC Reverse Listener thread so SLPI sns_registry can load configs */
    if (!g.frpcThreadStarted) {
        thread_t th = nullptr;
        if (kernel_thread_start(slpiListenerThread, nullptr, &th) == KERN_SUCCESS) {
            thread_deallocate(th);
            g.frpcThreadStarted = true;
        }
    }

    /* Send QRTR HELLO and allow SLPI to advertise services + read registry */
    uint8_t hbuf[64];
    const uint32_t hlen = j716f_qrtr_build_hello(hbuf, sizeof(hbuf), g.qrtr.local_node);
    if (hlen > 0u && sendQrtrRetry(hbuf, hlen, 1000u) == QcomGlinkOk) {
        g.qrtr.hello_tx = 1u;
    }
    IOSleep(2000);
    g.lastErr = 0;
    return 0;
}

int querySuidsLocked() {
    if (!g.ipcrtrOpen) return -19;
    const J716fQrtrService *sns = j716f_qrtr_find_server(&g.qrtr, J716F_QMI_SVC_SNS_CLIENT);
    if (!sns) return -2;

    uint8_t pb[128], qmi[160], pkt[256];
    const unsigned kSnsCount = sizeof(g.sensors) / sizeof(g.sensors[0]);
    for (unsigned i = 0; i < kSnsCount; ++i) {
        const uint32_t pblen = j716f_sns_build_suid_lookup_pb(pb, sizeof(pb), g.sensors[i].name);
        if (!pblen) continue;
        const uint32_t qlen = j716f_qmi_sns_build_req(qmi, sizeof(qmi), g.qmiTxnSeq++, pb,
                                                      static_cast<uint16_t>(pblen));
        if (!qlen) continue;
        const uint32_t plen = j716f_qrtr_build_data(pkt, sizeof(pkt),
                                                    g.qrtr.local_node, J716F_QRTR_PORT_CLIENT_BASE,
                                                    sns->node, sns->port, 0u, qmi, qlen);
        if (plen > 0u) {
            (void)sendQrtrRetry(pkt, plen, 500u);
            IOSleep(40);
        }
    }
    /* Also query empty data_type "" to list all registered SLPI sensor types in IOLog. */
    {
        const uint32_t pblen = j716f_sns_build_suid_lookup_pb(pb, sizeof(pb), "");
        if (pblen > 0u) {
            const uint32_t qlen = j716f_qmi_sns_build_req(qmi, sizeof(qmi), g.qmiTxnSeq++, pb,
                                                          static_cast<uint16_t>(pblen));
            if (qlen > 0u) {
                const uint32_t plen = j716f_qrtr_build_data(pkt, sizeof(pkt),
                                                            g.qrtr.local_node, J716F_QRTR_PORT_CLIENT_BASE,
                                                            sns->node, sns->port, 0u, qmi, qlen);
                if (plen > 0u) {
                    (void)sendQrtrRetry(pkt, plen, 500u);
                    IOSleep(40);
                }
            }
        }
    }
    IOSleep(600);
    return 0;
}

int startStreamLocked() {
    if (!g.ipcrtrOpen) return -19;
    const J716fQrtrService *sns = j716f_qrtr_find_server(&g.qrtr, J716F_QMI_SVC_SNS_CLIENT);
    if (!sns) return -2;

    uint8_t pb[128], qmi[160], pkt[256];
    int sent = 0;
    if (g.sensors[0].found) {
        const uint32_t pblen = j716f_sns_build_stream_cfg_pb(pb, sizeof(pb), g.sensors[0].suid, 20u);
        const uint32_t qlen = j716f_qmi_sns_build_req(qmi, sizeof(qmi), g.qmiTxnSeq++, pb,
                                                      static_cast<uint16_t>(pblen));
        const uint32_t plen = j716f_qrtr_build_data(pkt, sizeof(pkt),
                                                    g.qrtr.local_node, J716F_QRTR_PORT_CLIENT_BASE + 1u,
                                                    sns->node, sns->port, 0u, qmi, qlen);
        if (plen > 0u && sendQrtrRetry(pkt, plen, 500u) == QcomGlinkOk) ++sent;
    }
    if (g.sensors[1].found) {
        const uint32_t pblen = j716f_sns_build_stream_cfg_pb(pb, sizeof(pb), g.sensors[1].suid, 20u);
        const uint32_t qlen = j716f_qmi_sns_build_req(qmi, sizeof(qmi), g.qmiTxnSeq++, pb,
                                                      static_cast<uint16_t>(pblen));
        const uint32_t plen = j716f_qrtr_build_data(pkt, sizeof(pkt),
                                                    g.qrtr.local_node, J716F_QRTR_PORT_CLIENT_BASE + 4u,
                                                    sns->node, sns->port, 0u, qmi, qlen);
        if (plen > 0u && sendQrtrRetry(pkt, plen, 500u) == QcomGlinkOk) ++sent;
    }
    if (g.sensors[2].found) {
        const uint32_t pblen = j716f_sns_build_onchange_cfg_pb(pb, sizeof(pb), g.sensors[2].suid);
        const uint32_t qlen = j716f_qmi_sns_build_req(qmi, sizeof(qmi), g.qmiTxnSeq++, pb,
                                                      static_cast<uint16_t>(pblen));
        const uint32_t plen = j716f_qrtr_build_data(pkt, sizeof(pkt),
                                                    g.qrtr.local_node, J716F_QRTR_PORT_CLIENT_BASE + 2u,
                                                    sns->node, sns->port, 0u, qmi, qlen);
        if (plen > 0u && sendQrtrRetry(pkt, plen, 500u) == QcomGlinkOk) ++sent;
    }
    if (g.sensors[3].found) {
        const uint32_t pblen = j716f_sns_build_onchange_cfg_pb(pb, sizeof(pb), g.sensors[3].suid);
        const uint32_t qlen = j716f_qmi_sns_build_req(qmi, sizeof(qmi), g.qmiTxnSeq++, pb,
                                                      static_cast<uint16_t>(pblen));
        const uint32_t plen = j716f_qrtr_build_data(pkt, sizeof(pkt),
                                                    g.qrtr.local_node, J716F_QRTR_PORT_CLIENT_BASE + 3u,
                                                    sns->node, sns->port, 0u, qmi, qlen);
        if (plen > 0u && sendQrtrRetry(pkt, plen, 500u) == QcomGlinkOk) ++sent;
    }
    if (g.sensors[5].found) {
        const uint32_t pblen = j716f_sns_build_onchange_cfg_pb(pb, sizeof(pb), g.sensors[5].suid);
        const uint32_t qlen = j716f_qmi_sns_build_req(qmi, sizeof(qmi), g.qmiTxnSeq++, pb,
                                                      static_cast<uint16_t>(pblen));
        const uint32_t plen = j716f_qrtr_build_data(pkt, sizeof(pkt),
                                                    g.qrtr.local_node, J716F_QRTR_PORT_CLIENT_BASE + 5u,
                                                    sns->node, sns->port, 0u, qmi, qlen);
        if (plen > 0u && sendQrtrRetry(pkt, plen, 500u) == QcomGlinkOk) ++sent;
    }
    IOSleep(600);
    return sent > 0 ? 0 : -2;
}

void ensureLocks() {
    if (!g.opLock) g.opLock = IOLockAlloc();
    if (!g.glinkLock) g.glinkLock = IOLockAlloc();
}

enum SlpiAsyncCmd : uint32_t {
    kCmdNone   = 0u,
    kCmdSurvey = 1u,
    kCmdBoot   = 2u,
    kCmdSuid   = 3u,
    kCmdStream = 4u,
    kCmdAuto   = 5u,
};

int runAutoBringupLocked() {
    int rc = bootSlpiLocked();
    if (rc != 0) return rc;

    /* Wait for FastRPC sns_registry JSON parse burst to settle (up to 25 s; full init ~3443 calls) */
    const uint32_t t0 = nowMs();
    uint32_t lastCalls = g.frpcCalls;
    uint32_t quietSince = t0;
    while (nowMs() - t0 < 25000u) {
        IOSleep(250);
        const uint32_t cur = g.frpcCalls;
        if (cur != lastCalls) {
            lastCalls = cur;
            quietSince = nowMs();
        } else if (cur >= 3000u && (nowMs() - quietSince >= 1500u)) {
            break;
        } else if (cur >= 500u && (nowMs() - quietSince >= 4000u)) {
            break;
        }
    }

    /* Retry SUID discovery up to 12 times (1.5 s apart) until accel SUID resolves */
    for (unsigned attempt = 0; attempt < 12u; ++attempt) {
        rc = querySuidsLocked();
        if (rc == 0 && g.sensors[0].found) break;
        IOSleep(1500);
    }
    if (!g.sensors[0].found) return -2;
    return startStreamLocked();
}

volatile uint32_t gAsyncBusy = 0u;
volatile uint32_t gAsyncLastCmd = 0u;
volatile int32_t  gAsyncLastRc = 0;

void slpiAsyncWorker(void *arg, wait_result_t) {
    const uint32_t cmd = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg));
    IOLockLock(g.opLock);
    int rc = 0;
    if (cmd == kCmdSurvey) {
        runSurveyLocked();
        rc = g.lastErr;
    } else if (cmd == kCmdBoot) {
        rc = bootSlpiLocked();
    } else if (cmd == kCmdSuid) {
        rc = querySuidsLocked();
    } else if (cmd == kCmdStream) {
        rc = startStreamLocked();
    } else if (cmd == kCmdAuto) {
        rc = runAutoBringupLocked();
    }
    IOLockUnlock(g.opLock);
    gAsyncLastRc = rc;
    __atomic_store_n(&gAsyncBusy, 0u, __ATOMIC_RELEASE);
    IOLog("[J716F slpi] async cmd=%u done rc=%d stg=%d err=%d\n", cmd, rc, g.stage, g.lastErr);
}

int dispatchAsync(uint32_t cmd) {
    ensureLocks();
    if (__atomic_exchange_n(&gAsyncBusy, cmd, __ATOMIC_ACQ_REL) != 0u) {
        return -16;
    }
    gAsyncLastCmd = cmd;
    thread_t th = nullptr;
    if (kernel_thread_start(slpiAsyncWorker, reinterpret_cast<void *>(static_cast<uintptr_t>(cmd)), &th) != KERN_SUCCESS) {
        __atomic_store_n(&gAsyncBusy, 0u, __ATOMIC_RELEASE);
        return -12;
    }
    thread_deallocate(th);
    return 0;
}

void sensorBootThread(void *arg, wait_result_t) {
    const uint32_t mode = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg));
    IOSleep(3000);
    IOLockLock(g.opLock);
    if (mode >= 2u) {
        (void)runAutoBringupLocked();
    } else if (mode == 1u) {
        runSurveyLocked();
    }
    IOLockUnlock(g.opLock);
}

} // namespace

extern "C" {

void native_sensor_set_sink(void (*fn)(void *, int32_t, int32_t, int32_t, uint32_t), void *ctx) {
    __atomic_store_n(&gHidSinkCtx, ctx, __ATOMIC_RELEASE);
    __atomic_store_n(&gHidSinkFn, fn, __ATOMIC_RELEASE);
}

void native_gyro_set_sink(void (*fn)(void *, int32_t, int32_t, int32_t), void *ctx) {
    __atomic_store_n(&gGyroSinkCtx, ctx, __ATOMIC_RELEASE);
    __atomic_store_n(&gGyroSinkFn, fn, __ATOMIC_RELEASE);
}

void native_orient_set_sink(void (*fn)(void *, uint32_t), void *ctx) {
    __atomic_store_n(&gOrientSinkCtx, ctx, __ATOMIC_RELEASE);
    __atomic_store_n(&gOrientSinkFn, fn, __ATOMIC_RELEASE);
}

int j716f_slpi_force_orient(uint32_t idx) {
    if (idx > 6u) return -22;
    __atomic_store_n(&gOrientOverride, idx, __ATOMIC_RELEASE);
    SensorHidSinkFn fn = __atomic_load_n(&gHidSinkFn, __ATOMIC_ACQUIRE);
    void *ctx = __atomic_load_n(&gHidSinkCtx, __ATOMIC_ACQUIRE);
    OrientHidSinkFn ofn = __atomic_load_n(&gOrientSinkFn, __ATOMIC_ACQUIRE);
    void *octx = __atomic_load_n(&gOrientSinkCtx, __ATOMIC_ACQUIRE);
    if (!fn && !ofn) return -19;
    const uint32_t emit = (idx == 0u && gOrientFilterInited && gOrientFilter.current <= 6u)
                              ? gOrientFilter.current
                              : idx;
    g.orientVal = static_cast<int32_t>(emit);
    if (ofn) ofn(octx, 0x100u | emit);
    if (fn) fn(ctx, 0x7FFFFFFF, 0, 0, 0x100u | emit);
    return 0;
}

int j716f_slpi_auto_now(void)    { return dispatchAsync(kCmdAuto); }

void j716f_slpi_on_ipcc(uint32_t ipcc_id) {
    if (ipcc_id == qcom_ipcc_id(QCOM_IPCC_CLIENT_SLPI, QCOM_IPCC_SIGNAL_SMP2P)) {
        __atomic_fetch_or(&g.pendingEv, 1u, __ATOMIC_RELEASE);
        ++g.ipccIrqs;
    } else if (ipcc_id == qcom_ipcc_id(QCOM_IPCC_CLIENT_SLPI, QCOM_IPCC_SIGNAL_GLINK_QMP)) {
        __atomic_fetch_or(&g.pendingEv, 2u, __ATOMIC_RELEASE);
        ++g.ipccIrqs;
    }
}

void j716f_slpi_probe(void) {
    ensureLocks();
    (void)preallocSlpiDma();
    uint32_t mode = 2u;
    (void)PE_parse_boot_argn("j716f-sensors", &mode, sizeof(mode));
    if (mode == 0u) return;
    gSensorBootMode = mode;
    thread_t th = nullptr;
    if (kernel_thread_start(sensorBootThread, reinterpret_cast<void *>(static_cast<uintptr_t>(mode)), &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}

int j716f_slpi_survey_now(void)  { return dispatchAsync(kCmdSurvey); }
int j716f_slpi_boot_now(void)    { return dispatchAsync(kCmdBoot); }
int j716f_slpi_suid_now(void)    { return dispatchAsync(kCmdSuid); }
int j716f_slpi_stream_now(void)  { return dispatchAsync(kCmdStream); }

void j716f_slpi_snapshot(char *out, size_t cap) {
    if (!out || cap < 64u) return;
    int pos = snprintf(
        out, cap,
        "[usb] SLPI: stg=%d err=%d busy=%u(cmd=%u,rc=%d) smem=0x%x smp2p=%d see=%d ipcc_irq=%u boot=%ums fw=(m=%u pcs=%u %uKiB) fs=(p=%u,v=%u)\r\n"
        "[usb] SLPI_FRPC: open=%u stg=%d err=%d smmu=(%d/%d) calls=%u open_ok=%u fail=%u last='%s'\r\n"
        "[usb] SLPI_QRTR: open=%u rx=%u tx=%u hello=(%u,%u) node=%u pkt=(rx=%u,ctrl=%u,data=%u,rtx=%u,bad=%u) srv=%u lkp=%u\r\n",
        g.stage, g.lastErr,
        __atomic_load_n(&gAsyncBusy, __ATOMIC_ACQUIRE), gAsyncLastCmd, gAsyncLastRc,
        g.smemBits, g.smp2pSlaveBits, g.smp2pSleepSeeBits,
        g.ipccIrqs, g.bootMs,
        g.modemMounted ? 1u : 0u, g.slpiSplitCount, g.slpiJoinedKiB,
        g.persistMounted ? 1u : 0u, g.vendorMounted ? 1u : 0u,
        g.frpcOpen ? 1u : 0u, g.frpcStage, g.frpcLastErr, g.smmuSlot, g.smmuBank,
        g.frpcCalls, g.frpcOpensOk, g.frpcOpensFail, g.frpcLastPath,
        g.ipcrtrOpen ? 1u : 0u, g.glinkRx, g.glinkTx,
        g.qrtr.hello_tx, g.qrtr.hello_rx, g.qrtr.remote_node,
        g.qrtr.rx_packets, g.qrtr.rx_ctrl, g.qrtr.rx_data, g.qrtr.resume_tx_sent, g.qrtr.rx_bad,
        g.qrtr.server_count, g.qrtr.lookup_count);
    if (pos < 0 || static_cast<size_t>(pos) >= cap) return;

    if (g.qrtr.server_count > 0u && static_cast<size_t>(pos) + 80u < cap) {
        pos += snprintf(out + pos, cap - static_cast<size_t>(pos), "[usb] SLPI_SRV:");
        for (uint32_t i = 0; i < J716F_QRTR_MAX_SERVERS && static_cast<size_t>(pos) + 40u < cap; ++i) {
            if (!g.qrtr.servers[i].valid) continue;
            pos += snprintf(out + pos, cap - static_cast<size_t>(pos),
                            " %u(0x%x@%u:%u)",
                            g.qrtr.servers[i].service, g.qrtr.servers[i].instance,
                            g.qrtr.servers[i].node, g.qrtr.servers[i].port);
        }
        pos += snprintf(out + pos, cap - static_cast<size_t>(pos), "\r\n");
    }

    if ((g.qmiRespRx || g.qmiIndRx || g.accelSamples || g.gyroSamples || g.alsSamples) && static_cast<size_t>(pos) + 280u < cap) {
        static IOMemoryMap *sHall1Map = nullptr, *sHall2Map = nullptr;
        static volatile uint32_t *sHall1Io = nullptr, *sHall2Io = nullptr;
        if (!sHall1Io) {
            IODeviceMemory *m1 = IODeviceMemory::withRange(0x0f971000ULL, 0x1000ULL);
            sHall1Map = m1 ? m1->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
            if (m1) m1->release();
            if (sHall1Map) sHall1Io = reinterpret_cast<volatile uint32_t *>(sHall1Map->getVirtualAddress() + 4u);
        }
        if (!sHall2Io) {
            IODeviceMemory *m2 = IODeviceMemory::withRange(0x0f581000ULL, 0x1000ULL);
            sHall2Map = m2 ? m2->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
            if (m2) m2->release();
            if (sHall2Map) sHall2Io = reinterpret_cast<volatile uint32_t *>(sHall2Map->getVirtualAddress() + 4u);
        }
        const int h1 = sHall1Io ? static_cast<int>(*sHall1Io & 1u) : -1;
        const int h2 = sHall2Io ? static_cast<int>(*sHall2Io & 1u) : -1;
        pos += snprintf(
            out + pos, cap - static_cast<size_t>(pos),
            "[usb] SLPI_SNS: resp=%u ind=%u qmi=(%u,%u) accel=%u(%d,%d,%d m/s2*1e3 st=%u) gyro=%u(%d,%d,%d mrad/s) als=%u(%d mlux st=%u) orient=%u(%d ovr=%u) hall=%u(%d) hgpio=(%d,%d)\r\n",
            g.qmiRespRx, g.qmiIndRx, g.lastQmiRes, g.lastQmiErr,
            g.accelSamples, g.accelMilli[0], g.accelMilli[1], g.accelMilli[2], g.accelStatus,
            g.gyroSamples, g.gyroMilli[0], g.gyroMilli[1], g.gyroMilli[2],
            g.alsSamples, g.alsMilliLux, g.alsStatus,
            g.orientSamples, g.orientVal, __atomic_load_n(&gOrientOverride, __ATOMIC_ACQUIRE),
            g.hallSamples, g.hallVal, h1, h2);
    }

    bool anySuid = false;
    for (unsigned i = 0; i < sizeof(g.sensors) / sizeof(g.sensors[0]); ++i) if (g.sensors[i].found) anySuid = true;
    if (anySuid && static_cast<size_t>(pos) + 80u < cap) {
        pos += snprintf(out + pos, cap - static_cast<size_t>(pos), "[usb] SLPI_SUID:");
        for (unsigned i = 0; i < sizeof(g.sensors) / sizeof(g.sensors[0]) && static_cast<size_t>(pos) + 32u < cap; ++i) {
            if (!g.sensors[i].found) continue;
            pos += snprintf(out + pos, cap - static_cast<size_t>(pos), " %s(%u)",
                            g.sensors[i].name, g.sensors[i].count);
        }
        pos += snprintf(out + pos, cap - static_cast<size_t>(pos), "\r\n");
    }

    if (static_cast<size_t>(pos) + 180u < cap) {
        const uint32_t hDrv = &native_sensor_hid_reports ? native_sensor_hid_reports[0] : 0u;
        const uint32_t hAcc = &native_sensor_hid_reports ? native_sensor_hid_reports[1] : 0u;
        const uint32_t hErr = &native_sensor_hid_reports ? native_sensor_hid_reports[3] : 0u;
        const uint32_t gDrv = &native_gyro_hid_reports ? native_gyro_hid_reports[0] : 0u;
        const uint32_t gCnt = &native_gyro_hid_reports ? native_gyro_hid_reports[1] : 0u;
        const uint32_t oDrv = &native_orient_hid_reports ? native_orient_hid_reports[0] : 0u;
        const uint32_t oCnt = &native_orient_hid_reports ? native_orient_hid_reports[1] : 0u;
        const uint32_t dOp  = &j716f_hid_sensor_diag ? j716f_hid_sensor_diag[0] : 0u;
        const uint32_t dRi  = &j716f_hid_sensor_diag ? j716f_hid_sensor_diag[1] : 0u;
        const uint32_t dEnq = &j716f_hid_sensor_diag ? j716f_hid_sensor_diag[2] : 0u;
        const uint32_t dPup = &j716f_hid_sensor_diag ? j716f_hid_sensor_diag[3] : 0u;
        const uint32_t dPu  = &j716f_hid_sensor_diag ? j716f_hid_sensor_diag[4] : 0u;
        pos += snprintf(out + pos, cap - static_cast<size_t>(pos),
                        "[usb] SLPI_HID: sink=(%u,%u,%u) drv=(%u,%u,%u) accel=%u gyro=%u orient=%u cur=%d err=0x%x open=%u ri=%u enq=%u up=0x%x/%u\r\n",
                        __atomic_load_n(&gHidSinkFn, __ATOMIC_ACQUIRE) ? 1u : 0u,
                        __atomic_load_n(&gGyroSinkFn, __ATOMIC_ACQUIRE) ? 1u : 0u,
                        __atomic_load_n(&gOrientSinkFn, __ATOMIC_ACQUIRE) ? 1u : 0u,
                        hDrv, gDrv, oDrv, hAcc, gCnt, oCnt, g.orientVal, hErr, dOp, dRi, dEnq, dPup, dPu);
    }

    if (static_cast<size_t>(pos) + 64u < cap) {
        uint32_t ramFiles = 0u, ramBytes = 0u;
        for (unsigned i = 0; i < kRamFilesMax; ++i) {
            if (gRamFiles[i].used) { ++ramFiles; ramBytes += gRamFiles[i].size; }
        }
        pos += snprintf(out + pos, cap - static_cast<size_t>(pos),
                        "[usb] SLPI_VFS: embOpen=%u embRead=%u pOpen=%u ramWrites=%u ramWriteBytes=%u ramFiles=%u ramBytes=%u ren=%u rm=%u trunc=%u\r\n",
                        g.frpcEmbOpens, g.frpcEmbReadBytes, g.frpcPersistOpens, g.frpcRamWrites, g.frpcRamWriteBytes, ramFiles, ramBytes,
                        g.frpcVfsRenames, g.frpcVfsRemoves, g.frpcRamTruncs);
        if (static_cast<size_t>(pos) + 96u < cap) {
            pos += snprintf(out + pos, cap - static_cast<size_t>(pos), "[usb] SLPI_RAM:");
            for (unsigned i = 0; i < kRamFilesMax && static_cast<size_t>(pos) + 96u < cap; ++i) {
                if (!gRamFiles[i].used) continue;
                pos += snprintf(out + pos, cap - static_cast<size_t>(pos), " %s=%u", gRamFiles[i].path, gRamFiles[i].size);
            }
            pos += snprintf(out + pos, cap - static_cast<size_t>(pos), "\r\n");
        }
        if (static_cast<size_t>(pos) + 160u < cap) {
            pos += snprintf(out + pos, cap - static_cast<size_t>(pos),
                            "[usb] SLPI_RAILS: l10=%d l8=%d l11=%d l9=%d l17=%d l15=%d l6=%d l7=%d l16=%d smem130=(%u,%u,%d)\r\n",
                            g.railL10Rc, g.railL8Rc, g.railL11Rc, g.railL9Rc, g.railL17Rc, g.railL15Rc,
                            g.railL6Rc, g.railL7Rc, g.railL16Rc,
                            g.smem130Mode, g.smem130Size, g.smem130Rc);
        }
        if (static_cast<size_t>(pos) + 96u < cap) {
            pos += snprintf(out + pos, cap - static_cast<size_t>(pos), "[usb] SLPI_METH:");
            for (unsigned i = 0; i < 40u && static_cast<size_t>(pos) + 48u < cap; ++i) {
                if (g.frpcMethodCnt[i]) {
                    pos += snprintf(out + pos, cap - static_cast<size_t>(pos), " m%u=%u", i, g.frpcMethodCnt[i]);
                }
            }
            pos += snprintf(out + pos, cap - static_cast<size_t>(pos),
                            " un=%u(m=%u,sc=0x%x)\r\n", g.frpcUnhandledCnt, g.frpcLastUnhandledM, g.frpcLastUnhandledSc);
        }
        if (static_cast<size_t>(pos) + 96u < cap) {
            pos += snprintf(out + pos, cap - static_cast<size_t>(pos), "[usb] SLPI_TR:");
            const uint32_t total = g.frpcTraceHead;
            const uint32_t n = total < 8u ? total : 8u;
            for (uint32_t i = 0; i < n && static_cast<size_t>(pos) + 64u < cap; ++i) {
                const SlpiState::FrpcTrace &t = g.frpcTrace[(total - n + i) & 15u];
                pos += snprintf(out + pos, cap - static_cast<size_t>(pos), " m%u:%u(%s)", t.m, t.rc, t.info);
            }
            pos += snprintf(out + pos, cap - static_cast<size_t>(pos), "\r\n");
        }
    }

    if (g.crashText[0] && static_cast<size_t>(pos) + 96u < cap) {
        snprintf(out + pos, cap - static_cast<size_t>(pos), "[usb] SLPI_CRASH: %s\r\n", g.crashText);
    }
}

} // extern "C"
