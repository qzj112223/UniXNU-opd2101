// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2101 (SM8250-AC Venus Iris2 / HFI v6) full V4L2 stateful decoder bridge for
// AppleVideoToolboxParavirtualizationDriver (VtParavirt.cpp + VtHost.cpp).
#include "IrisMedia.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <string.h>
#include <sys/errno.h>

extern "C" {
bool opd2101_venus_hfi_ready(void);
int opd2101_venus_msg_rxreq(int mode);
IOLock *opd2101_venus_lock(void);
int opd2101_venus_send_cmd(const void *pkt, uint32_t bytes);
void opd2101_venus_set_msg_cb(void (*cb)(const uint8_t *pkt, uint32_t bytes));
int opd2101_venus_mmu_map(IOMemoryDescriptor *mem, uint64_t offset, uint64_t length,
                          uint32_t *outIova, uint32_t *outMapBytes);
void opd2101_venus_mmu_unmap(uint32_t iova, uint32_t mapBytes);
void opd2101_venus_clean_cache(const void *p, size_t len);
uint32_t opd2101_venus_smmu_gfie_mask(void);
void opd2101_venus_smmu_gfie_restore(uint32_t origScr0,
                                     uint32_t *outGfsr, uint32_t *outSynr0, uint32_t *outSynr1,
                                     uint32_t *outCbFsr, uint32_t *outCbFar);
int opd2101_venus_vcodec0_power(int mode, char *out, size_t cap);
void opd2101_venus_selftest(void);
volatile uint32_t iris_media_stats[14] = {};
}

namespace {

// Linux V4L2 ioctl / enum constants matching QcomIris/kernel/IrisMedia.cpp
enum : uint32_t {
    IocGFmt = 4, IocSFmt = 5, IocReqbufs = 8, IocQuerybuf = 9, IocQbuf = 15,
    IocStreamon = 18, IocStreamoff = 19, IocGCtrl = 27, IocSCtrl = 28,
    IocEnumFramesizes = 74, IocSubscribeEvent = 90, IocDecoderCmd = 96,
    TypeCaptureMplane = 9, TypeOutputMplane = 10, MemoryUserPtr = 2,
    EventEos = 2, EventSourceChange = 5,
    BufFlagKeyframe = 0x8, BufFlagError = 0x40, BufFlagLast = 0x00100000,
    CidMinBuffersForCapture = 0x00980927,
    CidDisplayDelay = 0x00990b8d, CidDisplayDelayEnable = 0x00990b8e,
    DecCmdStart = 0, DecCmdStop = 1,
    EvtError = 0, EvtDqbuf = 1, EvtEvent = 2,
    FourccH264 = 0x34363248, FourccHevc = 0x43564548, FourccVp9 = 0x30395056,
    FourccNv12 = 0x3231564e, FourccP010 = 0x30313050,
    FrmsizeStepwise = 3,
};

enum : int {
    Enoent = 2, Eio = 5, Enomem = 12, Ebusy = 16, Enodev = 19, Einval = 22, Enotty = 25,
};

// Linux mainline Venus HFI v6 command / message / property constants
enum : uint32_t {
    HFI_CMD_SYS_SESSION_INIT           = 0x10007u,
    HFI_CMD_SYS_SESSION_END            = 0x10008u,
    HFI_CMD_SESSION_SET_PROPERTY       = 0x11001u,
    HFI_CMD_SESSION_SET_BUFFERS        = 0x11002u,
    HFI_CMD_SESSION_LOAD_RESOURCES     = 0x211001u,
    HFI_CMD_SESSION_START              = 0x211002u,
    HFI_CMD_SESSION_STOP               = 0x211003u,
    HFI_CMD_SESSION_EMPTY_BUFFER       = 0x211004u,
    HFI_CMD_SESSION_FILL_BUFFER        = 0x211005u,
    HFI_CMD_SESSION_FLUSH              = 0x211008u,
    HFI_CMD_SESSION_GET_PROPERTY       = 0x211009u,
    HFI_CMD_SESSION_RELEASE_BUFFERS    = 0x21100bu,
    HFI_CMD_SESSION_RELEASE_RESOURCES  = 0x21100cu,
    HFI_CMD_SESSION_CONTINUE           = 0x21100du,

    HFI_MSG_SYS_SESSION_INIT           = 0x20006u,
    HFI_MSG_SYS_SESSION_END            = 0x20007u,
    HFI_MSG_EVENT_NOTIFY               = 0x21001u,
    HFI_MSG_SESSION_LOAD_RESOURCES     = 0x221001u,
    HFI_MSG_SESSION_START              = 0x221002u,
    HFI_MSG_SESSION_STOP               = 0x221003u,
    HFI_MSG_SESSION_FLUSH              = 0x221006u,
    HFI_MSG_SESSION_EMPTY_BUFFER       = 0x221007u,
    HFI_MSG_SESSION_FILL_BUFFER        = 0x221008u,
    HFI_MSG_SESSION_PROPERTY_INFO      = 0x221009u,
    HFI_MSG_SESSION_RELEASE_RESOURCES  = 0x22100au,
    HFI_MSG_SESSION_RELEASE_BUFFERS    = 0x22100cu,

    HFI_CMD_SYS_SESSION_ABORT          = 0x210001u,
    HFI_MSG_SYS_SESSION_ABORT          = 0x220004u,
    HFI_FLUSH_INPUT                    = 0x1000001u,
    HFI_FLUSH_OUTPUT                   = 0x1000002u,
    HFI_FLUSH_OUTPUT2                  = 0x1000003u,

    HFI_SESSION_TYPE_DEC               = 2u,
    HFI_VIDEO_CODEC_H264               = 0x00000002u,
    HFI_VIDEO_CODEC_HEVC               = 0x00002000u,
    HFI_VIDEO_CODEC_VP9                = 0x00004000u,

    HFI_BUFFER_INPUT                   = 0x1u,
    HFI_BUFFER_OUTPUT                  = 0x2u,
    HFI_BUFFER_OUTPUT2                 = 0x3u,
    HFI_BUFFER_INTERNAL_PERSIST        = 0x4u,
    HFI_BUFFER_INTERNAL_PERSIST_1      = 0x5u,
    HFI_BUFFER_INTERNAL_SCRATCH        = 0x6u,
    HFI_BUFFER_INTERNAL_SCRATCH_1      = 0x7u,
    HFI_BUFFER_INTERNAL_SCRATCH_2      = 0x8u,
    HFI_BUFFER_MODE_DYNAMIC            = 0x1000003u,
    HFI_FLUSH_ALL                      = 0x1000004u,
    HFI_COLOR_FORMAT_NV12              = 0x02u,
    HFI_COLOR_FORMAT_NV12_UBWC         = 0x8002u,
    HFI_BUFFERFLAG_EOS                 = 0x00000001u,
    HFI_BUFFERFLAG_STARTTIME           = 0x00000002u,

    HFI_PROPERTY_PARAM_FRAME_SIZE                = 0x1001u,
    HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT = 0x1003u,
    HFI_PROPERTY_PARAM_UNCOMPRESSED_PLANE_ACTUAL_CONSTRAINTS_INFO = 0x201002u,
    HFI_PROPERTY_PARAM_WORK_MODE                 = 0x1015u,
    HFI_PROPERTY_PARAM_WORK_ROUTE                = 0x1017u,
    HFI_PROPERTY_CONFIG_VIDEOCORES_USAGE         = 0x2002u,
    HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL       = 0x201001u,
    HFI_PROPERTY_PARAM_BUFFER_ALLOC_MODE         = 0x201008u,
    HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL        = 0x20100cu,
    HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS      = 0x202001u,
    HFI_PROPERTY_PARAM_VDEC_MULTI_STREAM         = 0x1003001u,
    HFI_PROPERTY_PARAM_VDEC_ENABLE_SUFFICIENT_SEQCHANGE_EVENT = 0x100300bu,

    HFI_EVENT_SYS_ERROR                = 0x1u,
    HFI_EVENT_SESSION_ERROR            = 0x2u,
    HFI_EVENT_SEQ_CHANGED_SUFFICIENT   = 0x1000001u,
    HFI_EVENT_SEQ_CHANGED_INSUFFICIENT = 0x1000002u,
    HFI_EVENT_SESSION_SEQUENCE_CHANGED = 0x1000003u,
};

struct V4l2Buffer {
    uint32_t index, type, bytesused, flags, field, pad0;
    int64_t sec, usec;
    uint8_t timecode[16];
    uint32_t sequence, memory;
    uint64_t m;
    uint32_t length, reserved2, request_fd, pad1;
    struct { uint32_t bytesused, length; uint64_t m; uint32_t data_offset, reserved[11]; } plane;
};
static_assert(sizeof(V4l2Buffer) == 88 + 64, "v4l2_buffer + v4l2_plane");

struct V4l2Format {
    uint32_t type, pad;
    uint32_t width, height, pixelformat, field, colorspace;
    struct { uint32_t sizeimage, bytesperline; uint16_t reserved[6]; } planes[8];
    uint8_t num_planes, flags, ycbcr, quantization, xfer, reserved[7];
    uint8_t rest[200 - 192];
};
static_assert(sizeof(V4l2Format) == 208, "v4l2_format");

constexpr unsigned MaxSessions = 8, MaxInputs = 8, MaxCaptures = 32, RingSize = 256;
constexpr uint32_t MinWidth = 96, MinHeight = 96, MaxWidth = 4096, MaxHeight = 2304;

uint32_t alignUp(uint32_t v, uint32_t a) { return (v + a - 1u) / a * a; }

struct Slot {
    uint32_t iova;
    uint32_t mapBytes;
    IOMemoryDescriptor *memory;
    uint64_t user;
    uint32_t length;
    bool mapped, queued;
};

constexpr unsigned MaxIntBufs = 16;

struct IntBufEntry {
    IOBufferMemoryDescriptor *desc;
    uint32_t iova;
    uint32_t mapBytes;
    uint32_t type;
    uint32_t size;
};

struct BufReqEntry {
    uint32_t type;
    uint32_t size;
    uint32_t countActual;
};

struct Session {
    bool used, opened, failed, codecSet, haveInfo, inputOn, outputOn, draining;
    bool initDone, loadDone, startDone, bufReqDone;
    bool stopDone, relDone, relBufDone, endDone;
    bool flushDone;
    bool abortDone;
    uint32_t initErr, loadErr, startErr;
    uint32_t id;
    uint32_t codec; // HFI_VIDEO_CODEC_*
    uint32_t fourcc;
    uint32_t width, height, outWidth, outHeight, minOutCount;
    uint32_t inSize, outSize, inCount, outCount;
    Slot in[MaxInputs];
    Slot out[MaxCaptures];
    BufReqEntry bufReqs[12];
    uint32_t bufReqCount;
    IntBufEntry intBufs[MaxIntBufs];
    uint32_t intBufCount;
    IntBufEntry dpbBufs[MaxIntBufs];
    uint32_t dpbBufCount;
};

struct Note {
    uint32_t kind, session;
    V4l2Buffer buffer;
    uint32_t event;
};

IOLock *gLock = nullptr;
uint8_t gRawMsgRing[64][96] = {};
uint32_t gRawMsgLen[64] = {};
volatile uint32_t gRawMsgHead = 0;
uint32_t gEvLog[32][4] = {};      // [sid, evId, d1, d2] ring of recent EVENT_NOTIFY
volatile uint32_t gEvLogHead = 0;
Session *gSessions = nullptr;
Note *gRing = nullptr;
uint32_t gHead = 0, gTail = 0, gNextId = 1;
bool gThreadStarted = false, gCbRegistered = false;
void (*gSink)(void *context, const uint8_t *event, uint32_t size) = nullptr;
void *gSinkCtx = nullptr;

IOLock *ensureLock() {
    if (!gLock) gLock = IOLockAlloc();
    return gLock;
}

bool ensureTables() {
    if (gSessions && gRing) return true;
    IOLockUnlock(ensureLock());
    Session *s = static_cast<Session *>(IOMallocZero(sizeof(Session) * MaxSessions));
    Note *r = static_cast<Note *>(IOMallocZero(sizeof(Note) * RingSize));
    IOLockLock(ensureLock());
    if (!gSessions && s) { gSessions = s; s = nullptr; }
    if (!gRing && r) { gRing = r; r = nullptr; }
    const bool ok = (gSessions && gRing);
    IOLockUnlock(ensureLock());
    if (s) IOFree(s, sizeof(Session) * MaxSessions);
    if (r) IOFree(r, sizeof(Note) * RingSize);
    IOLockLock(ensureLock());
    return ok;
}

Session *findSession(uint32_t id) {
    if (!gSessions) return nullptr;
    for (unsigned i = 0; i < MaxSessions; ++i) {
        if (gSessions[i].used && gSessions[i].id == id) return &gSessions[i];
    }
    return nullptr;
}

void pushNote(const Note &n) {
    if (!gRing) return;
    if (gHead - gTail >= RingSize) {
        iris_media_stats[6] = iris_media_stats[6] + 1;
        return;
    }
    gRing[gHead++ % RingSize] = n;
    IOLockWakeup(ensureLock(), &gRing, true);
}

void pushEvent(uint32_t sid, uint32_t kind, uint32_t evt) {
    Note n = {};
    n.kind = kind;
    n.session = sid;
    n.event = evt;
    pushNote(n);
}

void pushDqbuf(uint32_t sid, uint32_t type, uint32_t idx, const Slot &slot,
               uint32_t bytesused, uint32_t flags, uint64_t ts) {
    Note n = {};
    n.kind = EvtDqbuf;
    n.session = sid;
    n.buffer.index = idx;
    n.buffer.type = type;
    n.buffer.flags = flags;
    n.buffer.memory = MemoryUserPtr;
    n.buffer.length = 1;
    n.buffer.sec = static_cast<int64_t>(ts);
    n.buffer.plane.bytesused = bytesused;
    n.buffer.plane.length = slot.length;
    n.buffer.plane.m = slot.user;
    pushNote(n);
}

void unmapSlot(Slot &s) {
    if (s.mapped) {
        opd2101_venus_mmu_unmap(s.iova, s.mapBytes);
        s.iova = 0;
        s.mapBytes = 0;
        s.mapped = false;
    }
    s.memory = nullptr;
    s.queued = false;
}

void unmapQueue(Session *m, bool input) {
    Slot *slots = input ? m->in : m->out;
    const unsigned count = input ? MaxInputs : MaxCaptures;
    for (unsigned i = 0; i < count; ++i) unmapSlot(slots[i]);
}

void eventThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 iris-evt");
    IOLock *l = ensureLock();
    IOLockLock(l);
    for (;;) {
        while (gHead == gTail || !gRing) IOLockSleep(l, &gRing, THREAD_UNINT);
        const Note n = gRing[gTail++ % RingSize];
        auto sink = gSink;
        auto ctx = gSinkCtx;
        IOLockUnlock(l);
        if (sink) {
            uint8_t bytes[8 + sizeof(V4l2Buffer)];
            memcpy(bytes, &n.kind, 4);
            memcpy(bytes + 4, &n.session, 4);
            uint32_t sz = 8;
            if (n.kind == EvtDqbuf) {
                memcpy(bytes + 8, &n.buffer, sizeof(n.buffer));
                sz += sizeof(n.buffer);
            } else if (n.kind == EvtEvent) {
                memcpy(bytes + 8, &n.event, 4);
                sz += 4;
            }
            sink(ctx, bytes, sz);
        }
        IOLockLock(l);
    }
}

void onVenusMsg(const uint8_t *pkt, uint32_t bytes) {
    if (!pkt || bytes < 12u) return;
    {
        const uint32_t ridx = gRawMsgHead % 64u;
        const uint32_t n = (bytes < 96u) ? bytes : 96u;
        bzero(gRawMsgRing[ridx], 96u);
        memcpy(gRawMsgRing[ridx], pkt, n);
        gRawMsgLen[ridx] = bytes;
        gRawMsgHead = gRawMsgHead + 1u;
    }
    uint32_t hdr[3] = {};
    memcpy(hdr, pkt, 12u);
    const uint32_t pktType = hdr[1];
    const uint32_t sid = hdr[2];

    IOLock *l = ensureLock();
    IOLockLock(l);
    Session *m = findSession(sid);
    if (!m) {
        IOLockUnlock(l);
        return;
    }

    switch (pktType) {
    case HFI_MSG_SYS_SESSION_INIT:
        m->initDone = true;
        m->initErr = (bytes >= 16u) ? *reinterpret_cast<const uint32_t *>(pkt + 12) : 0u;
        IOLog("[OPD2101 iris] sid=%u SESSION_INIT_DONE err=%u\n", sid, m->initErr);
        break;
    case HFI_MSG_SESSION_LOAD_RESOURCES:
        m->loadDone = true;
        m->loadErr = (bytes >= 16u) ? *reinterpret_cast<const uint32_t *>(pkt + 12) : 0u;
        IOLog("[OPD2101 iris] sid=%u LOAD_RESOURCES_DONE err=%u\n", sid, m->loadErr);
        break;
    case HFI_MSG_SESSION_START:
        m->startDone = true;
        m->startErr = (bytes >= 16u) ? *reinterpret_cast<const uint32_t *>(pkt + 12) : 0u;
        IOLog("[OPD2101 iris] sid=%u START_DONE err=%u\n", sid, m->startErr);
        break;
    case HFI_MSG_SESSION_EMPTY_BUFFER: {
        iris_media_stats[3] = iris_media_stats[3] + 1;
        if (bytes >= 36u) {
            const uint32_t err = *reinterpret_cast<const uint32_t *>(pkt + 12);
            const uint32_t tag = *reinterpret_cast<const uint32_t *>(pkt + 24);
            if (iris_media_stats[3] <= 8u) {
                IOLog("[OPD2101 iris] sid=%u EBD tag=%u err=0x%x\n", sid, tag, err);
            }
            if (tag < MaxInputs) {
                Slot &slot = m->in[tag];
                slot.queued = false;
                uint32_t flags = err ? BufFlagError : 0u;
                if (err) iris_media_stats[12] = iris_media_stats[12] + 1;
                pushDqbuf(sid, TypeOutputMplane, tag, slot, 0u, flags, 0u);
            }
        }
        break;
    }
    case HFI_MSG_SESSION_FILL_BUFFER: {
        if (bytes >= 92u) {
            // mainline struct hfi_msg_session_fbd_uncompressed_plane0_pkt:
            // stream_id(12), view_id(16), error_type(20), ts_hi(24), ts_lo(28), flags(32), ...
            // alloc_len(48), filled_len(52), offset(56), ..., output_tag(84)
            const uint32_t streamId = *reinterpret_cast<const uint32_t *>(pkt + 12);
            const uint32_t err = *reinterpret_cast<const uint32_t *>(pkt + 20);
            const uint32_t tsHi = *reinterpret_cast<const uint32_t *>(pkt + 24);
            const uint32_t tsLo = *reinterpret_cast<const uint32_t *>(pkt + 28);
            const uint32_t hfiFlags = *reinterpret_cast<const uint32_t *>(pkt + 32);
            const uint32_t filled = *reinterpret_cast<const uint32_t *>(pkt + 52);
            const uint32_t tag = *reinterpret_cast<const uint32_t *>(pkt + 84);
            if (streamId == 0u) {
                iris_media_stats[7] = iris_media_stats[7] + 1;
                if (iris_media_stats[7] <= 8u) {
                    IOLog("[OPD2101 iris] sid=%u FBD(DPB) tag=%u filled=%u err=0x%x\n", sid, tag, filled, err);
                }
                break;
            }
            if (filled > 0) iris_media_stats[11] = iris_media_stats[11] + 1;
            if (err) iris_media_stats[12] = iris_media_stats[12] + 1;
            if (iris_media_stats[11] <= 8u) {
                IOLog("[OPD2101 iris] sid=%u FBD(OPB) tag=%u filled=%u err=0x%x flags=0x%x\n",
                      sid, tag, filled, err, hfiFlags);
            }
            if (tag < MaxCaptures) {
                Slot &slot = m->out[tag];
                slot.queued = false;
                uint32_t flags = err ? BufFlagError : 0u;
                if (hfiFlags & HFI_BUFFERFLAG_EOS) flags |= BufFlagLast;
                const uint64_t ts = (static_cast<uint64_t>(tsHi) << 32) | tsLo;
                pushDqbuf(sid, TypeCaptureMplane, tag, slot, filled, flags, ts);
                if (hfiFlags & HFI_BUFFERFLAG_EOS) {
                    m->draining = false;
                    pushEvent(sid, EvtEvent, EventEos);
                }
            }
        }
        break;
    }
    case HFI_MSG_EVENT_NOTIFY: {
        if (bytes >= 24u) {
            const uint32_t evId = *reinterpret_cast<const uint32_t *>(pkt + 12);
            const uint32_t d1 = *reinterpret_cast<const uint32_t *>(pkt + 16);
            const uint32_t d2 = *reinterpret_cast<const uint32_t *>(pkt + 20);
            gEvLog[gEvLogHead % 32u][0] = sid;
            gEvLog[gEvLogHead % 32u][1] = evId;
            gEvLog[gEvLogHead % 32u][2] = d1;
            gEvLog[gEvLogHead % 32u][3] = d2;
            gEvLogHead = gEvLogHead + 1u;
            IOLog("[OPD2101 iris] sid=%u EVENT id=0x%x d1=0x%x d2=0x%x\n", sid, evId, d1, d2);
            if (evId == HFI_EVENT_SEQ_CHANGED_SUFFICIENT ||
                evId == HFI_EVENT_SEQ_CHANGED_INSUFFICIENT ||
                evId == HFI_EVENT_SESSION_SEQUENCE_CHANGED) {
                // Parse optional HFI_PROPERTY_PARAM_FRAME_SIZE from ext_event_data
                if (bytes >= 36u && d1 > 0u) {
                    const uint32_t *ext = reinterpret_cast<const uint32_t *>(pkt + 24);
                    const uint32_t maxW = (bytes - 24u) / 4u;
                    for (uint32_t i = 0; i + 3u < maxW; ++i) {
                        if (ext[i] == HFI_PROPERTY_PARAM_FRAME_SIZE && ext[i + 1] == HFI_BUFFER_OUTPUT) {
                            m->outWidth = alignUp(ext[i + 2], 128u);
                            m->outHeight = alignUp(ext[i + 3], 32u);
                            iris_media_stats[8] = (ext[i + 2] << 16) | (ext[i + 3] & 0xffffu);
                            break;
                        }
                    }
                }
                if (!m->outWidth || !m->outHeight) {
                    m->outWidth = alignUp(m->width, 128u);
                    m->outHeight = alignUp(m->height, 32u);
                }
                m->outSize = alignUp(m->outWidth * m->outHeight * 3u / 2u, 4096u);
                m->minOutCount = 6u;
                m->haveInfo = true;
                iris_media_stats[2] = iris_media_stats[2] + 1;
                pushEvent(sid, EvtEvent, EventSourceChange);
            } else if (evId == HFI_EVENT_SYS_ERROR || evId == HFI_EVENT_SESSION_ERROR) {
                iris_media_stats[4] = iris_media_stats[4] + 1;
                iris_media_stats[5] = d1;
                if (evId == HFI_EVENT_SESSION_ERROR && d1 == 0x1008u) {
                    // Non-fatal invalid/unsupported optional parameter on Venus 6xx
                    IOLog("[OPD2101 iris] sid=%u non-fatal INVALID_PARAM(0x1008)\n", sid);
                } else {
                    m->failed = true;
                    pushEvent(sid, EvtError, d1);
                }
            }
        }
        break;
    }
    case HFI_MSG_SESSION_PROPERTY_INFO: {
        if (bytes >= 20u) {
            const uint32_t propId = *reinterpret_cast<const uint32_t *>(pkt + 16);
            if (propId == HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS) {
                uint32_t off = 20u;
                uint32_t n = 0u;
                while (off + 32u <= bytes && n < 12u) {
                    const uint32_t *br = reinterpret_cast<const uint32_t *>(pkt + off);
                    m->bufReqs[n].type = br[0];
                    m->bufReqs[n].size = br[1];
                    m->bufReqs[n].countActual = br[5] ? br[5] : br[4];
                    IOLog("[OPD2101 iris] sid=%u BUFREQ type=%u sz=%u cnt=%u\n",
                          sid, br[0], br[1], m->bufReqs[n].countActual);
                    ++n;
                    off += 32u;
                }
                m->bufReqCount = n;
                m->bufReqDone = true;
            }
        }
        break;
    }
    case HFI_MSG_SYS_SESSION_END:
        m->endDone = true;
        break;
    case HFI_MSG_SESSION_STOP:
        m->stopDone = true;
        break;
    case HFI_MSG_SESSION_RELEASE_RESOURCES:
        m->relDone = true;
        break;
    case HFI_MSG_SESSION_RELEASE_BUFFERS:
        m->relBufDone = true;
        break;
    case HFI_MSG_SESSION_FLUSH:
        m->flushDone = true;
        IOLog("[OPD2101 iris] sid=%u FLUSH_DONE\n", sid);
        break;
    case HFI_MSG_SYS_SESSION_ABORT:
        m->abortDone = true;
        IOLog("[OPD2101 iris] sid=%u SYS_SESSION_ABORT_DONE\n", sid);
        break;
    default:
        break;
    }
    IOLockUnlock(l);
}

int hfiSessionSimpleCmd(uint32_t sid, uint32_t cmdType) {
    const uint32_t pkt[3] = {12u, cmdType, sid};
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

int hfiSessionFlush(uint32_t sid, uint32_t flushType) {
    const uint32_t pkt[4] = {16u, HFI_CMD_SESSION_FLUSH, sid, flushType};
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

volatile uint32_t gLastCloseSid = 0, gLastCloseAcks = 0, gCloseTimeouts = 0, gLeakRetained = 0;

// Must be called with ensureLock() held (drops/re-acquires around IOSleep).
bool waitSessionFlag(uint32_t sid, IOLock *l, bool Session::*flag, unsigned timeoutMs) {
    for (unsigned i = 0; i < timeoutMs / 5u; ++i) {
        Session *s = findSession(sid);
        if (!s) return false;
        if (s->*flag) return true;
        IOLockUnlock(l);
        IOSleep(5);
        IOLockLock(l);
    }
    Session *s = findSession(sid);
    return s && (s->*flag);
}

int hfiSetPropU32(uint32_t sid, uint32_t propId, uint32_t val) {
    const uint32_t pkt[6] = {24u, HFI_CMD_SESSION_SET_PROPERTY, sid, 1u, propId, val};
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

int hfiSetPropPair(uint32_t sid, uint32_t propId, uint32_t a, uint32_t b) {
    const uint32_t pkt[7] = {28u, HFI_CMD_SESSION_SET_PROPERTY, sid, 1u, propId, a, b};
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

int hfiSetFrameSize(uint32_t sid, uint32_t bufType, uint32_t w, uint32_t h) {
    const uint32_t pkt[8] = {32u, HFI_CMD_SESSION_SET_PROPERTY, sid, 1u,
                             HFI_PROPERTY_PARAM_FRAME_SIZE, bufType, w, h};
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

int hfiSetBufCount(uint32_t sid, uint32_t bufType, uint32_t count) {
    const uint32_t pkt[8] = {32u, HFI_CMD_SESSION_SET_PROPERTY, sid, 1u,
                             HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL, bufType, count, count};
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

int hfiSetMultiStream(uint32_t sid, uint32_t bufType, uint32_t enable) {
    const uint32_t pkt[7] = {28u, HFI_CMD_SESSION_SET_PROPERTY, sid, 1u,
                             HFI_PROPERTY_PARAM_VDEC_MULTI_STREAM, bufType, enable};
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

int hfiGetBufReq(uint32_t sid) {
    const uint32_t pkt[5] = {20u, HFI_CMD_SESSION_GET_PROPERTY, sid, 1u,
                             HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS};
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

int hfiSetFormatConstraints(uint32_t sid) {
    // mainline venus_helper_set_format_constraints (V6, NV12 opb): OUTPUT2, 2 planes
    const uint32_t pkt[15] = {60u, HFI_CMD_SESSION_SET_PROPERTY, sid, 1u,
                              HFI_PROPERTY_PARAM_UNCOMPRESSED_PLANE_ACTUAL_CONSTRAINTS_INFO,
                              HFI_BUFFER_OUTPUT2, 2u,
                              128u, 8192u, 32u, 256u,
                              128u, 8192u, 16u, 256u};
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

int hfiSetIntBuffer(uint32_t sid, uint32_t bufType, uint32_t size, uint32_t iova) {
    const uint32_t pkt[9] = {36u, HFI_CMD_SESSION_SET_BUFFERS, sid,
                             bufType, size, 0u, size, 1u, iova};
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

// mainline struct hfi_session_release_buffer_pkt (36B for 1 buffer, internal buf)
int hfiUnsetIntBuffer(uint32_t sid, uint32_t bufType, uint32_t size, uint32_t iova) {
    const uint32_t pkt[9] = {36u, HFI_CMD_SESSION_RELEASE_BUFFERS, sid,
                             bufType, size, 0u, 1u, 1u, iova};
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

void freeIntBuffers(Session *m) {
    for (uint32_t i = 0; i < m->intBufCount; ++i) {
        IntBufEntry &e = m->intBufs[i];
        if (e.iova && e.mapBytes) opd2101_venus_mmu_unmap(e.iova, e.mapBytes);
        if (e.desc) {
            e.desc->complete();
            e.desc->release();
        }
        e = {};
    }
    m->intBufCount = 0;
}

int hfiEtb(uint32_t sid, uint32_t tag, uint32_t iova, uint32_t allocLen,
           uint32_t filledLen, uint32_t offset, uint64_t ts, uint32_t flags) {
    const uint32_t pkt[15] = {
        60u, HFI_CMD_SESSION_EMPTY_BUFFER, sid,
        static_cast<uint32_t>(ts >> 32), static_cast<uint32_t>(ts & 0xFFFFFFFFu),
        flags, 0u, 0u, offset, allocLen, filledLen, tag, iova, 0u, 0u
    };
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

// mainline pkt_session_ftb (struct hfi_session_fill_buffer_pkt):
// shdr(12) | stream_id(12) | offset(16) | alloc_len(20) | filled_len(24) | output_tag(28) | packet_buffer(32) | extradata_buffer(36) | data(40)
int hfiFtb(uint32_t sid, uint32_t tag, uint32_t iova, uint32_t allocLen) {
    const uint32_t pkt[11] = {
        44u, HFI_CMD_SESSION_FILL_BUFFER, sid,
        1u,       // stream_id = 1 for HFI_BUFFER_OUTPUT2 (NV12 / OPB)
        0u,       // offset
        allocLen, // alloc_len
        0u,       // filled_len
        tag,      // output_tag
        iova,     // packet_buffer
        0u,       // extradata_buffer
        0u        // data (extradata_size)
    };
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

int hfiFtbStream(uint32_t sid, uint32_t streamId, uint32_t tag, uint32_t iova, uint32_t allocLen) {
    const uint32_t pkt[11] = {
        44u, HFI_CMD_SESSION_FILL_BUFFER, sid, streamId,
        0u, allocLen, 0u, tag, iova, 0u, 0u
    };
    return opd2101_venus_send_cmd(pkt, sizeof(pkt));
}

int openFirmwareSession(Session *m) {
    if (m->opened) return 0;
    m->initDone = false;
    m->initErr = 0;
    const uint32_t sid = m->id;
    const uint32_t codec = m->codec;
    const uint32_t width = m->width;
    const uint32_t height = m->height;
    const uint32_t pkt[5] = {20u, HFI_CMD_SYS_SESSION_INIT, sid, HFI_SESSION_TYPE_DEC, codec};
    if (opd2101_venus_send_cmd(pkt, sizeof(pkt)) != 0) return Eio;
    m->opened = true;

    // Wait briefly for SESSION_INIT_DONE so onVenusMsg can run without holding the lock
    IOLock *l = ensureLock();
    bool initDone = false;
    uint32_t initErr = 0;
    for (unsigned i = 0; i < 40u; ++i) {
        if (m->initDone) {
            initDone = true;
            initErr = m->initErr;
            break;
        }
        IOLockUnlock(l);
        IOSleep(5);
        IOLockLock(l);
        if (!findSession(sid)) return Enoent;
    }
    if (initDone && initErr != 0u) {
        IOLog("[OPD2101 iris] sid=%u SESSION_INIT failed err=%u\n", sid, initErr);
        return Eio;
    }

    // Per Linux vdec_session_init(), only set input frame size here;
    // output format, work mode/route, multi-stream and internal buffers are configured at STREAMON(OUTPUT).
    (void)hfiSetFrameSize(sid, HFI_BUFFER_INPUT, width, height);
    return 0;
}

} // namespace

unsigned iris_media_devices(void) {
    return 1u;
}

bool iris_media_is_up(unsigned device) {
    return (device == IrisMediaDecoder) && opd2101_venus_hfi_ready();
}

const char *iris_media_card(unsigned device) {
    return (device == IrisMediaDecoder) ? "opd2101-venus-sm8250-decoder" : "";
}

void iris_media_set_sink(unsigned device, void (*sink)(void *context, const uint8_t *event, uint32_t size), void *context) {
    if (device != IrisMediaDecoder) return;
    IOLock *l = ensureLock();
    IOLockLock(l);
    ensureTables();
    gSink = sink;
    gSinkCtx = context;
    const bool startEvt = !gThreadStarted;
    gThreadStarted = true;
    const bool regCb = !gCbRegistered;
    gCbRegistered = true;
    IOLockUnlock(l);
    if (regCb) opd2101_venus_set_msg_cb(onVenusMsg);
    if (startEvt) {
        thread_t th = nullptr;
        if (kernel_thread_start(eventThread, nullptr, &th) == KERN_SUCCESS && th) {
            thread_deallocate(th);
        }
    }
}

int iris_media_open(unsigned device, uint32_t *session) {
    if (device != IrisMediaDecoder || !opd2101_venus_hfi_ready() || !session) return -Enodev;
    IOLock *l = ensureLock();
    IOLockLock(l);
    if (!ensureTables()) { IOLockUnlock(l); return -Enomem; }
    if (!gCbRegistered) {
        gCbRegistered = true;
        IOLockUnlock(l);
        opd2101_venus_set_msg_cb(onVenusMsg);
        IOLockLock(l);
    }
    Session *m = nullptr;
    for (unsigned i = 0; i < MaxSessions; ++i) {
        if (!gSessions[i].used) { m = &gSessions[i]; break; }
    }
    if (m) {
        memset(m, 0, sizeof(*m));
        m->used = true;
        m->id = gNextId++;
        if (!gNextId) gNextId = 1;
        *session = m->id;
        iris_media_stats[0] = iris_media_stats[0] + 1;
    }
    IOLockUnlock(l);
    return m ? 0 : -Ebusy;
}

int iris_media_close(unsigned device, uint32_t session) {
    if (device != IrisMediaDecoder) return -Enodev;
    IOLock *l = ensureLock();
    IOLockLock(l);
    Session *m = findSession(session);
    if (!m) {
        IOLockUnlock(l);
        return -Enoent;
    }

    const uint32_t sid = m->id;
    bool flushOk = true, stopOk = true, relOk = true, endOk = true;
    if (m->opened) {
        unsigned qIn = 0, qOut = 0;
        for (unsigned i = 0; i < MaxInputs; ++i) if (m->in[i].queued) ++qIn;
        for (unsigned i = 0; i < MaxCaptures; ++i) if (m->out[i].queued) ++qOut;
        if (qIn) {
            m->flushDone = false;
            const int frc = hfiSessionFlush(sid, HFI_FLUSH_INPUT);
            flushOk = (frc == 0) && waitSessionFlag(sid, l, &Session::flushDone, 1000u);
            IOLog("[OPD2101 iris] close sid=%u FLUSH(in) rc=%d ok=%d qin=%u\n", sid, frc, flushOk ? 1 : 0, qIn);
        }
        m->stopDone = false;
        (void)hfiSessionSimpleCmd(sid, HFI_CMD_SESSION_STOP);
        stopOk = waitSessionFlag(sid, l, &Session::stopDone, 1000u);
        m->relDone = false;
        (void)hfiSessionSimpleCmd(sid, HFI_CMD_SESSION_RELEASE_RESOURCES);
        relOk = waitSessionFlag(sid, l, &Session::relDone, 1000u);
        m->endDone = false;
        (void)hfiSessionSimpleCmd(sid, HFI_CMD_SYS_SESSION_END);
        endOk = waitSessionFlag(sid, l, &Session::endDone, 1000u);
        m = findSession(sid);
        if (!m) { IOLockUnlock(l); return 0; }
        IOLog("[OPD2101 iris] close sid=%u acks flush=%d stop=%d rel=%d end=%d qin=%u qout=%u\n",
              sid, flushOk ? 1 : 0, stopOk ? 1 : 0, relOk ? 1 : 0, endOk ? 1 : 0, qIn, qOut);
        bool abortOk = false;
        if (!endOk) {
            gCloseTimeouts = gCloseTimeouts + 1u;
            m->abortDone = false;
            const int arc = hfiSessionSimpleCmd(sid, HFI_CMD_SYS_SESSION_ABORT);
            abortOk = (arc == 0) && waitSessionFlag(sid, l, &Session::abortDone, 2000u);
            IOLog("[OPD2101 iris] close sid=%u ABORT rc=%d ok=%d\n", sid, arc, abortOk ? 1 : 0);
        }
        m = findSession(sid);
        if (!m) { IOLockUnlock(l); return 0; }
        gLastCloseSid = sid;
        gLastCloseAcks = (flushOk ? 1u : 0u) | (stopOk ? 2u : 0u) | (relOk ? 4u : 0u) | (endOk ? 8u : 0u) | (abortOk ? 16u : 0u);
    }

    const bool endConfirmed = endOk || (gLastCloseAcks & 16u);
    Slot inCopy[MaxInputs];
    Slot outCopy[MaxCaptures];
    IntBufEntry intCopy[MaxIntBufs];
    IntBufEntry dpbCopy[MaxIntBufs];
    const uint32_t nInt = m->intBufCount;
    const uint32_t nDpb = m->dpbBufCount;
    memcpy(inCopy, m->in, sizeof(inCopy));
    memcpy(outCopy, m->out, sizeof(outCopy));
    memcpy(intCopy, m->intBufs, sizeof(intCopy));
    memcpy(dpbCopy, m->dpbBufs, sizeof(dpbCopy));
    m->intBufCount = 0;
    m->dpbBufCount = 0;
    memset(m->in, 0, sizeof(m->in));
    memset(m->out, 0, sizeof(m->out));
    memset(m->intBufs, 0, sizeof(m->intBufs));
    memset(m->dpbBufs, 0, sizeof(m->dpbBufs));
    m->used = false;
    iris_media_stats[1] = iris_media_stats[1] + 1;
    IOLockUnlock(l);

    if (!endConfirmed) {
        // Firmware may still own DMA buffers: leak (keep mapped) rather than unmap under an active session.
        unsigned kept = 0;
        for (unsigned i = 0; i < MaxInputs; ++i) if (inCopy[i].mapped) ++kept;
        for (unsigned i = 0; i < MaxCaptures; ++i) if (outCopy[i].mapped) ++kept;
        for (uint32_t i = 0; i < nInt; ++i) if (intCopy[i].desc) ++kept;
        for (uint32_t i = 0; i < nDpb; ++i) if (dpbCopy[i].desc) ++kept;
        gLeakRetained = gLeakRetained + kept;
        IOLog("[OPD2101 iris] close sid=%u END not confirmed -> keeping %u buffer mappings (leak)\n", sid, kept);
        return 0;
    }

    // Unmap and free buffers outside gLock to avoid blocking message dispatch
    for (unsigned i = 0; i < MaxInputs; ++i) {
        if (inCopy[i].mapped) opd2101_venus_mmu_unmap(inCopy[i].iova, inCopy[i].mapBytes);
    }
    for (unsigned i = 0; i < MaxCaptures; ++i) {
        if (outCopy[i].mapped) opd2101_venus_mmu_unmap(outCopy[i].iova, outCopy[i].mapBytes);
    }
    for (uint32_t i = 0; i < nInt; ++i) {
        if (intCopy[i].iova && intCopy[i].mapBytes) {
            opd2101_venus_mmu_unmap(intCopy[i].iova, intCopy[i].mapBytes);
        }
        if (intCopy[i].desc) {
            intCopy[i].desc->complete();
            intCopy[i].desc->release();
        }
    }
    for (uint32_t i = 0; i < nDpb; ++i) {
        if (dpbCopy[i].iova && dpbCopy[i].mapBytes) {
            opd2101_venus_mmu_unmap(dpbCopy[i].iova, dpbCopy[i].mapBytes);
        }
        if (dpbCopy[i].desc) {
            dpbCopy[i].desc->complete();
            dpbCopy[i].desc->release();
        }
    }
    return 0;
}

int iris_media_ioctl(unsigned device, uint32_t session, uint32_t code, void *payload, uint32_t out, uint32_t in) {
    if (device != IrisMediaDecoder || !payload) return -Enodev;
    const uint32_t size = (out > in) ? out : in;
    IOLock *l = ensureLock();
    IOLockLock(l);
    Session *m = findSession(session);
    int r = Enotty;
    if (!m) {
        r = Enoent;
    } else if (m->failed && code != IocStreamoff) {
        r = Eio;
    } else {
        switch (code) {
        case IocSFmt: {
            if (size < sizeof(V4l2Format)) { r = Einval; break; }
            auto *f = static_cast<V4l2Format *>(payload);
            if (f->type != TypeOutputMplane) { r = Einval; break; }
            if (m->inputOn || m->opened) { r = Ebusy; break; }
            if (f->pixelformat == FourccH264) m->codec = HFI_VIDEO_CODEC_H264;
            else if (f->pixelformat == FourccHevc) m->codec = HFI_VIDEO_CODEC_HEVC;
            else if (f->pixelformat == FourccVp9) m->codec = HFI_VIDEO_CODEC_VP9;
            else { r = Einval; break; }
            if (f->width < MinWidth || f->height < MinHeight || f->width > MaxWidth || f->height > MaxHeight) {
                r = Einval; break;
            }
            m->fourcc = f->pixelformat;
            m->width = f->width;
            m->height = f->height;
            m->outWidth = alignUp(f->width, 128u);
            m->outHeight = alignUp(f->height, 32u);
            m->inSize = alignUp((m->width * m->height) / 2u < 0x100000u ? 0x100000u : (m->width * m->height), 4096u);
            m->outSize = alignUp(m->outWidth * m->outHeight * 3u / 2u, 4096u);
            m->codecSet = true;
            r = openFirmwareSession(m);
            f->num_planes = 1;
            f->planes[0].sizeimage = m->inSize;
            f->planes[0].bytesperline = 0;
            break;
        }
        case IocGFmt: {
            if (size < sizeof(V4l2Format)) { r = Einval; break; }
            auto *f = static_cast<V4l2Format *>(payload);
            const uint32_t t = f->type;
            memset(f, 0, sizeof(*f));
            f->type = t;
            f->num_planes = 1;
            if (t == TypeOutputMplane) {
                if (!m->codecSet) { r = Einval; break; }
                f->width = m->width; f->height = m->height;
                f->pixelformat = m->fourcc;
                f->planes[0].sizeimage = m->inSize;
                r = 0;
            } else if (t == TypeCaptureMplane && m->haveInfo) {
                f->width = m->outWidth; f->height = m->outHeight;
                f->pixelformat = FourccNv12;
                f->planes[0].bytesperline = m->outWidth;
                f->planes[0].sizeimage = m->outSize;
                r = 0;
            } else {
                r = Einval;
            }
            break;
        }
        case IocReqbufs: {
            if (size < 20u) { r = Einval; break; }
            uint32_t *req = static_cast<uint32_t *>(payload);
            const bool input = (req[1] == TypeOutputMplane);
            if (!input && req[1] != TypeCaptureMplane) { r = Einval; break; }
            if (req[2] != MemoryUserPtr) { r = Einval; break; }
            if (input ? m->inputOn : m->outputOn) { r = Ebusy; break; }
            unmapQueue(m, input);
            uint32_t cnt = req[0];
            if (input) {
                if (cnt > MaxInputs) cnt = MaxInputs;
                m->inCount = cnt;
            } else {
                if (cnt && !m->haveInfo) { r = Einval; break; }
                if (cnt && cnt < m->minOutCount) cnt = m->minOutCount;
                if (cnt > MaxCaptures) cnt = MaxCaptures;
                m->outCount = cnt;
            }
            req[0] = cnt;
            if (m->opened && cnt > 0) {
                (void)hfiSetBufCount(m->id, input ? HFI_BUFFER_INPUT : HFI_BUFFER_OUTPUT, cnt);
            }
            r = 0;
            break;
        }
        case IocQuerybuf: {
            if (size < sizeof(V4l2Buffer)) { r = Einval; break; }
            auto *b = static_cast<V4l2Buffer *>(payload);
            const bool input = (b->type == TypeOutputMplane);
            if (!input && b->type != TypeCaptureMplane) { r = Einval; break; }
            if (b->index >= (input ? m->inCount : m->outCount)) { r = Einval; break; }
            b->memory = MemoryUserPtr;
            b->length = 1;
            b->plane.length = input ? m->inSize : m->outSize;
            r = 0;
            break;
        }
        case IocStreamon: {
            if (size < 4u) { r = Einval; break; }
            const uint32_t t = *static_cast<uint32_t *>(payload);
            if (t == TypeOutputMplane) {
                if (!m->opened) { r = Einval; break; }
                if (m->inputOn) { r = 0; break; }
                const uint32_t sid = m->id;
                // Follow Linux vdec_start_output() sequence for Venus 6xx (Iris2)
                (void)hfiSetPropU32(sid, HFI_PROPERTY_CONFIG_VIDEOCORES_USAGE, 1u);
                (void)hfiSetPropU32(sid, HFI_PROPERTY_PARAM_WORK_ROUTE, 4u);
                (void)hfiSetPropU32(sid, HFI_PROPERTY_PARAM_WORK_MODE, 1u);
                (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT,
                                     HFI_BUFFER_OUTPUT2, HFI_COLOR_FORMAT_NV12);
                (void)hfiSetMultiStream(sid, HFI_BUFFER_OUTPUT, 0u);
                (void)hfiSetMultiStream(sid, HFI_BUFFER_OUTPUT2, 1u);
                (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT,
                                     HFI_BUFFER_OUTPUT, HFI_COLOR_FORMAT_NV12_UBWC);
                (void)hfiSetFrameSize(sid, HFI_BUFFER_OUTPUT2, m->outWidth, m->outHeight);
                (void)hfiSetFormatConstraints(sid);
                (void)hfiSetBufCount(sid, HFI_BUFFER_INPUT, m->inCount ? m->inCount : 2u);
                (void)hfiSetBufCount(sid, HFI_BUFFER_OUTPUT, 8u);
                (void)hfiSetBufCount(sid, HFI_BUFFER_OUTPUT2, 8u);

                // Query firmware buffer requirements and allocate internal scratch/persist buffers
                m->bufReqDone = false;
                m->bufReqCount = 0;
                (void)hfiGetBufReq(sid);
                for (unsigned i = 0; i < 40u && !m->bufReqDone; ++i) {
                    IOLockUnlock(l);
                    IOSleep(5);
                    IOLockLock(l);
                    if (!findSession(sid)) { r = Enoent; break; }
                }
                if (r == Enoent) break;

                if (m->bufReqDone && m->intBufCount == 0) {
                    for (uint32_t i = 0; i < m->bufReqCount; ++i) {
                        const BufReqEntry req = m->bufReqs[i];
                        if (req.type < HFI_BUFFER_INTERNAL_PERSIST || req.type > HFI_BUFFER_INTERNAL_SCRATCH_2) {
                            continue;
                        }
                        if (req.size == 0u) continue;
                        const uint32_t cnt = req.countActual ? req.countActual : 1u;
                        const uint32_t allocSz = alignUp(req.size, 4096u);
                        for (uint32_t k = 0; k < cnt && m->intBufCount < MaxIntBufs; ++k) {
                            IOLockUnlock(l);
                            IOLog("[OPD2101 iris] sid=%u INTBUF alloc type=%u sz=%u\n", sid, req.type, allocSz);
                            IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithOptions(
                                kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPageable), allocSz, 4096u);
                            uint32_t iova = 0, mapBytes = 0;
                            bool ok = false;
                            int prc = -1, mrc = -1;
                            if (d) {
                                prc = d->prepare();
                                if (prc == kIOReturnSuccess) {
                                    // Internal scratch/persist buffers are initialized by Venus firmware;
                                    // skip CPU-side bzero / performOperation on multi-MiB pageable buffers.
                                    mrc = opd2101_venus_mmu_map(d, 0, allocSz, &iova, &mapBytes);
                                    if (mrc == 0) ok = true;
                                }
                            }
                            IOLockLock(l);
                            if (!findSession(sid)) {
                                if (ok) opd2101_venus_mmu_unmap(iova, mapBytes);
                                if (d) { if (prc == kIOReturnSuccess) d->complete(); d->release(); }
                                r = Enoent;
                                break;
                            }
                            if (ok) {
                                m->intBufs[m->intBufCount++] = {d, iova, mapBytes, req.type, req.size};
                                (void)hfiSetIntBuffer(sid, req.type, req.size, iova);
                                IOLog("[OPD2101 iris] sid=%u INTBUF type=%u sz=%u iova=0x%x\n",
                                      sid, req.type, req.size, iova);
                            } else if (d) {
                                if (prc == kIOReturnSuccess) d->complete();
                                d->release();
                                IOLog("[OPD2101 iris] sid=%u INTBUF type=%u sz=%u FAIL prc=%d mrc=%d\n",
                                      sid, req.type, req.size, prc, mrc);
                            }
                        }
                        if (r == Enoent) break;
                    }
                }
                if (r == Enoent) break;

                // mainline vdec_output_conf tail: actual buffer sizes + dynamic alloc mode (V6)
                {
                    uint32_t out2Sz = 0, outSz = 0;
                    for (uint32_t i = 0; i < m->bufReqCount; ++i) {
                        if (m->bufReqs[i].type == HFI_BUFFER_OUTPUT2) out2Sz = m->bufReqs[i].size;
                        if (m->bufReqs[i].type == HFI_BUFFER_OUTPUT) outSz = m->bufReqs[i].size;
                    }
                    if (out2Sz) (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL, HFI_BUFFER_OUTPUT2, out2Sz);
                    if (outSz) (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL, HFI_BUFFER_OUTPUT, outSz);
                    IOLog("[OPD2101 iris] sid=%u set bufsize out2=%u out=%u\n", sid, out2Sz, outSz);
                }

                // Serialize LOAD_RESOURCES -> wait -> START -> wait
                m->loadDone = false;
                m->loadErr = 0;
                (void)hfiSessionSimpleCmd(sid, HFI_CMD_SESSION_LOAD_RESOURCES);
                for (unsigned i = 0; i < 100u && !m->loadDone; ++i) {
                    IOLockUnlock(l);
                    IOSleep(5);
                    IOLockLock(l);
                    if (!findSession(sid)) { r = Enoent; break; }
                }
                if (r == Enoent) break;

                m->startDone = false;
                m->startErr = 0;
                (void)hfiSessionSimpleCmd(sid, HFI_CMD_SESSION_START);
                for (unsigned i = 0; i < 100u && !m->startDone; ++i) {
                    IOLockUnlock(l);
                    IOSleep(5);
                    IOLockLock(l);
                    if (!findSession(sid)) { r = Enoent; break; }
                }
                if (r == Enoent) break;

                m->inputOn = true;
                r = 0;
            } else if (t == TypeCaptureMplane && m->haveInfo) {
                if (m->outputOn) { r = 0; break; }
                const uint32_t sid = m->id;
                const uint32_t newW = m->outWidth;
                const uint32_t newH = m->outHeight;
                // Follow Linux vdec_start_capture() reconfigure sequence (no FRAME_SIZE(INPUT)).
                (void)hfiSetPropU32(sid, HFI_PROPERTY_PARAM_WORK_MODE, 1u);
                (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT,
                                     HFI_BUFFER_OUTPUT2, HFI_COLOR_FORMAT_NV12);
                (void)hfiSetFormatConstraints(sid);
                (void)hfiSetMultiStream(sid, HFI_BUFFER_OUTPUT, 0u);
                (void)hfiSetMultiStream(sid, HFI_BUFFER_OUTPUT2, 1u);
                (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT,
                                     HFI_BUFFER_OUTPUT, HFI_COLOR_FORMAT_NV12_UBWC);
                (void)hfiSetFrameSize(sid, HFI_BUFFER_OUTPUT2, newW, newH);
                m->bufReqDone = false;
                m->bufReqCount = 0;
                (void)hfiGetBufReq(sid);
                for (unsigned i = 0; i < 60u && !m->bufReqDone; ++i) {
                    IOLockUnlock(l);
                    IOSleep(5);
                    IOLockLock(l);
                    if (!findSession(sid)) { r = Enoent; break; }
                }
                if (r == Enoent) break;

                uint32_t nOut = 0, nOut2 = 0, dpbCnt = 0;
                for (uint32_t i = 0; i < m->bufReqCount; ++i) {
                    if (m->bufReqs[i].type == HFI_BUFFER_OUTPUT) {
                        nOut = m->bufReqs[i].size;
                        dpbCnt = m->bufReqs[i].countActual ? m->bufReqs[i].countActual : 8u;
                    }
                    if (m->bufReqs[i].type == HFI_BUFFER_OUTPUT2) nOut2 = m->bufReqs[i].size;
                }
                if (nOut2) (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL, HFI_BUFFER_OUTPUT2, nOut2);
                if (nOut) (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL, HFI_BUFFER_OUTPUT, nOut);
                (void)hfiSetBufCount(sid, HFI_BUFFER_INPUT, m->inCount ? m->inCount : 2u);
                (void)hfiSetBufCount(sid, HFI_BUFFER_OUTPUT, dpbCnt ? dpbCnt : 8u);
                (void)hfiSetBufCount(sid, HFI_BUFFER_OUTPUT2, m->outCount ? m->outCount : 8u);

                // intbufs_realloc: keep PERSIST*, release & reallocate SCRATCH*
                if (m->bufReqDone) {
                    IntBufEntry keep[MaxIntBufs] = {};
                    uint32_t keepN = 0;
                    const uint32_t oldN = m->intBufCount;
                    for (uint32_t i = 0; i < oldN; ++i) {
                        IntBufEntry e = m->intBufs[i];
                        if (e.type == HFI_BUFFER_INTERNAL_PERSIST || e.type == HFI_BUFFER_INTERNAL_PERSIST_1) {
                            if (keepN < MaxIntBufs) keep[keepN++] = e;
                            continue;
                        }
                        m->relBufDone = false;
                        const int urc = hfiUnsetIntBuffer(sid, e.type, e.size, e.iova);
                        bool acked = false;
                        if (urc == 0) {
                            for (unsigned w = 0; w < 60u; ++w) {
                                if (m->relBufDone) { acked = true; break; }
                                IOLockUnlock(l);
                                IOSleep(5);
                                IOLockLock(l);
                                if (!findSession(sid)) { r = Enoent; break; }
                            }
                        }
                        if (r == Enoent) break;
                        if (acked) {
                            IOLockUnlock(l);
                            if (e.iova && e.mapBytes) opd2101_venus_mmu_unmap(e.iova, e.mapBytes);
                            if (e.desc) { e.desc->complete(); e.desc->release(); }
                            IOLockLock(l);
                            if (!findSession(sid)) { r = Enoent; break; }
                        }
                    }
                    if (r == Enoent) break;
                    memset(m->intBufs, 0, sizeof(m->intBufs));
                    memcpy(m->intBufs, keep, sizeof(IntBufEntry) * keepN);
                    m->intBufCount = keepN;
                    for (uint32_t i = 0; i < m->bufReqCount; ++i) {
                        const BufReqEntry req = m->bufReqs[i];
                        if (req.type < HFI_BUFFER_INTERNAL_SCRATCH || req.type > HFI_BUFFER_INTERNAL_SCRATCH_2) continue;
                        if (!req.size || m->intBufCount >= MaxIntBufs) continue;
                        const uint32_t cnt = req.countActual ? req.countActual : 1u;
                        const uint32_t allocSz = alignUp(req.size, 4096u);
                        for (uint32_t k = 0; k < cnt && m->intBufCount < MaxIntBufs; ++k) {
                            IOLockUnlock(l);
                            IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithOptions(
                                kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPageable), allocSz, 4096u);
                            uint32_t iova = 0, mapBytes = 0;
                            bool ok = false;
                            int prc = -1;
                            if (d) {
                                prc = d->prepare();
                                if (prc == kIOReturnSuccess && opd2101_venus_mmu_map(d, 0, allocSz, &iova, &mapBytes) == 0) ok = true;
                            }
                            IOLockLock(l);
                            if (!findSession(sid)) {
                                if (ok) opd2101_venus_mmu_unmap(iova, mapBytes);
                                if (d) { if (prc == kIOReturnSuccess) d->complete(); d->release(); }
                                r = Enoent; break;
                            }
                            if (ok) {
                                m->intBufs[m->intBufCount++] = {d, iova, mapBytes, req.type, req.size};
                                (void)hfiSetIntBuffer(sid, req.type, req.size, iova);
                            } else if (d) {
                                if (prc == kIOReturnSuccess) d->complete();
                                d->release();
                            }
                        }
                        if (r == Enoent) break;
                    }
                    if (r == Enoent) break;
                }

                // Allocate internal DPB buffers if not allocated yet
                const uint32_t dpbSz = nOut ? alignUp(nOut, 4096u) : alignUp(m->outSize, 4096u);
                if (m->dpbBufCount == 0 && dpbSz > 0) {
                    const uint32_t want = (dpbCnt && dpbCnt <= MaxIntBufs) ? dpbCnt : 8u;
                    for (uint32_t k = 0; k < want && m->dpbBufCount < MaxIntBufs; ++k) {
                        IOLockUnlock(l);
                        IOBufferMemoryDescriptor *db = IOBufferMemoryDescriptor::inTaskWithOptions(
                            kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPageable), dpbSz, 4096u);
                        uint32_t iova = 0, mapBytes = 0;
                        bool ok = false;
                        int prc = -1;
                        if (db) {
                            prc = db->prepare();
                            if (prc == kIOReturnSuccess && opd2101_venus_mmu_map(db, 0, dpbSz, &iova, &mapBytes) == 0) ok = true;
                        }
                        IOLockLock(l);
                        if (!findSession(sid)) {
                            if (ok) opd2101_venus_mmu_unmap(iova, mapBytes);
                            if (db) { if (prc == kIOReturnSuccess) db->complete(); db->release(); }
                            r = Enoent; break;
                        }
                        if (ok) {
                            m->dpbBufs[m->dpbBufCount++] = {db, iova, mapBytes, HFI_BUFFER_OUTPUT, dpbSz};
                        } else if (db) {
                            if (prc == kIOReturnSuccess) db->complete();
                            db->release();
                        }
                    }
                    if (r == Enoent) break;
                }

                (void)hfiSessionSimpleCmd(sid, HFI_CMD_SESSION_CONTINUE);
                for (uint32_t k = 0; k < m->dpbBufCount; ++k) {
                    (void)hfiFtbStream(sid, 0u, 200u + k, m->dpbBufs[k].iova, m->dpbBufs[k].size);
                }
                m->outputOn = true;
                for (unsigned i = 0; i < m->outCount; ++i) {
                    Slot &slot = m->out[i];
                    if (slot.mapped && slot.queued) {
                        (void)hfiFtbStream(sid, 1u, i, slot.iova, slot.length);
                    }
                }
                r = 0;
            } else {
                r = Einval;
            }
            break;
        }
        case IocStreamoff: {
            if (size < 4u) { r = Einval; break; }
            const uint32_t t = *static_cast<uint32_t *>(payload);
            const bool input = (t == TypeOutputMplane);
            if (!input && t != TypeCaptureMplane) { r = Einval; break; }
            if (m->opened) {
                const uint32_t pkt[4] = {16u, HFI_CMD_SESSION_FLUSH, m->id, HFI_FLUSH_ALL};
                (void)opd2101_venus_send_cmd(pkt, sizeof(pkt));
            }
            if (input) m->inputOn = false;
            else { m->outputOn = false; m->draining = false; }
            Slot *slots = input ? m->in : m->out;
            const unsigned cnt = input ? m->inCount : m->outCount;
            for (unsigned i = 0; i < cnt; ++i) slots[i].queued = false;
            r = 0;
            break;
        }
        case IocGCtrl: {
            if (size < 8u) { r = Einval; break; }
            uint32_t *ctl = static_cast<uint32_t *>(payload);
            if (ctl[0] == CidMinBuffersForCapture && m->haveInfo) {
                ctl[1] = m->minOutCount;
                r = 0;
            } else {
                r = Einval;
            }
            break;
        }
        case IocSCtrl:
            r = 0;
            break;
        case IocEnumFramesizes: {
            if (size < 44u) { r = Einval; break; }
            uint32_t *sz = static_cast<uint32_t *>(payload);
            if (sz[0] || (sz[1] != FourccH264 && sz[1] != FourccHevc && sz[1] != FourccVp9)) {
                r = Einval; break;
            }
            sz[2] = FrmsizeStepwise;
            sz[3] = MinWidth; sz[4] = MaxWidth; sz[5] = 2u;
            sz[6] = MinHeight; sz[7] = MaxHeight; sz[8] = 2u;
            r = 0;
            break;
        }
        case IocSubscribeEvent:
            r = 0;
            break;
        case IocDecoderCmd: {
            if (size < 4u || !m->opened) { r = Einval; break; }
            const uint32_t cmd = *static_cast<uint32_t *>(payload);
            if (cmd == DecCmdStop) {
                if (!m->inputOn || !m->outputOn) { r = Einval; break; }
                m->draining = true;
                (void)hfiEtb(m->id, 0u, 0u, 0u, 0u, 0u, 0u, HFI_BUFFERFLAG_EOS);
                r = 0;
            } else if (cmd == DecCmdStart) {
                (void)hfiSessionSimpleCmd(m->id, HFI_CMD_SESSION_CONTINUE);
                r = 0;
            } else {
                r = Einval;
            }
            break;
        }
        default:
            break;
        }
    }
    if (r) iris_media_stats[13] = (code << 16) | static_cast<uint32_t>(r);
    IOLockUnlock(l);
    return -r;
}

int iris_media_qbuf(unsigned device, uint32_t session, void *v4l2_buffer, IOMemoryDescriptor *memory) {
    if (device != IrisMediaDecoder || !v4l2_buffer || !memory) return -Enodev;
    auto *b = static_cast<V4l2Buffer *>(v4l2_buffer);
    IOLock *l = ensureLock();
    IOLockLock(l);
    Session *m = findSession(session);
    int r = 0;
    if (!m) r = Enoent;
    else if (m->failed) r = Eio;
    else {
        const bool input = (b->type == TypeOutputMplane);
        const unsigned cnt = input ? m->inCount : (b->type == TypeCaptureMplane ? m->outCount : 0u);
        const uint32_t need = input ? m->inSize : (m->haveInfo ? m->outSize : 0u);
        if (b->index >= cnt || !need || b->plane.length < need || memory->getLength() < need) {
            r = Einval;
        } else {
            Slot &slot = (input ? m->in : m->out)[b->index];
            if (slot.queued) r = Ebusy;
            else {
                if (slot.mapped && slot.memory != memory) unmapSlot(slot);
                if (!slot.mapped) {
                    uint32_t iova = 0, mapBytes = 0;
                    if (opd2101_venus_mmu_map(memory, 0, need, &iova, &mapBytes) != 0) {
                        r = Enomem;
                    } else {
                        slot.iova = iova;
                        slot.mapBytes = mapBytes;
                        slot.memory = memory;
                        slot.mapped = true;
                    }
                }
                if (!r) {
                    slot.user = b->plane.m;
                    slot.length = need;
                    if (input) {
                        if (b->plane.bytesused > 0u && b->plane.bytesused <= need) {
                            const uint32_t flushLen = (b->plane.bytesused < 65536u) ? b->plane.bytesused : 65536u;
                            if (IOMemoryMap *km = memory->map()) {
                                if (void *va = reinterpret_cast<void *>(km->getVirtualAddress())) {
                                    opd2101_venus_clean_cache(va, flushLen);
                                }
                                km->release();
                            }
                        }
                        if (!m->inputOn || b->plane.bytesused > need) r = Einval;
                        else if (hfiEtb(m->id, b->index, slot.iova, need, b->plane.bytesused, 0u,
                                        static_cast<uint64_t>(b->sec), HFI_BUFFERFLAG_STARTTIME) != 0) r = Eio;
                        else { slot.queued = true; iris_media_stats[9] = iris_media_stats[9] + 1; }
                    } else if (!m->outputOn) {
                        slot.queued = true;
                    } else if (hfiFtb(m->id, b->index, slot.iova, need) != 0) r = Eio;
                    else { slot.queued = true; iris_media_stats[10] = iris_media_stats[10] + 1; }
                }
            }
        }
    }
    IOLockUnlock(l);
    return -r;
}

static void venusSelftestThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 venus-test");
    if (!opd2101_venus_hfi_ready()) {
        IOLog("[OPD2101 venus.test] refused: run video.pas + video.hfi first\n");
        return;
    }
    uint32_t sid = 0;
    int rc = iris_media_open(IrisMediaDecoder, &sid);
    IOLog("[OPD2101 venus.test] open rc=%d sid=%u\n", rc, sid);
    if (rc != 0) return;

    V4l2Format fmt = {};
    fmt.type = TypeOutputMplane;
    fmt.width = 160;
    fmt.height = 128;
    fmt.pixelformat = FourccH264;
    rc = iris_media_ioctl(IrisMediaDecoder, sid, IocSFmt, &fmt, sizeof(fmt), sizeof(fmt));
    IOLog("[OPD2101 venus.test] S_FMT rc=%d inSize=%u\n", rc, fmt.planes[0].sizeimage);
    IOSleep(200);

    uint32_t req[5] = {2u, TypeOutputMplane, MemoryUserPtr, 0u, 0u};
    rc = iris_media_ioctl(IrisMediaDecoder, sid, IocReqbufs, req, sizeof(req), sizeof(req));
    uint32_t stype = TypeOutputMplane;
    rc = iris_media_ioctl(IrisMediaDecoder, sid, IocStreamon, &stype, 4u, 4u);
    IOLog("[OPD2101 venus.test] STREAMON(OUT) rc=%d\n", rc);
    IOSleep(200);

    // Standard minimal Annex-B H.264 SPS + PPS + IDR (Baseline 160x128)
    static const uint8_t kSpsPps[] = {
        0x00,0x00,0x00,0x01,0x67,0x42,0xc0,0x0d,0xd9,0x02,0x84,0x4f,0x80,
        0x00,0x00,0x00,0x01,0x68,0xce,0x3c,0x80,
        0x00,0x00,0x00,0x01,0x65,0x88,0x84,0x00,0x2f,0xf8,0x00,0x00,0x03,0x00,0x00,0x03,0x00,0x00,0x03,0x00,0x00,0x80
    };
    const uint32_t sz = fmt.planes[0].sizeimage ? fmt.planes[0].sizeimage : 0x100000u;
    // Never request large kIOMemoryPhysicallyContiguous buffers on SM8250 (hangs vm_page_find_contiguous);
    // Stage-1 SMMU maps scattered 4 KiB pages natively.
    IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPageable), sz, 4096u);
    IOBufferMemoryDescriptor *capBuf = nullptr;
    if (buf && buf->prepare() == kIOReturnSuccess) {
        buf->writeBytes(0, kSpsPps, sizeof(kSpsPps));
        if (void *va = buf->getBytesNoCopy()) {
            opd2101_venus_clean_cache(va, 4096u);
        }
        V4l2Buffer vb = {};
        vb.index = 0;
        vb.type = TypeOutputMplane;
        vb.memory = MemoryUserPtr;
        vb.length = 1;
        vb.plane.bytesused = sizeof(kSpsPps);
        vb.plane.length = sz;
        vb.plane.m = 0x1000ULL;
        rc = iris_media_qbuf(IrisMediaDecoder, sid, &vb, buf);
        IOLog("[OPD2101 venus.test] QBUF(SPS+PPS) rc=%d\n", rc);

        IOLog("[OPD2101 venus.test] waiting SEQ_CHANGED...\n");
        bool haveInfo = false;
        uint32_t outW = 0, outH = 0, outSize = 0, minOut = 0;
        for (unsigned i = 0; i < 16u; ++i) {
            IOSleep(50);
            IOLockLock(ensureLock());
            Session *m = findSession(sid);
            if (m && m->haveInfo) {
                haveInfo = true;
                outW = m->outWidth;
                outH = m->outHeight;
                outSize = m->outSize;
                minOut = m->minOutCount;
                IOLockUnlock(ensureLock());
                break;
            }
            IOLockUnlock(ensureLock());
        }
        IOLog("[OPD2101 venus.test] wait done haveInfo=%d\n", haveInfo ? 1 : 0);

        if (haveInfo && outSize > 0) {
            V4l2Format cfmt = {};
            cfmt.type = TypeCaptureMplane;
            int grc = iris_media_ioctl(IrisMediaDecoder, sid, IocGFmt, &cfmt, sizeof(cfmt), sizeof(cfmt));
            uint32_t creq[5] = {minOut ? minOut : 6u, TypeCaptureMplane, MemoryUserPtr, 0u, 0u};
            int rrc = iris_media_ioctl(IrisMediaDecoder, sid, IocReqbufs, creq, sizeof(creq), sizeof(creq));
            capBuf = IOBufferMemoryDescriptor::inTaskWithOptions(
                kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPageable),
                cfmt.planes[0].sizeimage ? cfmt.planes[0].sizeimage : outSize, 4096u);
            int qrc = -12, src = -1;
            if (capBuf && capBuf->prepare() == kIOReturnSuccess) {
                V4l2Buffer cb = {};
                cb.index = 0;
                cb.type = TypeCaptureMplane;
                cb.memory = MemoryUserPtr;
                cb.length = 1;
                cb.plane.length = cfmt.planes[0].sizeimage ? cfmt.planes[0].sizeimage : outSize;
                cb.plane.m = 0x2000ULL;
                qrc = iris_media_qbuf(IrisMediaDecoder, sid, &cb, capBuf);
                uint32_t ctype = TypeCaptureMplane;
                src = iris_media_ioctl(IrisMediaDecoder, sid, IocStreamon, &ctype, 4u, 4u);
                IOSleep(300);
            }
            IOLog("[OPD2101 venus.test] CAP(%ux%u,sz=%u) G_FMT=%d REQBUFS=%d(%u) QBUF=%d STREAMON=%d fbd=%u\n",
                  outW, outH, outSize, grc, rrc, creq[0], qrc, src, iris_media_stats[11]);
        }

        IOLockLock(ensureLock());
        Session *m = findSession(sid);
        if (m) {
            IOLog("[OPD2101 venus.test] state init=(%d,%u) load=(%d,%u) start=(%d,%u) info=%d(%ux%u) stats=(in=%u,out=%u,ev=%u,err=%u,d1=0x%x)\n",
                  m->initDone, m->initErr, m->loadDone, m->loadErr, m->startDone, m->startErr,
                  m->haveInfo, m->outWidth, m->outHeight,
                  iris_media_stats[9], iris_media_stats[10], iris_media_stats[2], iris_media_stats[4], iris_media_stats[5]);
        }
        IOLockUnlock(ensureLock());
        // Stop firmware session and unmap SMMU before releasing backing memory descriptors.
        (void)iris_media_close(IrisMediaDecoder, sid);
        sid = 0;
        if (capBuf) {
            capBuf->complete();
            capBuf->release();
        }
        buf->complete();
        buf->release();
    } else if (buf) {
        buf->release();
    }
    if (sid) (void)iris_media_close(IrisMediaDecoder, sid);

    // Multi-session test: open sid2 and verify SESSION_INIT_DONE err=0
    uint32_t sid2 = 0;
    int rc2 = iris_media_open(IrisMediaDecoder, &sid2);
    if (rc2 == 0 && sid2 != 0) {
        V4l2Format fmt2 = {};
        fmt2.type = TypeOutputMplane;
        fmt2.width = 160;
        fmt2.height = 128;
        fmt2.pixelformat = FourccH264;
        int src2 = iris_media_ioctl(IrisMediaDecoder, sid2, IocSFmt, &fmt2, sizeof(fmt2), sizeof(fmt2));
        IOSleep(100);
        IOLockLock(ensureLock());
        Session *m2 = findSession(sid2);
        if (m2) {
            IOLog("[OPD2101 venus.test] sid2=%u S_FMT=%d init=(%d,%u)\n",
                  sid2, src2, m2->initDone, m2->initErr);
        }
        IOLockUnlock(ensureLock());
        (void)iris_media_close(IrisMediaDecoder, sid2);
    } else {
        IOLog("[OPD2101 venus.test] sid2 open rc=%d\n", rc2);
    }
    IOLog("[OPD2101 venus.test] done\n");
}

extern "C" void opd2101_venus_selftest(void) {
    thread_t th = nullptr;
    if (kernel_thread_start(venusSelftestThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    }
}

// Full IrisMedia snapshot for COM5 "iris" command: 14 counters + per-session state/queued counts.
// Returns byte count written (excluding NUL), or 0 on bad args.
extern "C" int opd2101_iris_snapshot(char *out, size_t cap) {
    if (!out || cap < 128u) return 0;
    IOLock *l = ensureLock();
    IOLockLock(l);
    size_t off = 0;
    #define IRIS_APPEND(...) do { \
        if (off < cap) { \
            const int _n = snprintf(out + off, cap - off, __VA_ARGS__); \
            if (_n > 0) off += (static_cast<size_t>(_n) < cap - off ? static_cast<size_t>(_n) : (cap - off - 1u)); \
        } \
    } while (0)
    IRIS_APPEND("[usb] IRIS stats: %u %u %u %u %u %u %u %u %u %u %u %u %u %u\r\n",
                iris_media_stats[0], iris_media_stats[1], iris_media_stats[2], iris_media_stats[3],
                iris_media_stats[4], iris_media_stats[5], iris_media_stats[6], iris_media_stats[7],
                iris_media_stats[8], iris_media_stats[9], iris_media_stats[10], iris_media_stats[11],
                iris_media_stats[12], iris_media_stats[13]);
    for (unsigned i = 0; i < MaxSessions; ++i) {
        if (!gSessions || !gSessions[i].used) continue;
        const Session &m = gSessions[i];
        unsigned qin = 0, qout = 0;
        for (unsigned j = 0; j < MaxInputs; ++j) if (m.in[j].queued) qin++;
        for (unsigned j = 0; j < MaxCaptures; ++j) if (m.out[j].queued) qout++;
        IRIS_APPEND("[usb] IRIS s%u: id=%u op=%d fail=%d init=(%d,%u) ld=(%d,%u) st=(%d,%u) info=%d(%ux%u) buf=%u/%u q=%u/%u opened=%d\r\n",
                    i, m.id, m.opened ? 1 : 0, m.failed ? 1 : 0,
                    m.initDone ? 1 : 0, m.initErr, m.loadDone ? 1 : 0, m.loadErr, m.startDone ? 1 : 0, m.startErr,
                    m.haveInfo ? 1 : 0, m.outWidth, m.outHeight, m.inCount, m.outCount, qin, qout,
                    m.opened ? 1 : 0);
    }
    IRIS_APPEND("[usb] IRIS close: last_sid=%u last_acks(F,S,R,E,A)=0x%x timeouts=%u leaked_bufs=%u\r\n",
                gLastCloseSid, gLastCloseAcks, gCloseTimeouts, gLeakRetained);
    #undef IRIS_APPEND
    IOLockUnlock(l);
    out[off < cap ? off : cap - 1u] = '\0';
    return static_cast<int>(off);
}


// ---- v139: multi-attempt decode experiment (no session close; fresh session per attempt) ----
namespace {
volatile uint32_t gTryBusy = 0;
volatile int gTryMask = 0;
volatile uint32_t gTryStage = 0;
char gTryResult[512] = {};

// v152: per-property EVENT_NOTIFY watch — after each SET_PROPERTY, poll briefly to see
// whether an event (e.g. 0x2/0x1008 SESSION_ERROR) arrives right away, and remember which prop.
volatile uint32_t gTryPEvCount = 0, gTryPEvProp = 0, gTryPEvIdx = 0;
volatile uint32_t gTryPEvId = 0, gTryPEvD1 = 0, gTryPEvD2 = 0;

static void tryPropWatch(uint32_t propId, uint32_t idx, uint32_t before) {
    for (unsigned i = 0; i < 4u; ++i) {
        if (gEvLogHead != before) break;
        IOSleep(10);
    }
    if (gEvLogHead != before && gTryPEvCount == 0u) {
        const uint32_t e = before % 32u;
        gTryPEvProp = propId; gTryPEvIdx = idx;
        gTryPEvId = gEvLog[e][1]; gTryPEvD1 = gEvLog[e][2]; gTryPEvD2 = gEvLog[e][3];
        gTryPEvCount = 1u;
    }
}
#define TRY_PROP(idx, pid, call) do { const uint32_t _evb = gEvLogHead; call; tryPropWatch((pid), (idx), _evb); } while (0)

int hfiSetPropMulti(uint32_t sid, uint32_t propId, const uint32_t *vals, unsigned n) {
    uint32_t pkt[24] = {};
    if (n > 16u) n = 16u;
    const uint32_t dwords = 5u + n;
    pkt[0] = dwords * 4u;
    pkt[1] = HFI_CMD_SESSION_SET_PROPERTY;
    pkt[2] = sid;
    pkt[3] = 1u;
    pkt[4] = propId;
    for (unsigned i = 0; i < n; ++i) pkt[5 + i] = vals[i];
    return opd2101_venus_send_cmd(pkt, dwords * 4u);
}

void irisTryThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "opd2101 iris-try");
    const uint32_t origScr0 = opd2101_venus_smmu_gfie_mask();
    gTryStage = 1u;
    gTryPEvCount = 0; gTryPEvProp = 0; gTryPEvIdx = 0; gTryPEvId = 0; gTryPEvD1 = 0; gTryPEvD2 = 0;
    opd2101_venus_msg_rxreq((gTryMask & 0x8) ? 1 : 0);
    const uint32_t evStart = gEvLogHead;
    uint32_t sid = 0;
    const int openRc = iris_media_open(IrisMediaDecoder, &sid);
    if (openRc != 0 || !sid) {
        snprintf(gTryResult, sizeof(gTryResult), "open failed rc=%d", openRc);
        opd2101_venus_smmu_gfie_restore(origScr0, nullptr, nullptr, nullptr, nullptr, nullptr);
        opd2101_venus_msg_rxreq(0);
        __atomic_store_n(&gTryBusy, 0u, __ATOMIC_RELEASE);
        return;
    }
    Session *m = findSession(sid);
    if (!m) {
        snprintf(gTryResult, sizeof(gTryResult), "no session slot after open");
        opd2101_venus_smmu_gfie_restore(origScr0, nullptr, nullptr, nullptr, nullptr, nullptr);
        opd2101_venus_msg_rxreq(0);
        __atomic_store_n(&gTryBusy, 0u, __ATOMIC_RELEASE);
        return;
    }
    m->width = 160u;
    m->height = 128u;
    m->codec = HFI_VIDEO_CODEC_H264;

    const uint32_t initPkt[5] = {20u, HFI_CMD_SYS_SESSION_INIT, sid, HFI_SESSION_TYPE_DEC, HFI_VIDEO_CODEC_H264};
    const int initWr = opd2101_venus_send_cmd(initPkt, sizeof(initPkt));
    m->opened = true;
    for (unsigned i = 0; i < 200u && !m->initDone; ++i) IOSleep(5);
    const bool initDone = m->initDone;
    const uint32_t initErr = m->initErr;
    gTryStage = 2u;

    const bool useBig = (gTryMask & 0x200) != 0;
    const uint32_t initW = useBig ? 320u : 160u;
    const uint32_t initH = useBig ? 240u : 128u;
    const uint32_t out2W = useBig ? 384u : 256u;
    const uint32_t out2H = useBig ? 256u : 128u;
    // v154: mainline two-stage decode; skip 0x100300b by default (bit 0x400 re-enables it for A/B).
    const uint32_t tmk = static_cast<uint32_t>(gTryMask);
    if (!(tmk & 0x10000)) TRY_PROP(0, HFI_PROPERTY_PARAM_FRAME_SIZE, hfiSetFrameSize(sid, HFI_BUFFER_INPUT, initW, initH));
    if (!(tmk & 0x40000)) TRY_PROP(1, HFI_PROPERTY_CONFIG_VIDEOCORES_USAGE, hfiSetPropU32(sid, HFI_PROPERTY_CONFIG_VIDEOCORES_USAGE, 1u));
    if (tmk & 0x400)      TRY_PROP(2, HFI_PROPERTY_PARAM_VDEC_ENABLE_SUFFICIENT_SEQCHANGE_EVENT, hfiSetPropU32(sid, HFI_PROPERTY_PARAM_VDEC_ENABLE_SUFFICIENT_SEQCHANGE_EVENT, 1u));
    if (!(tmk & 0x800))   TRY_PROP(3, HFI_PROPERTY_PARAM_WORK_ROUTE, hfiSetPropU32(sid, HFI_PROPERTY_PARAM_WORK_ROUTE, (tmk & 0x20) ? 1u : 4u));
    if (!(tmk & 0x1000))  TRY_PROP(4, HFI_PROPERTY_PARAM_WORK_MODE, hfiSetPropU32(sid, HFI_PROPERTY_PARAM_WORK_MODE, (tmk & 0x40) ? 2u : 1u));
    if (!(tmk & 0x2000))  TRY_PROP(5, HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT, hfiSetPropPair(sid, HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT, HFI_BUFFER_OUTPUT2, HFI_COLOR_FORMAT_NV12));
    if (!(tmk & 0x4000))  TRY_PROP(6, HFI_PROPERTY_PARAM_UNCOMPRESSED_PLANE_ACTUAL_CONSTRAINTS_INFO, hfiSetFormatConstraints(sid));
    if (!(tmk & 0x8000))  TRY_PROP(7, HFI_PROPERTY_PARAM_VDEC_MULTI_STREAM, hfiSetMultiStream(sid, HFI_BUFFER_OUTPUT, 0u));
    if (!(tmk & 0x8000))  TRY_PROP(8, HFI_PROPERTY_PARAM_VDEC_MULTI_STREAM, hfiSetMultiStream(sid, HFI_BUFFER_OUTPUT2, 1u));
    if (!(tmk & 0x2000))  TRY_PROP(9, HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT, hfiSetPropPair(sid, HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT, HFI_BUFFER_OUTPUT, HFI_COLOR_FORMAT_NV12_UBWC));
    if (!(tmk & 0x10000)) TRY_PROP(10, HFI_PROPERTY_PARAM_FRAME_SIZE, hfiSetFrameSize(sid, HFI_BUFFER_OUTPUT2, out2W, out2H));
    if (!(tmk & 0x20000)) TRY_PROP(11, HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL, hfiSetBufCount(sid, HFI_BUFFER_INPUT, 2u));
    if (!(tmk & 0x20000)) TRY_PROP(12, HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL, hfiSetBufCount(sid, HFI_BUFFER_OUTPUT, 8u));
    if (!(tmk & 0x20000)) TRY_PROP(13, HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL, hfiSetBufCount(sid, HFI_BUFFER_OUTPUT2, 8u));

    m->bufReqDone = false;
    m->bufReqCount = 0;
    (void)hfiGetBufReq(sid);
    for (unsigned i = 0; i < 100u && !m->bufReqDone; ++i) IOSleep(5);

    uint32_t outSz = 0, out2Sz = 0;
    gTryStage = 3u;
    for (uint32_t i = 0; i < m->bufReqCount; ++i) {
        if (m->bufReqs[i].type == HFI_BUFFER_OUTPUT) outSz = m->bufReqs[i].size;
        if (m->bufReqs[i].type == HFI_BUFFER_OUTPUT2) out2Sz = m->bufReqs[i].size;
    }
    if (!(gTryMask & 0x2)) {
        if (out2Sz) (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL, HFI_BUFFER_OUTPUT2, out2Sz);
        if (outSz) (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL, HFI_BUFFER_OUTPUT, outSz);
    }

    gTryStage = 3u;
    for (uint32_t i = 0; i < m->bufReqCount; ++i) {
        const BufReqEntry req = m->bufReqs[i];
        if (req.type < HFI_BUFFER_INTERNAL_PERSIST || req.type > HFI_BUFFER_INTERNAL_SCRATCH_2) continue;
        if (!req.size || m->intBufCount >= MaxIntBufs) continue;
        const uint32_t cnt = req.countActual ? req.countActual : 1u;
        const uint32_t allocSz = alignUp(req.size, 4096u);
        for (uint32_t k = 0; k < cnt && m->intBufCount < MaxIntBufs; ++k) {
            IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithOptions(
                kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPageable), allocSz, 4096u);
            uint32_t iova = 0, mapBytes = 0;
            bool ok = false;
            if (d && d->prepare() == kIOReturnSuccess && opd2101_venus_mmu_map(d, 0, allocSz, &iova, &mapBytes) == 0) ok = true;
            if (ok) {
                m->intBufs[m->intBufCount++] = {d, iova, mapBytes, req.type, req.size};
                (void)hfiSetIntBuffer(sid, req.type, req.size, iova);
            } else if (d) {
                d->release();
            }
        }
    }

    gTryStage = 4u;
    m->loadDone = false; m->loadErr = 0;
    (void)hfiSessionSimpleCmd(sid, HFI_CMD_SESSION_LOAD_RESOURCES);
    for (unsigned i = 0; i < 200u && !m->loadDone; ++i) IOSleep(5);
    const bool loadDone = m->loadDone;
    const uint32_t loadErr = m->loadErr;
    m->startDone = false; m->startErr = 0;
    (void)hfiSessionSimpleCmd(sid, HFI_CMD_SESSION_START);
    for (unsigned i = 0; i < 200u && !m->startDone; ++i) IOSleep(5);
    const bool startDone = m->startDone;
    const uint32_t startErr = m->startErr;

static const uint8_t kSpsPpsArr[] = {
    0x00,0x00,0x00,0x01,0x67,0x42,0xc0,0x14,0xda,0x0a,0x11,0xb0,0x11,0x00,0x00,0x03,
    0x00,0x01,0x00,0x00,0x03,0x00,0x3c,0x0f,0x14,0x2a,0xa0,0x00,0x00,0x00,0x01,0x68,
    0xce,0x0f,0x2c,0x80,
};
static const uint8_t kIdrArr[] = {
    0x00,0x00,0x00,0x01,0x65,0x88,0x84,0x0b,0xf2,0x62,0x80,0x00,0xab,0xcf,0xc3,0xff,
    0xe0,0xc0,0x13,0x45,0x00,0x02,0xdf,0x80,0x0f,0xf5,0xa5,0xb1,0xb8,0x67,0x57,0x40,
    0x49,0x00,0x30,0x81,0x60,0xa0,0x14,0x24,0x2c,0x62,0x42,0xc0,0x08,0xe5,0x19,0xc6,
    0x07,0x08,0x3b,0x18,0x38,0x41,0xd8,0x00,0x0f,0x9b,0xa2,0x28,0xc0,0x35,0x19,0xdd,
    0x7e,0xe4,0x44,0xe3,0xcb,0x1b,0xe0,0x05,0xde,0x96,0x86,0xe6,0x17,0x74,0x08,0xf0,
    0x01,0x63,0xc3,0x80,0xe9,0x18,0x81,0x09,0xe1,0xc2,0x43,0x05,0x0e,0x08,0x00,0x04,
    0x05,0x07,0x16,0xe8,0x13,0x19,0xb0,0xc0,0xfa,0xca,0xc6,0xe0,0xa9,0x07,0xcd,0xf1,
    0xdb,0x0c,0x18,0x01,0x1e,0x24,0x8a,0x75,0x21,0x03,0x29,0x13,0x2b,0xc3,0x70,0x3b,
    0x72,0xf1,0x12,0x44,0x32,0x10,0x80,0x18,0xcc,0x07,0x00,0x02,0xc0,0xe7,0x0b,0x4c,
    0x0c,0x8c,0x68,0x60,0x41,0x9f,0x0c,0x40,0x2c,0x44,0x02,0xc0,0x60,0xe0,0x83,0x31,
    0x07,0x04,0x19,0x81,0x10,0x4e,0x28,0x06,0x35,0x42,0x09,0x21,0x18,0xa0,0x00,0x30,
    0xa5,0x1c,0x00,0x05,0xb7,0x63,0x80,0x00,0x87,0xd7,0xc3,0xff,0xe0,0xac,0x13,0x45,
    0x00,0x02,0xfc,0x40,0x41,0xa2,0x00,0x01,0x60,0x00,0x10,0x0d,0x88,0x05,0x8c,0x40,
    0x2c,0x41,0xc1,0x06,0x63,0x07,0x04,0x19,0x8f,0x0e,0x61,0xf5,0x8c,0x74,0x08,0x17,
    0x33,0x64,0x3b,0x99,0xb3,0xfc,0xf0,0x00,0x29,0x80,0x11,0x31,0x54,0x2e,0x53,0xd6,
    0x7f,0x60,0x0c,0x4d,0xdf,0x8f,0x8f,0x5a,0x85,0xe1,0x08,0x01,0x03,0x87,0x04,0x00,
    0x02,0x02,0x00,0x28,0x58,0xa0,0x02,0xad,0x0d,0x82,0x25,0x1f,0x0d,0xd0,0xe4,0xc3,
    0x7b,0x57,0xad,0xb0,0x01,0x6b,0x4b,0xc1,0x90,0x11,0x73,0xb6,0x2b,0xfc,0x5f,0x0f,
    0xcf,0x67,0x7d,0xe0,0x32,0xb5,0x91,0xcc,0x5d,0x53,0xfe,0x73,0x3f,0x82,0xfc,0x50,
    0x00,0x2d,0xfe,0x08,0xbe,0x07,0xe9,0x8e,0x14,0x0a,0x00,0x78,0x60,0x80,0x10,0x00,
    0x10,0x08,0x68,0x2f,0xc4,0x85,0x86,0xc4,0xb1,0x3a,0xc0,0x7c,0x2c,0x06,0x0e,0x10,
    0x76,0x24,0xb8,0x73,0x05,0xa3,0x4c,0xbf,0xc1,0x61,0x07,0x60,0x44,0x13,0x8a,0x00,
    0x06,0x63,0x40,0xa1,0x04,0x00,0x69,0x7f,0x90,0x95,0x99,0x83,0x09,0x20,0xa3,0x80,
    0x1f,0x69,0x68,0x6e,0x40,0xc7,0x46,0x02,0x73,0xf0,0x02,0x64,0xd0,0xfe,0x4b,0x5f,
    0x5d,0xd8,0xd8,0xf0,0x2f,0xc5,0x76,0x9e,0xb9,0x1f,0x7f,0x47,0xef,0x08,0x46,0x55,
    0x08,0x00,0x20,0xc3,0x30,0x01,0x18,0xca,0x65,0x8d,0xf1,0xde,0x19,0xe1,0x63,0xc0,
    0x05,0xef,0x88,0x44,0x53,0xa9,0x07,0x0b,0xc4,0x4d,0x10,0xc8,0x46,0x03,0x0a,0x7d,
    0x00,0x2b,0xce,0x07,0x14,0xf4,0xff,0xe0,0xf7,0x99,0xed,0x50,0x53,0x4f,0x4f,0x14,
    0xc1,0x52,0x6b,0xe6,0xb0,0xfc,0xf3,0xa7,0xe9,0x48,0xee,0x34,0x07,0xfe,0x60,0x4c,
    0xb5,0x81,0x0e,0xaf,0xf0,0x00,0xf8,0xa7,0x49,0x12,0x23,0x37,0xff,0x94,0x1c,0xf3,
    0x96,0x4e,0x06,0xff,0xfe,0xc8,0x06,0x01,0x08,0x84,0xa1,0x9a,0xbd,0x6d,0x9a,0x52,
    0xd5,0x0f,0x78,0x58,0x01,0x95,0xad,0x39,0x93,0x6b,0x63,0x7f,0x31,0x30,0xf4,0xdb,
    0x70,0x65,0x82,0x19,0x84,0xc1,0x5f,0xf6,0xb7,0xd9,0x8a,0x14,0x05,0x50,0x02,0x96,
    0x9f,0x2f,0x6b,0xbb,0x81,0xbe,0x2b,0x35,0x8b,0x65,0x8f,0x7d,0xa0,0x57,0x5e,0xff,
    0xfe,0xef,0x80,0x21,0x46,0x45,0x6f,0x6f,0xa0,0xc6,0x33,0x98,0x00,0x06,0x00,0x82,
    0x2a,0x99,0x7f,0xec,0xfb,0x33,0xed,0x3d,0x3d,0x41,0x2d,0x3d,0x3d,0x3f,0xf0,0xfe,
    0x50,0x61,0xf0,0x4d,0xd5,0x7b,0xd2,0x81,0xe2,0x91,0xf6,0x13,0x20,0x00,0x14,0x7e,
    0xf3,0xbc,0xdb,0xdf,0xe7,0x84,0xad,0x65,0xda,0x37,0xd7,0x73,0xfc,0x00,0x29,0x4a,
    0xa8,0x4a,0xbb,0xe6,0xff,0xe9,0x00,0x40,0x5e,0x41,0xf6,0xb7,0xc3,0xc2,0x91,0x58,
    0x85,0x23,0x3a,0xef,0xbc,0x05,0xa4,0xaf,0x2d,0xae,0x1b,0xfc,0x18,0x31,0x5e,0x99,
    0x69,0xe9,0xea,0x09,0xe9,0xe9,0xe9,0xf8,0xfd,0x03,0xf9,0x20,0xa8,0x00,0x8a,0x71,
    0xc2,0x6e,0xf0,0xdd,0xad,0xac,0x39,0x20,0xc5,0xb2,0x59,0x81,0xd8,0xa8,0xe8,0x3e,
    0x00,0x10,0x94,0x6d,0x99,0xe3,0x55,0x66,0xf8,0x01,0x14,0xa1,0xc2,0x39,0x1d,0xcd,
    0xda,0xf8,0x27,0x00,0x22,0x94,0x38,0x47,0x23,0xb9,0xbb,0x40,0x75,0x04,0x14,0x10,
    0xe3,0x41,0xa3,0x2b,0xeb,0x32,0x07,0x20,0x12,0xa8,0x16,0x45,0x89,0x34,0x8b,0x19,
    0xe3,0xc6,0x9f,0x1f,0xe1,0xec,0x38,0x08,0xc5,0xa6,0x43,0x01,0x17,0xce,0xe9,0xfd,
    0xfe,0xff,0xff,0xc7,0x04,0x3c,0x0e,0x04,0x05,0xe4,0x1a,0x65,0xa7,0xa7,0xa8,0x27,
    0xa7,0xa7,0xa7,0xc2,0x19,0x70,0x48,0x77,0x05,0x41,0x00,0x58,0xdc,0xae,0x50,0x4a,
    0x37,0x6b,0xff,0x08,0x02,0xc6,0xee,0xe5,0x04,0x30,0xdd,0xaf,0x18,0x02,0xb3,0x08,
    0x5a,0x21,0xa0,0x6f,0x85,0x3c,0x84,0x0b,0x8f,0x43,0x98,0xdf,0xff,0xf1,0xda,0x06,
    0x00,0x45,0x28,0x70,0x8e,0x47,0x53,0x76,0xba,0x29,0x03,0x76,0x12,0x0f,0x1b,0x12,
    0x74,0x67,0xb0,0x72,0x01,0xe8,0x03,0x96,0x3c,0x56,0xd2,0xff,0xff,0xc1,0x07,0xf0,
    0x1c,0x04,0x62,0xdc,0x99,0xf4,0xa7,0xe9,0x48,0x52,0x00,0x4d,0xa5,0xd9,0xe9,0x58,
    0xdb,0xe0,0xf7,0xad,0xce,0xeb,0xbf,0xe7,0xf8,0x00,0x4e,0x9d,0x4f,0xcf,0x6f,0xff,
    0xff,0xb4,0xa3,0x6a,0xfb,0x8d,0xff,0xe9,0x3d,0x3c,0xcf,0x78,0xa8,0x5e,0x55,0x38,
    0x31,0x52,0xd5,0x4b,0xcd,0xa3,0x52,0xc5,0x3c,0xc8,0xab,0x2b,0x72,0xca,0xdc,0xbd,
    0x54,0xb5,0x52,0xcc,0xc2,0xda,0xa7,0xff,0xff,0xd8,0x2a,0x89,0xe3,0xbb,0x58,0x95,
    0x8f,0xfb,0x5b,0xd8,0xd8,0xbd,0x84,0xf0,0x03,0xf3,0x3a,0xc8,0x89,0xa6,0x3f,0xc8,
    0x0b,0x49,0x5e,0x5b,0x5c,0x67,0xf0,0x01,0x2f,0x29,0xf2,0x6f,0xff,0xb2,0x0c,0x17,
    0x0e,0xf9,0xa4,0xb7,0xfa,0xdb,0xf1,0x0f,0x84,0x3f,0x0d,0x09,0x12,0x00,0x07,0xb8,
    0x93,0xf8,0x9f,0x7c,0xfc,0x40,0x08,0x00,0x08,0x02,0xc1,0xc0,0x02,0x00,0x02,0x04,
    0xd5,0x55,0x51,0x71,0x71,0x71,0x7c,0x30,0xff,0xe8,0x35,0x12,0x78,0x9f,0xc4,0x9f,
    0xc1,0x80,0x81,0xe2,0x00,0x04,0x03,0xd4,0x61,0x56,0x45,0xc2,0xf5,0x17,0x2f,0xff,
    0xff,0xa0,0xd1,0x44,0x3c,0xbf,0x2f,0x10,0xfc,0x40,0x43,0x40,0xa0,0x00,0x2c,0x00,
    0x0b,0x65,0x31,0x1d,0x55,0xaa,0x71,0xe0,0x65,0x15,0x07,0x9e,0x4c,0x57,0xff,0xfe,
    0x81,0x5c,0xbc,0x43,0xf1,0x00,0x04,0x1a,0x0c,0x00,0x10,0x01,0x6e,0x28,0xec,0x51,
    0x96,0x6a,0x59,0xc5,0xa8,0x1d,0x18,0x32,0x01,0x00,0x00,0xb8,0x00,0x68,0x91,0xcb,
    0x19,0xe3,0xc5,0x19,0x63,0xfe,0x30,0xff,0xfa,0x0d,0x55,0x3c,0x40,0x3c,0x40,0x3f,
    0x0d,0x01,0x80,0x09,0x06,0x00,0x12,0x41,0xd7,0x9d,0x03,0xd7,0xba,0x03,0xd9,0xa9,
    0x16,0xd7,0x2c,0x71,0x47,0xff,0xff,0x41,0xa2,0x08,0x1e,0x20,0x7e,0x20,0x78,0x81,
    0xf8,0x80,0x08,0x1a,0x0e,0x00,0x20,0x13,0x6f,0x6e,0x2b,0x0f,0x8d,0x01,0x55,0x5c,
    0xab,0xf8,0xff,0xe8,0x34,0x51,0x58,0x9f,0xcd,0xcf,0xf1,0x03,0x20,0xe0,0x00,0x54,
    0x00,0x30,0xaa,0xaa,0x58,0xc3,0x00,0xd0,0x58,0xc9,0x85,0x7f,0x0f,0xfd,0x06,0xad,
    0x9b,0xe2,0x7d,0x71,0x02,0x16,0x0e,0x00,0x05,0x40,0x01,0x2b,0x2a,0x6c,0x2c,0x61,
    0xf1,0xa0,0x94,0x15,0x61,0x6a,0x2d,0x48,0x88,0x15,0x00,0x30,0x00,0x14,0x00,0x07,
    0x83,0xa0,0xa2,0x98,0x50,0xca,0x38,0xf3,0x8f,0xff,0x0c,0x03,0xff,0x86,0x88,0x03,
    0xc4,0x40,0x79,0x64,0x19,0x6f,0xd0,0x65,0x8a,0x6f,0x78,0x68,0x30,0x00,0x10,0x00,
    0x86,0x40,0x60,0x00,0x20,0x47,0x06,0xae,0x58,0x74,0xce,0x5f,0x81,0xc8,0x9a,0x58,
    0x79,0x14,0xbf,0x80,0xc0,0x0e,0x7f,0x0e,0x1a,0x22,0x0c,0xb0,0x39,0x11,0xbc,0xb7,
    0x2a,0x3c,0x13,0x55,0x18,0x1f,0xc1,0xf8,0x48,0x01,0x07,0x28,0x22,0x00,0xc5,0x02,
    0x02,0xeb,0x16,0x40,0x22,0x1a,0x66,0x75,0xfb,0x8f,0x0b,0x1e,0x19,0x16,0x0f,0x6a,
    0x00,0x13,0x79,0x19,0xe6,0x0a,0x85,0x23,0xf6,0x1c,0x20,0xec,0x07,0x00,0x30,0x00,
    0xcd,0x43,0xa2,0xaf,0xb8,0x4d,0x81,0xfa,0x38,0x19,0x20,0x0e,0x5a,0xee,0xc1,0x40,
    0x04,0x54,0xeb,0x60,0x47,0xbf,0xff,0x04,0xf6,0x25,0x8c,0x89,0x19,0x41,0x84,0x1c,
    0x14,0x04,0x00,0x02,0x01,0x21,0x02,0x55,0x32,0xfa,0x07,0x45,0xcf,0x00,0x03,0xad,
    0xf3,0x88,0xd1,0x40,0x57,0x95,0xf8,0x4e,0x22,0x7d,0x6e,0xf2,0x98,0xd1,0x66,0x5e,
    0x01,0xb0,0x80,0x00,0x41,0x4e,0x97,0xad,0x72,0xd6,0x98,0x09,0xc2,0xb9,0xf6,0x37,
    0x16,0xbf,0x02,0x70,0x8d,0xdf,0x40,0x30,0x0f,0xfd,0x06,0xa7,0xb7,0xab,0x40,0x64,
    0x41,0x65,0xb8,0x80,0xb4,0x40,0x00,0x2c,0x05,0xe2,0x01,0x63,0x88,0x90,0x1a,0x97,
    0xcb,0x0b,0x8b,0x00,0x56,0xa0,0x18,0x45,0x41,0x06,0x84,0x7f,0x0f,0xfa,0x0d,0x61,
    0xdd,0xd2,0x5c,0x89,0x8c,0x29,0x97,0xff,0xe1,0x80,0x7f,0xe8,0x34,0x70,0x1d,0x33,
    0x01,0x4b,0x72,0xa0,0xd7,0xf2,0x76,0x5b,0xc4,0x00,0x02,0x40,0x00,0x21,0x8a,0x84,
    0x40,0x00,0x40,0x21,0x07,0x00,0x08,0x31,0xd2,0xc3,0x80,0x04,0x08,0x22,0x5f,0x81,
    0xd6,0x72,0xc9,0xd9,0x7f,0x01,0xc0,0x3f,0xf4,0x1a,0x22,0x76,0x58,0x1d,0x33,0x72,
    0xde,0xfc,0x3d,0xe2,0x00,0x80,0x90,0x38,0x40,0x80,0x0b,0x38,0x16,0x31,0x00,0xb1,
    0x01,0x2d,0x8f,0xa2,0x03,0x76,0x88,0x09,0x8d,0x2c,0xb0,0x40,0x8c,0x70,0x0c,0x82,
    0xbe,0x4e,0x35,0x20,0x7d,0x96,0xf9,0xa9,0x17,0x00,0x85,0xea,0xfe,0xfb,0xc0,0xae,
    0x31,0x40,0x04,0x8a,0x6d,0x01,0xfe,0x24,0xdd,0x16,0xc1,0x1e,0x00,0x78,0x40,0x42,
    0x9e,0x38,0x20,0x00,0x10,0x07,0x01,0x01,0x22,0xd3,0xe8,0x04,0x23,0x04,0x87,0x72,
    0xb2,0x00,0x2c,0x6a,0x37,0x11,0x80,0x06,0x3e,0x75,0x78,0x37,0x80,0x0c,0x42,0x70,
    0x26,0x39,0x67,0x96,0x3c,0x7e,0x59,0x02,0x71,0xc4,0x37,0x49,0xe4,0x01,0x02,0xfe,
    0x40,0xd4,0x04,0x7a,0xfd,0xbf,0x05,0xd9,0x19,0xd4,0x26,0x18,0x1f,0x84,0xff,0x05,
    0xc4,0x05,0x2d,0xb0,0xdc,0x00,0x30,0x20,0x02,0x03,0xc0,0x2c,0x03,0x25,0x2b,0x65,
    0x8e,0xfc,0x96,0x8b,0x20,0x39,0xe5,0x8d,0x2b,0x63,0xe7,0xf3,0x12,0x18,0x08,0xfd,
    0x15,0x85,0x1b,0x8f,0xda,0x26,0x00,0x3a,0x45,0x42,0x29,0x75,0x81,0x75,0xea,0x6b,
    0x69,0xaf,0xfc,0xe8,0x79,0xf3,0xef,0xd6,0xdf,0x80,
};
static const uint8_t kPFrameArr[] = {
    0x00,0x00,0x00,0x01,0x41,0x9a,0x20,0x2b,0xc5,0x42,0x18,0xa3,0xbc,0x27,0xc4,0x02,
    0xa8,0xeb,0x47,0x5a,0xd1,0xf0,0xb4,0x47,0x88,0xa1,0x7d,0xc4,0x78,0x8a,0x2f,0x73,
    0x78,0xaa,0x27,0xf8,0x8a,0xbf,0x11,0xe2,0x3c,0x45,0x14,0xb7,0xf8,0x9c,0x9f,0x2f,
    0x89,0xe2,0x7f,0x13,0xaf,0x80,
};

    // Stage A (vdec_start_output): DO NOT queue DPB/OPB FTB before SEQ_CHANGED.
    gTryStage = 5u;
    auto allocAndLoad = [&](const uint8_t *data, uint32_t len, uint32_t *outIova, uint32_t *outMap) -> IOBufferMemoryDescriptor * {
        const uint32_t asz = alignUp(len < 4096u ? 4096u : len, 4096u);
        IOBufferMemoryDescriptor *b = IOBufferMemoryDescriptor::inTaskWithOptions(
            kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPageable), asz, 4096u);
        if (!b || b->prepare() != kIOReturnSuccess) { if (b) b->release(); return nullptr; }
        b->writeBytes(0, data, len);
        if (void *va = b->getBytesNoCopy()) opd2101_venus_clean_cache(va, asz);
        if (opd2101_venus_mmu_map(b, 0, asz, outIova, outMap) != 0) { b->complete(); b->release(); return nullptr; }
        return b;
    };
    uint32_t spIova = 0, spMap = 0, idrIova = 0, idrMap = 0, pIova = 0, pMap = 0;
    IOBufferMemoryDescriptor *spB = allocAndLoad(kSpsPpsArr, sizeof(kSpsPpsArr), &spIova, &spMap);
    IOBufferMemoryDescriptor *idrB = allocAndLoad(kIdrArr, sizeof(kIdrArr), &idrIova, &idrMap);
    IOBufferMemoryDescriptor *pB = allocAndLoad(kPFrameArr, sizeof(kPFrameArr), &pIova, &pMap);

    gTryStage = 6u;
    int etbRc = -1;
    const bool combinedAu = (gTryMask & 0x80) != 0;
    const bool inputOnly = (gTryMask & 0x100) != 0;
    IOBufferMemoryDescriptor *combB = nullptr;
    uint32_t combIova = 0, combMap = 0;
    if (combinedAu) {
        static uint8_t combData[sizeof(kSpsPpsArr) + sizeof(kIdrArr)];
        memcpy(combData, kSpsPpsArr, sizeof(kSpsPpsArr));
        memcpy(combData + sizeof(kSpsPpsArr), kIdrArr, sizeof(kIdrArr));
        combB = allocAndLoad(combData, sizeof(combData), &combIova, &combMap);
    }
    if (combinedAu && combB) {
        etbRc = hfiEtb(sid, 1u, combIova, 4096u, sizeof(kSpsPpsArr) + sizeof(kIdrArr), 0u, 0u, 0u);
    } else {
        if (spB) etbRc = hfiEtb(sid, 1u, spIova, 4096u, sizeof(kSpsPpsArr), 0u, 0u, 0u);
        IOSleep(30);
        if (idrB) etbRc = hfiEtb(sid, 2u, idrIova, 4096u, sizeof(kIdrArr), 0u, 33000u, 0u);
    }

    for (unsigned i = 0; i < 150u && !m->haveInfo; ++i) IOSleep(10);

    IOBufferMemoryDescriptor *dpbB[8] = {}, *opbB[8] = {};
    uint32_t dpbIova[8] = {}, dpbMap[8] = {}, opbIova[8] = {}, opbMap[8] = {};
    uint32_t dpbOk = 0, opbOk = 0;
    uint32_t relTotal = 0, relAck = 0, reallocOk = 0;
    uint32_t nOut = outSz, nOut2 = out2Sz;
    uint32_t opbSz = out2Sz ? alignUp(out2Sz, 4096u) : 73728u;
    uint32_t dpbSz = outSz ? alignUp(outSz, 4096u) : 73728u;

    if (!inputOnly && m->haveInfo) {
        // Stage B (vdec_start_capture -> reconfigure): exact mainline order, NO FRAME_SIZE(INPUT).
        gTryStage = 7u;
        IOLog("[OPD2101 iris] TRY stage=%u sid=%u\n", gTryStage, sid);
        const uint32_t newW = m->outWidth ? m->outWidth : out2W;
        const uint32_t newH = m->outHeight ? m->outHeight : out2H;
        (void)hfiSetPropU32(sid, HFI_PROPERTY_PARAM_WORK_MODE, 1u);
        (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT, HFI_BUFFER_OUTPUT2, HFI_COLOR_FORMAT_NV12);
        (void)hfiSetFormatConstraints(sid);
        (void)hfiSetMultiStream(sid, HFI_BUFFER_OUTPUT, 0u);
        (void)hfiSetMultiStream(sid, HFI_BUFFER_OUTPUT2, 1u);
        (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT, HFI_BUFFER_OUTPUT, HFI_COLOR_FORMAT_NV12_UBWC);
        (void)hfiSetFrameSize(sid, HFI_BUFFER_OUTPUT2, newW, newH);
        m->bufReqDone = false;
        m->bufReqCount = 0;
        (void)hfiGetBufReq(sid);
        for (unsigned i = 0; i < 100u && !m->bufReqDone; ++i) IOSleep(5);
        for (uint32_t i = 0; i < m->bufReqCount; ++i) {
            if (m->bufReqs[i].type == HFI_BUFFER_OUTPUT) nOut = m->bufReqs[i].size;
            if (m->bufReqs[i].type == HFI_BUFFER_OUTPUT2) nOut2 = m->bufReqs[i].size;
        }
        if (nOut2) (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL, HFI_BUFFER_OUTPUT2, nOut2);
        if (nOut) (void)hfiSetPropPair(sid, HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL, HFI_BUFFER_OUTPUT, nOut);
        (void)hfiSetBufCount(sid, HFI_BUFFER_INPUT, 2u);
        (void)hfiSetBufCount(sid, HFI_BUFFER_OUTPUT, 8u);
        (void)hfiSetBufCount(sid, HFI_BUFFER_OUTPUT2, 8u);
        if (tmk & 0x400000u) goto try_done;

        // Stage 8: intbufs_realloc — keep PERSIST/PERSIST_1, release & realloc SCRATCH*
        gTryStage = 8u;
        IOLog("[OPD2101 iris] TRY stage=%u sid=%u\n", gTryStage, sid);
        if (!(tmk & 0x100000) && m->bufReqDone) {
            IntBufEntry keep[MaxIntBufs] = {};
            uint32_t keepN = 0;
            const uint32_t oldN = m->intBufCount;
            for (uint32_t i = 0; i < oldN; ++i) {
                IntBufEntry e = m->intBufs[i];
                if (e.type == HFI_BUFFER_INTERNAL_PERSIST || e.type == HFI_BUFFER_INTERNAL_PERSIST_1) {
                    if (keepN < MaxIntBufs) keep[keepN++] = e;
                    continue;
                }
                ++relTotal;
                m->relBufDone = false;
                const int urc = hfiUnsetIntBuffer(sid, e.type, e.size, e.iova);
                bool acked = false;
                if (urc == 0) {
                    for (unsigned w = 0; w < 60u; ++w) {
                        if (m->relBufDone) { acked = true; break; }
                        IOSleep(5);
                    }
                }
                if (acked) {
                    ++relAck;
                    if (e.iova && e.mapBytes) opd2101_venus_mmu_unmap(e.iova, e.mapBytes);
                    if (e.desc) { e.desc->complete(); e.desc->release(); }
                }
            }
            memset(m->intBufs, 0, sizeof(m->intBufs));
            memcpy(m->intBufs, keep, sizeof(IntBufEntry) * keepN);
            m->intBufCount = keepN;
            for (uint32_t i = 0; i < m->bufReqCount; ++i) {
                const BufReqEntry req = m->bufReqs[i];
                if (req.type < HFI_BUFFER_INTERNAL_SCRATCH || req.type > HFI_BUFFER_INTERNAL_SCRATCH_2) continue;
                if (!req.size || m->intBufCount >= MaxIntBufs) continue;
                const uint32_t cnt = req.countActual ? req.countActual : 1u;
                const uint32_t allocSz = alignUp(req.size, 4096u);
                for (uint32_t k = 0; k < cnt && m->intBufCount < MaxIntBufs; ++k) {
                    IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithOptions(
                        kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPageable), allocSz, 4096u);
                    uint32_t iova = 0, mapBytes = 0;
                    bool ok = false;
                    if (d && d->prepare() == kIOReturnSuccess && opd2101_venus_mmu_map(d, 0, allocSz, &iova, &mapBytes) == 0) ok = true;
                    if (ok) {
                        m->intBufs[m->intBufCount++] = {d, iova, mapBytes, req.type, req.size};
                        if (hfiSetIntBuffer(sid, req.type, req.size, iova) == 0) ++reallocOk;
                    } else if (d) {
                        d->release();
                    }
                }
            }
        }
        if (tmk & 0x800000u) goto try_done;

        // Stage 9: allocate fresh 8xDPB + 8xOPB matching new BUFREQ sizes
        gTryStage = 9u;
        IOLog("[OPD2101 iris] TRY stage=%u sid=%u\n", gTryStage, sid);
        dpbSz = nOut ? alignUp(nOut, 4096u) : 73728u;
        opbSz = nOut2 ? alignUp(nOut2, 4096u) : 73728u;
        for (unsigned k = 0; k < 8u; ++k) {
            IOBufferMemoryDescriptor *db = IOBufferMemoryDescriptor::inTaskWithOptions(
                kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPageable), dpbSz, 4096u);
            if (db && db->prepare() == kIOReturnSuccess && opd2101_venus_mmu_map(db, 0, dpbSz, &dpbIova[k], &dpbMap[k]) == 0) {
                dpbB[k] = db;
            } else if (db) db->release();
            IOBufferMemoryDescriptor *ob = IOBufferMemoryDescriptor::inTaskWithOptions(
                kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPageable), opbSz, 4096u);
            if (ob && ob->prepare() == kIOReturnSuccess) {
                if (void *va = ob->getBytesNoCopy()) {
                    memset(va, 0x5A, opbSz);
                    opd2101_venus_clean_cache(va, opbSz);
                }
                if (opd2101_venus_mmu_map(ob, 0, opbSz, &opbIova[k], &opbMap[k]) == 0) opbB[k] = ob;
                else { ob->complete(); ob->release(); }
            } else if (ob) ob->release();
        }
        if (tmk & 0x1000000u) goto try_done;

        // Stage 10: SESSION_CONTINUE -> DPB(stream 0) -> OPB(stream 1)
        gTryStage = 10u;
        IOLog("[OPD2101 iris] TRY stage=%u sid=%u\n", gTryStage, sid);
        (void)hfiSessionSimpleCmd(sid, HFI_CMD_SESSION_CONTINUE);
        IOSleep(10);
        for (unsigned k = 0; k < 8u; ++k) {
            if (dpbB[k] && hfiFtbStream(sid, 0u, 200u + k, dpbIova[k], dpbSz) == 0) ++dpbOk;
        }
        for (unsigned k = 0; k < 8u; ++k) {
            if (opbB[k] && hfiFtbStream(sid, 1u, 100u + k, opbIova[k], opbSz) == 0) ++opbOk;
        }

        // Stage 11: feed P-frame + optional EOS to flush decoded output
        gTryStage = 11u;
        IOLog("[OPD2101 iris] TRY stage=%u sid=%u\n", gTryStage, sid);
        IOSleep(30);
        if (pB) (void)hfiEtb(sid, 3u, pIova, 4096u, sizeof(kPFrameArr), 0u, 66000u, 0u);
        if (!(tmk & 0x200000)) {
            IOSleep(30);
            (void)hfiEtb(sid, 4u, 0u, 0u, 0u, 0u, 0u, HFI_BUFFERFLAG_EOS);
        }
        IOSleep(1500);
    }

try_done:
    gTryStage = 12u;
    uint32_t pxChanged = 0, pxIdx = 0;
    uint8_t sample[8] = {};
    for (unsigned k = 0; k < 8u; ++k) {
        if (!opbB[k]) continue;
        if (void *va = opbB[k]->getBytesNoCopy()) {
            const uint8_t *bytes = static_cast<const uint8_t *>(va);
            opd2101_venus_clean_cache(bytes, opbSz);
            uint32_t chg = 0;
            for (uint32_t i = 0; i < opbSz; ++i) if (bytes[i] != 0x5Au) ++chg;
            if (chg > pxChanged) {
                pxChanged = chg;
                pxIdx = k;
                memcpy(sample, bytes, 8u);
            }
        }
    }
    (void)spB; (void)idrB; (void)pB; (void)combB;
    uint32_t gfsr = 0, synr0 = 0, synr1 = 0, cbFsr = 0, cbFar = 0;
    opd2101_venus_smmu_gfie_restore(origScr0, &gfsr, &synr0, &synr1, &cbFsr, &cbFar);

    uint32_t evCount = 0, evLastId = 0, evLastD1 = 0, evLastD2 = 0;
    for (uint32_t i = evStart; i < gEvLogHead; ++i) {
        const uint32_t idx = i % 32u;
        if (gEvLog[idx][0] != sid) continue;
        ++evCount;
        evLastId = gEvLog[idx][1]; evLastD1 = gEvLog[idx][2]; evLastD2 = gEvLog[idx][3];
    }
    snprintf(gTryResult, sizeof(gTryResult),
             "m=%x sid=%u init=(%d,%u) ld=(%d,%u) st=(%d,%u) info=%d(%ux%u) rb=%u/%u ra=%u "
             "etbRc=%d dpb=%u opb=%u px=%u@%u(%02x%02x%02x%02x) | evN=%u lastEv=0x%x/0x%x/0x%x "
             "ebd=%u dpbF=%u opbF=%u err=%u fsr=(0x%x,0x%x,0x%x) pEv=%u:%x@%u/%x/%x/%x",
             gTryMask, sid, initDone ? 1 : 0, initErr, loadDone ? 1 : 0, loadErr, startDone ? 1 : 0, startErr,
             m->haveInfo ? 1 : 0, m->outWidth, m->outHeight, relAck, relTotal, reallocOk,
             etbRc, dpbOk, opbOk, pxChanged, pxIdx, sample[0], sample[1], sample[2], sample[3],
             evCount, evLastId, evLastD1, evLastD2,
             iris_media_stats[3], iris_media_stats[7], iris_media_stats[11], iris_media_stats[12],
             gfsr, cbFsr, cbFar,
             gTryPEvCount, gTryPEvProp, gTryPEvIdx, gTryPEvId, gTryPEvD1, gTryPEvD2);
    IOLog("[OPD2101 iris] TRY %s\n", gTryResult);

    opd2101_venus_msg_rxreq(0);
    __atomic_store_n(&gTryBusy, 0u, __ATOMIC_RELEASE);
}
} // namespace

extern "C" int opd2101_video_try_async(int mask) {
    if (__atomic_exchange_n(&gTryBusy, 1u, __ATOMIC_ACQ_REL) != 0u) return -16;
    gTryMask = mask;
    gTryResult[0] = '\0';
    thread_t th = nullptr;
    if (kernel_thread_start(irisTryThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
        return 0;
    }
    __atomic_store_n(&gTryBusy, 0u, __ATOMIC_RELEASE);
    return -1;
}

extern "C" int opd2101_video_try_status(char *out, size_t cap) {
    if (!out || cap < 64u) return -1;
    const bool busy = __atomic_load_n(&gTryBusy, __ATOMIC_ACQUIRE) != 0u;
    if (busy) {
        snprintf(out, cap, "[usb] TRY busy mask=0x%x stage=%u\r\n", gTryMask, gTryStage);
    } else {
        snprintf(out, cap, "[usb] TRY done %s\r\n", gTryResult[0] ? gTryResult : "(none)");
    }
    return 0;
}

extern "C" int opd2101_iris_event_dump(char *out, size_t cap) {
    if (!out || cap < 64u) return -1;
    size_t off = 0;
    off += snprintf(out + off, cap - off, "[usb] EVLOG total=%u:", gEvLogHead);
    uint32_t start = (gEvLogHead > 12u) ? (gEvLogHead - 12u) : 0u;
    for (uint32_t i = start; i < gEvLogHead && off + 60u < cap; ++i) {
        const uint32_t idx = i % 32u;
        off += snprintf(out + off, cap - off, " [%u,%x,%x,%x]", gEvLog[idx][0], gEvLog[idx][1], gEvLog[idx][2], gEvLog[idx][3]);
    }
    snprintf(out + off, cap - off, "\r\n");
    return 0;
}


extern "C" int opd2101_iris_hex_dump(int startIdx, char *out, size_t cap) {
    // returns hex string of one entry by index (startIdx = entry ordinal from newest backwards, 0..63)
    if (!out || cap < 64u) return -1;
    const uint32_t head = gRawMsgHead;
    out[0] = '\0';
    if (startIdx < 0 || startIdx >= 64) {
        snprintf(out, cap, "TOTAL=%u", head);
        return 0;
    }
    if (head <= static_cast<uint32_t>(startIdx)) {
        snprintf(out, cap, "EMPTY total=%u", head);
        return 0;
    }
    const uint32_t seq = head - 1u - static_cast<uint32_t>(startIdx);
    const uint32_t ridx = seq % 64u;
    const uint32_t len = gRawMsgLen[ridx];
    size_t off = 0;
    off += snprintf(out + off, cap - off, "#%u len=%u :", seq, len);
    const unsigned words = (len < 96u ? len : 96u) / 4u;
    const uint32_t *w = reinterpret_cast<const uint32_t *>(gRawMsgRing[ridx]);
    for (unsigned i = 0; i < words && off + 20u < cap; ++i) {
        off += snprintf(out + off, cap - off, " %08x", w[i]);
    }
    snprintf(out + off, cap - off, "\r\n");
    return 0;
}


extern "C" void opd2101_iris_raw_dump(uint8_t *out, size_t cap) {
    // layout: [head:4][64 * (len:4 + 96B data)] = 4 + 64*100 = 6404 bytes
    if (!out || cap < 6404u) return;
    const uint32_t h = gRawMsgHead;
    memcpy(out, &h, 4u);
    for (unsigned i = 0; i < 64u; ++i) {
        memcpy(out + 4u + i * 100u, &gRawMsgLen[i], 4u);
        memcpy(out + 4u + i * 100u + 4u, gRawMsgRing[i], 96u);
    }
}
