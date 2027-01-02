#!/usr/bin/env python3
"""Patch UniXNU/AdrenoMetal NativeBridgeMetalFrontend.mm to support MTLTextureDescriptor.rotation.

Implements an IOSurface-backed logical shadow buffer in Objective-C++ so rotated
CAMetalLayer / WindowServer IOSurface textures (90/180/270 deg) present rotation=0
to the Rust/Turnip bridge (bypassing NativeMetalTexture.rs:73-75 refusal safely)
while preserving exact logical/physical coordinate semantics and cross-process
IOSurface seed coherence.

Rotation mapping matches UniXNU/NativeMetal commit f99ddcd (PR #95):
  mode 1 (90 CCW landscape-left):  P[lx, physW - 1 - ly] <-> L[ly, lx]
  mode 2 (180):                    P[physH - 1 - ly, physW - 1 - lx] <-> L[ly, lx]
  mode 3 (270 CCW / 90 CW right):  P[physH - 1 - lx, ly] <-> L[ly, lx]
"""
from __future__ import annotations

import sys
from pathlib import Path

MARKER = "OPD2101_ADRN_ROT_SHADOW_V3"

HELPER_BLOCK = r"""
// === OPD2101_ADRN_ROT_SHADOW_V3: MTLTextureDescriptor.rotation CPU shadow support ===
#include <chrono>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

static uint32_t opdRotBytesPerPixel(MTLPixelFormat fmt) {
 switch (fmt) {
  case MTLPixelFormatA8Unorm:
  case MTLPixelFormatR8Unorm:
  case MTLPixelFormatR8Snorm:
  case MTLPixelFormatR8Uint:
  case MTLPixelFormatR8Sint: return 1;
  case MTLPixelFormatR16Unorm:
  case MTLPixelFormatR16Snorm:
  case MTLPixelFormatR16Uint:
  case MTLPixelFormatR16Sint:
  case MTLPixelFormatR16Float:
  case MTLPixelFormatRG8Unorm:
  case MTLPixelFormatRG8Snorm:
  case MTLPixelFormatRG8Uint:
  case MTLPixelFormatRG8Sint: return 2;
  case MTLPixelFormatR32Uint:
  case MTLPixelFormatR32Sint:
  case MTLPixelFormatR32Float:
  case MTLPixelFormatRG16Unorm:
  case MTLPixelFormatRG16Snorm:
  case MTLPixelFormatRG16Uint:
  case MTLPixelFormatRG16Sint:
  case MTLPixelFormatRG16Float:
  case MTLPixelFormatRGBA8Unorm:
  case MTLPixelFormatRGBA8Unorm_sRGB:
  case MTLPixelFormatRGBA8Snorm:
  case MTLPixelFormatRGBA8Uint:
  case MTLPixelFormatRGBA8Sint:
  case MTLPixelFormatBGRA8Unorm:
  case MTLPixelFormatBGRA8Unorm_sRGB:
  case MTLPixelFormatRGB10A2Unorm:
  case MTLPixelFormatRGB10A2Uint:
  case MTLPixelFormatRG11B10Float:
  case MTLPixelFormatRGB9E5Float:
  case MTLPixelFormatBGR10A2Unorm:
  case MTLPixelFormatDepth32Float: return 4;
  case MTLPixelFormatRG32Uint:
  case MTLPixelFormatRG32Sint:
  case MTLPixelFormatRG32Float:
  case MTLPixelFormatRGBA16Unorm:
  case MTLPixelFormatRGBA16Snorm:
  case MTLPixelFormatRGBA16Uint:
  case MTLPixelFormatRGBA16Sint:
  case MTLPixelFormatRGBA16Float: return 8;
  case MTLPixelFormatRGBA32Uint:
  case MTLPixelFormatRGBA32Sint:
  case MTLPixelFormatRGBA32Float: return 16;
  default: return 0;
 }
}

static inline uint8_t opdResolveIosurfaceRotMode(NSUInteger rawRot,
                                                 size_t descW, size_t descH,
                                                 size_t surfW, size_t surfH) {
 if (!descW || !descH || !surfW || !surfH) return 0u;
 if (descW == surfH && descH == surfW && surfW != surfH) {
  if (rawRot == 1u || rawRot == 90u) return 1u;
  if (rawRot == 3u || rawRot == 270u || rawRot == 4u) return 3u;
  // Do NOT fabricate a 90 deg rotation when rawRot is 0 or 2 (and mode 2 would OOB on swapped dims).
  static std::atomic<uint32_t> zSwapLog{0};
  if (zSwapLog.fetch_add(1) < 8)
   NBLOG(@"native-metal: rot-bad-swap raw=%lu surf=%zux%zu desc=%zux%zu",
         (unsigned long)rawRot, surfW, surfH, descW, descH);
  return 0u;
 }
 if (descW == surfW && descH == surfH) {
  if (rawRot == 2u || rawRot == 180u) return 2u;
  if (surfW == surfH) {
   if (rawRot == 1u || rawRot == 90u) return 1u;
   if (rawRot == 3u || rawRot == 270u || rawRot == 4u) return 3u;
  }
 }
 return 0u;
}

static inline void opdRotMapLogToPhys(size_t lx, size_t ly,
                                      size_t physW, size_t physH,
                                      uint8_t rotMode,
                                      size_t *outPx, size_t *outPy) {
 switch (rotMode) {
  case 1u: *outPx = physW - 1u - ly; *outPy = lx; break;
  case 2u: *outPx = physW - 1u - lx; *outPy = physH - 1u - ly; break;
  case 3u: *outPx = ly; *outPy = physH - 1u - lx; break;
  default: *outPx = lx; *outPy = ly; break;
 }
}

#if defined(__aarch64__)
static inline uint32x4_t opdNeonRev4U32(uint32x4_t v) {
 uint32x4_t r = vrev64q_u32(v);
 return vextq_u32(r, r, 2);
}
static inline void opdNeonTranspose4x4U32(uint32x4_t r0, uint32x4_t r1,
                                           uint32x4_t r2, uint32x4_t r3,
                                           uint32x4_t *c0, uint32x4_t *c1,
                                           uint32x4_t *c2, uint32x4_t *c3) {
 uint32x4_t t0 = vtrn1q_u32(r0, r1);
 uint32x4_t t1 = vtrn2q_u32(r0, r1);
 uint32x4_t t2 = vtrn1q_u32(r2, r3);
 uint32x4_t t3 = vtrn2q_u32(r2, r3);
 *c0 = vreinterpretq_u32_u64(vtrn1q_u64(vreinterpretq_u64_u32(t0), vreinterpretq_u64_u32(t2)));
 *c1 = vreinterpretq_u32_u64(vtrn1q_u64(vreinterpretq_u64_u32(t1), vreinterpretq_u64_u32(t3)));
 *c2 = vreinterpretq_u32_u64(vtrn2q_u64(vreinterpretq_u64_u32(t0), vreinterpretq_u64_u32(t2)));
 *c3 = vreinterpretq_u32_u64(vtrn2q_u64(vreinterpretq_u64_u32(t1), vreinterpretq_u64_u32(t3)));
}
#endif

// Logical -> Physical (writeback after GPU renders logical shadow buffer)
static void opdRotWritebackPlane(const uint8_t *logBase, size_t logBpr,
                                 uint8_t *physBase, size_t physBpr,
                                 size_t logW, size_t logH,
                                 size_t physW, size_t physH,
                                 uint32_t bpp, uint8_t rotMode) {
 if (!logBase || !physBase || !logW || !logH || !physW || !physH || !bpp || !rotMode) return;
 if (bpp == 4u && (rotMode == 1u || rotMode == 3u)) {
  size_t ly = 0;
  for (; ly + 4u <= logH; ly += 4u) {
   size_t lx = 0;
   for (; lx + 4u <= logW; lx += 4u) {
#if defined(__aarch64__)
    const uint32_t *lr0 = (const uint32_t *)(logBase + (ly + 0u) * logBpr) + lx;
    const uint32_t *lr1 = (const uint32_t *)(logBase + (ly + 1u) * logBpr) + lx;
    const uint32_t *lr2 = (const uint32_t *)(logBase + (ly + 2u) * logBpr) + lx;
    const uint32_t *lr3 = (const uint32_t *)(logBase + (ly + 3u) * logBpr) + lx;
    uint32x4_t c0, c1, c2, c3;
    opdNeonTranspose4x4U32(vld1q_u32(lr0), vld1q_u32(lr1), vld1q_u32(lr2), vld1q_u32(lr3), &c0, &c1, &c2, &c3);
    if (rotMode == 1u) {
     const size_t px = physW - 4u - ly;
     vst1q_u32((uint32_t *)(physBase + (lx + 0u) * physBpr) + px, opdNeonRev4U32(c0));
     vst1q_u32((uint32_t *)(physBase + (lx + 1u) * physBpr) + px, opdNeonRev4U32(c1));
     vst1q_u32((uint32_t *)(physBase + (lx + 2u) * physBpr) + px, opdNeonRev4U32(c2));
     vst1q_u32((uint32_t *)(physBase + (lx + 3u) * physBpr) + px, opdNeonRev4U32(c3));
    } else {
     const size_t px = ly;
     const size_t py = physH - 1u - lx;
     vst1q_u32((uint32_t *)(physBase + (py - 0u) * physBpr) + px, c0);
     vst1q_u32((uint32_t *)(physBase + (py - 1u) * physBpr) + px, c1);
     vst1q_u32((uint32_t *)(physBase + (py - 2u) * physBpr) + px, c2);
     vst1q_u32((uint32_t *)(physBase + (py - 3u) * physBpr) + px, c3);
    }
#else
    for (size_t dy = 0; dy < 4u; ++dy)
     for (size_t dx = 0; dx < 4u; ++dx) {
      size_t px, py; opdRotMapLogToPhys(lx + dx, ly + dy, physW, physH, rotMode, &px, &py);
      *((uint32_t *)(physBase + py * physBpr) + px) = *((const uint32_t *)(logBase + (ly + dy) * logBpr) + (lx + dx));
     }
#endif
   }
   for (; lx < logW; ++lx) {
    for (size_t dy = 0; dy < 4u; ++dy) {
     size_t px, py; opdRotMapLogToPhys(lx, ly + dy, physW, physH, rotMode, &px, &py);
     *((uint32_t *)(physBase + py * physBpr) + px) = *((const uint32_t *)(logBase + (ly + dy) * logBpr) + lx);
    }
   }
  }
  for (; ly < logH; ++ly) {
   for (size_t lx = 0; lx < logW; ++lx) {
    size_t px, py; opdRotMapLogToPhys(lx, ly, physW, physH, rotMode, &px, &py);
    *((uint32_t *)(physBase + py * physBpr) + px) = *((const uint32_t *)(logBase + ly * logBpr) + lx);
   }
  }
  return;
 }
 if (bpp == 4u && rotMode == 2u) {
  for (size_t ly = 0; ly < logH; ++ly) {
   const size_t py = physH - 1u - ly;
   const uint32_t *src = (const uint32_t *)(logBase + ly * logBpr);
   uint32_t *dst = (uint32_t *)(physBase + py * physBpr);
   size_t lx = 0;
#if defined(__aarch64__)
   for (; lx + 4u <= logW; lx += 4u)
    vst1q_u32(dst + (physW - 4u - lx), opdNeonRev4U32(vld1q_u32(src + lx)));
#endif
   for (; lx < logW; ++lx) dst[physW - 1u - lx] = src[lx];
  }
  return;
 }
 for (size_t ly = 0; ly < logH; ++ly) {
  const uint8_t *lrow = logBase + ly * logBpr;
  for (size_t lx = 0; lx < logW; ++lx) {
   size_t px, py; opdRotMapLogToPhys(lx, ly, physW, physH, rotMode, &px, &py);
   memcpy(physBase + py * physBpr + px * bpp, lrow + lx * bpp, bpp);
  }
 }
}

// Physical -> Logical (upload before GPU reads/loads logical shadow buffer)
static void opdRotUploadPlane(const uint8_t *physBase, size_t physBpr,
                              uint8_t *logBase, size_t logBpr,
                              size_t logW, size_t logH,
                              size_t physW, size_t physH,
                              uint32_t bpp, uint8_t rotMode) {
 if (!logBase || !physBase || !logW || !logH || !physW || !physH || !bpp || !rotMode) return;
 if (bpp == 4u && (rotMode == 1u || rotMode == 3u)) {
  size_t ly = 0;
  for (; ly + 4u <= logH; ly += 4u) {
   size_t lx = 0;
   for (; lx + 4u <= logW; lx += 4u) {
#if defined(__aarch64__)
    uint32x4_t r0, r1, r2, r3, c0, c1, c2, c3;
    if (rotMode == 1u) {
     const size_t px = physW - 4u - ly;
     r0 = opdNeonRev4U32(vld1q_u32((const uint32_t *)(physBase + (lx + 0u) * physBpr) + px));
     r1 = opdNeonRev4U32(vld1q_u32((const uint32_t *)(physBase + (lx + 1u) * physBpr) + px));
     r2 = opdNeonRev4U32(vld1q_u32((const uint32_t *)(physBase + (lx + 2u) * physBpr) + px));
     r3 = opdNeonRev4U32(vld1q_u32((const uint32_t *)(physBase + (lx + 3u) * physBpr) + px));
    } else {
     const size_t px = ly;
     const size_t py = physH - 1u - lx;
     r0 = vld1q_u32((const uint32_t *)(physBase + (py - 0u) * physBpr) + px);
     r1 = vld1q_u32((const uint32_t *)(physBase + (py - 1u) * physBpr) + px);
     r2 = vld1q_u32((const uint32_t *)(physBase + (py - 2u) * physBpr) + px);
     r3 = vld1q_u32((const uint32_t *)(physBase + (py - 3u) * physBpr) + px);
    }
    opdNeonTranspose4x4U32(r0, r1, r2, r3, &c0, &c1, &c2, &c3);
    vst1q_u32((uint32_t *)(logBase + (ly + 0u) * logBpr) + lx, c0);
    vst1q_u32((uint32_t *)(logBase + (ly + 1u) * logBpr) + lx, c1);
    vst1q_u32((uint32_t *)(logBase + (ly + 2u) * logBpr) + lx, c2);
    vst1q_u32((uint32_t *)(logBase + (ly + 3u) * logBpr) + lx, c3);
#else
    for (size_t dy = 0; dy < 4u; ++dy)
     for (size_t dx = 0; dx < 4u; ++dx) {
      size_t px, py; opdRotMapLogToPhys(lx + dx, ly + dy, physW, physH, rotMode, &px, &py);
      *((uint32_t *)(logBase + (ly + dy) * logBpr) + (lx + dx)) = *((const uint32_t *)(physBase + py * physBpr) + px);
     }
#endif
   }
   for (; lx < logW; ++lx) {
    for (size_t dy = 0; dy < 4u; ++dy) {
     size_t px, py; opdRotMapLogToPhys(lx, ly + dy, physW, physH, rotMode, &px, &py);
     *((uint32_t *)(logBase + (ly + dy) * logBpr) + lx) = *((const uint32_t *)(physBase + py * physBpr) + px);
    }
   }
  }
  for (; ly < logH; ++ly) {
   for (size_t lx = 0; lx < logW; ++lx) {
    size_t px, py; opdRotMapLogToPhys(lx, ly, physW, physH, rotMode, &px, &py);
    *((uint32_t *)(logBase + ly * logBpr) + lx) = *((const uint32_t *)(physBase + py * physBpr) + px);
   }
  }
  return;
 }
 if (bpp == 4u && rotMode == 2u) {
  for (size_t ly = 0; ly < logH; ++ly) {
   const size_t py = physH - 1u - ly;
   const uint32_t *src = (const uint32_t *)(physBase + py * physBpr);
   uint32_t *dst = (uint32_t *)(logBase + ly * logBpr);
   size_t lx = 0;
#if defined(__aarch64__)
   for (; lx + 4u <= logW; lx += 4u)
    vst1q_u32(dst + lx, opdNeonRev4U32(vld1q_u32(src + (physW - 4u - lx))));
#endif
   for (; lx < logW; ++lx) dst[lx] = src[physW - 1u - lx];
  }
  return;
 }
 for (size_t ly = 0; ly < logH; ++ly) {
  uint8_t *lrow = logBase + ly * logBpr;
  for (size_t lx = 0; lx < logW; ++lx) {
   size_t px, py; opdRotMapLogToPhys(lx, ly, physW, physH, rotMode, &px, &py);
   memcpy(lrow + lx * bpp, physBase + py * physBpr + px * bpp, bpp);
  }
 }
}

@implementation OpdRotShadow
- (void)dealloc {
 if (_surface) { CFRelease(_surface); _surface = nullptr; }
}
- (void)syncFromPhysicalLocked:(BOOL)force {
 if (!_surface || !_buffer) return;
 const uint32_t seed = IOSurfaceGetSeed(_surface);
 if (!force && valid && seed == lastSeed) return;
 uint8_t *logPtr = (uint8_t *)nmb_buffer_contents(_buffer.handle);
 if (!logPtr) return;
 if (IOSurfaceLock(_surface, kIOSurfaceLockReadOnly, nullptr) != 0) return;
 const uint8_t *physBase = (const uint8_t *)IOSurfaceGetBaseAddress(_surface);
 const size_t allocSize = IOSurfaceGetAllocSize(_surface);
 const size_t need = physOffset + (physH - 1u) * physBpr + physW * bpp;
 if (physBase && need <= allocSize) {
  opdRotUploadPlane(physBase + physOffset, physBpr, logPtr, logBpr, logW, logH, physW, physH, bpp, rotMode);
  if (kSurfaceFlush) sys_dcache_flush(logPtr, logSize);
  valid = true;
  lastSeed = IOSurfaceGetSeed(_surface);
 }
 IOSurfaceUnlock(_surface, kIOSurfaceLockReadOnly, nullptr);
}
- (void)writebackToPhysicalLocked {
 if (!_surface || !_buffer) return;
 uint8_t *logPtr = (uint8_t *)nmb_buffer_contents(_buffer.handle);
 if (!logPtr) return;
 const uint64_t t0 = nowUs();
 // Drop any stale CPU-prefetched lines before reading GPU-written logical shadow.
 if (kSurfaceFlush) sys_dcache_flush(logPtr, logSize);
 const uint64_t t1 = nowUs();
 if (IOSurfaceLock(_surface, 0, nullptr) != 0) return;
 uint8_t *physBase = (uint8_t *)IOSurfaceGetBaseAddress(_surface);
 const size_t allocSize = IOSurfaceGetAllocSize(_surface);
 const size_t need = physOffset + (physH - 1u) * physBpr + physW * bpp;
 if (physBase && need <= allocSize) {
  opdRotWritebackPlane(logPtr, logBpr, physBase + physOffset, physBpr, logW, logH, physW, physH, bpp, rotMode);
  if (kSurfaceFlush) sys_dcache_flush(physBase + physOffset, (physH - 1u) * physBpr + physW * bpp);
  valid = true;
 }
 IOSurfaceUnlock(_surface, 0, nullptr);
 lastSeed = IOSurfaceGetSeed(_surface);
 const uint64_t t2 = nowUs();
 static std::atomic<uint32_t> wbLogged{0};
 if (wbLogged.fetch_add(1) < 16)
  NBLOG(@"native-metal: rot-shadow wb id=%u m=%u f=%lluus r=%lluus",
        surfaceID, (unsigned)rotMode, (unsigned long long)(t1 - t0), (unsigned long long)(t2 - t1));
}
- (void)flushShadowCache {
 if (!kSurfaceFlush || !_buffer) return;
 uint8_t *lp = (uint8_t *)nmb_buffer_contents(_buffer.handle);
 if (lp) sys_dcache_flush(lp, logSize);
}
- (void)syncFromPhysical:(BOOL)force {
 std::unique_lock<std::mutex> guard(lock);
 cv.wait_for(guard, std::chrono::milliseconds(1500), [&]() {
  return !pendingWriteback && inFlightWrites == 0u;
 });
 [self syncFromPhysicalLocked:force];
}
- (void)writebackToPhysical {
 std::unique_lock<std::mutex> guard(lock);
 cv.wait_for(guard, std::chrono::milliseconds(1500), [&]() {
  return !pendingWriteback && inFlightWrites == 0u && inFlightReads == 0u;
 });
 pendingWriteback = true;
 [self writebackToPhysicalLocked];
 pendingWriteback = false;
 cv.notify_all();
}
- (BOOL)acquireForWrite:(BOOL)forWrite {
 std::unique_lock<std::mutex> guard(lock);
 const bool ok = cv.wait_for(guard, std::chrono::milliseconds(1500), [&]() {
  if (pendingWriteback || inFlightWrites > 0u) return false;
  if (forWrite && inFlightReads > 0u) return false;
  if (!forWrite && inFlightReads > 0u && _surface) {
   const uint32_t seed = IOSurfaceGetSeed(_surface);
   if (!valid || seed != lastSeed) return false;
  }
  return true;
 });
 if (!ok) {
  static std::atomic<uint32_t> toLogged{0};
  if (toLogged.fetch_add(1) < 8)
   NBLOG(@"native-metal: rot-shadow wait timeout id=%u rd=%u wr=%u pw=%u",
         surfaceID, inFlightReads, inFlightWrites, (unsigned)pendingWriteback);
  return NO;
 }
 [self syncFromPhysicalLocked:NO];
 if (forWrite) ++inFlightWrites;
 else ++inFlightReads;
 return YES;
}
- (void)releaseForWrite:(BOOL)forWrite commitOk:(BOOL)commitOk {
 std::unique_lock<std::mutex> guard(lock);
 if (forWrite) {
  pendingWriteback = true;
  if (commitOk) {
   [self writebackToPhysicalLocked];
  } else {
   valid = false;
  }
  pendingWriteback = false;
  if (inFlightWrites > 0u) --inFlightWrites;
 } else {
  if (inFlightReads > 0u) --inFlightReads;
 }
 cv.notify_all();
}
@end

static std::mutex gRotShadowLock;
static NSMapTable *gRotShadows; // NSValue(Key) -> weak OpdRotShadow

static OpdRotShadow *opdFindOrCreateRotShadow(IOSurfaceRef surface, size_t plane,
                                              size_t physOffset, size_t physBpr,
                                              size_t physW, size_t physH,
                                              size_t logW, size_t logH,
                                              uint32_t bpp, uint8_t rotMode,
                                              NSUInteger rawRot, uint64_t usage, uint64_t fmt) {
 // Key excludes rotMode/logW/logH so one physical IOSurface never gets two competing shadows.
 struct Key {
  uint32_t surfId, bpp;
  size_t plane, physOff, physBpr, physW, physH;
 };
 const uint32_t surfId = IOSurfaceGetID(surface);
 if (!surfId || !bpp || !rotMode) return nil;
 const Key k = { surfId, bpp, plane, physOffset, physBpr, physW, physH };
 NSValue *key = [NSValue valueWithBytes:&k objCType:@encode(Key)];
 OpdRotShadow *stale = nil;
 {
  std::lock_guard<std::mutex> guard(gRotShadowLock);
  if (gRotShadows) {
   OpdRotShadow *existing = [gRotShadows objectForKey:key];
   if (existing) {
    if (existing->rotMode == rotMode && existing->logW == logW && existing->logH == logH)
     return existing;
    stale = existing;
   }
  }
 }
 if (stale) {
  static std::atomic<uint32_t> cfLogged{0};
  if (cfLogged.fetch_add(1) < 12)
   NBLOG(@"native-metal: rot-shadow conflict id=%u old=(m=%u %zux%zu) new=(m=%u rr=%lu %zux%zu)",
         surfId, (unsigned)stale->rotMode, stale->logW, stale->logH,
         (unsigned)rotMode, (unsigned long)rawRot, logW, logH);
  // Drain old shadow before replacing it on the same physical IOSurface.
  std::unique_lock<std::mutex> sguard(stale->lock);
  stale->cv.wait_for(sguard, std::chrono::milliseconds(1500), [&]() {
   return !stale->pendingWriteback && stale->inFlightWrites == 0u && stale->inFlightReads == 0u;
  });
  stale->valid = false;
 }
 const size_t logBpr = ((logW * (size_t)bpp) + 63u) & ~(size_t)63u;
 const size_t logSize = (logBpr * logH + 4095u) & ~(size_t)4095u;
 if (!logBpr || !logSize || logSize > (128u * 1024u * 1024u)) return nil;
 NmbBuffer *handle = nmb_buffer_new(gDevice, logSize, MTLResourceStorageModeShared, nullptr);
 if (!handle) {
  NBLOG(@"native-metal: rot-shadow buffer alloc failed size=%zu: %@", logSize, lastError());
  return nil;
 }
 NBBuffer *buf = [NBBuffer new];
 buf.handle = handle;
 buf.options = MTLResourceStorageModeShared;
 OpdRotShadow *shadow = [OpdRotShadow new];
 shadow.buffer = buf;
 shadow.surface = (IOSurfaceRef)CFRetain(surface);
 shadow->surfaceID = surfId;
 shadow->bpp = bpp;
 shadow->rotMode = rotMode;
 shadow->physOffset = physOffset;
 shadow->physBpr = physBpr;
 shadow->physW = physW;
 shadow->physH = physH;
 shadow->logBpr = logBpr;
 shadow->logW = logW;
 shadow->logH = logH;
 shadow->logSize = logSize;
 shadow->lastSeed = 0;
 shadow->valid = false;
 {
  std::lock_guard<std::mutex> guard(gRotShadowLock);
  if (!gRotShadows) gRotShadows = [NSMapTable strongToWeakObjectsMapTable];
  OpdRotShadow *race = [gRotShadows objectForKey:key];
  if (race && race->rotMode == rotMode && race->logW == logW && race->logH == logH) return race;
  [gRotShadows setObject:shadow forKey:key];
 }
 static std::atomic<uint32_t> crLogged{0};
 if (crLogged.fetch_add(1) < 24)
  NBLOG(@"native-metal: rot-shadow p=%s id=%u rr=%lu m=%u %zux%zu->%zux%zu f=%llu u=%llx",
        getprogname()?:"?", surfId, (unsigned long)rawRot, (unsigned)rotMode,
        physW, physH, logW, logH, (unsigned long long)fmt, (unsigned long long)usage);
 return shadow;
}
// === end OPD2101_ADRN_ROT_SHADOW_V1 ===
"""


def replace_once(src: str, old: str, new: str, label: str) -> str:
    cnt = src.count(old)
    if cnt != 1:
        raise RuntimeError(f"Anchor '{label}' matched {cnt} times (expected 1)")
    return src.replace(old, new, 1)


def patch_text(src: str) -> str:
    if MARKER in src:
        print("ALREADY_PATCHED")
        return src

    # 1. Insert helper block right before `static NBTexture *textureOnBuffer(`
    src = replace_once(
        src,
        "static NBTexture *textureOnBuffer(NBBuffer *buffer,MTLTextureDescriptor *d,NSUInteger offset,NSUInteger row,bool surface) {",
        HELPER_BLOCK + "\nstatic NBTexture *textureOnBuffer(NBBuffer *buffer,MTLTextureDescriptor *d,NSUInteger offset,NSUInteger row,bool surface) {",
        "helper_anchor",
    )

    # 2. Add forward declaration of OpdRotShadow + rotShadow / rotDescRotation properties on NBTexture
    src = replace_once(
        src,
        "@interface NBTexture : NBObject",
        "@interface OpdRotShadow : NSObject {\n"
        "@public\n"
        " std::mutex lock;\n"
        " std::condition_variable cv;\n"
        " uint32_t inFlightReads;\n"
        " uint32_t inFlightWrites;\n"
        " bool pendingWriteback;\n"
        " uint32_t surfaceID;\n"
        " uint32_t bpp;\n"
        " uint8_t rotMode;\n"
        " size_t physOffset, physBpr, physW, physH;\n"
        " size_t logBpr, logW, logH, logSize;\n"
        " uint32_t lastSeed;\n"
        " bool valid;\n"
        "}\n"
        "@property(nonatomic,strong) NBBuffer *buffer;\n"
        "@property(nonatomic) IOSurfaceRef surface;\n"
        "- (void)syncFromPhysical:(BOOL)force;\n"
        "- (void)writebackToPhysical;\n"
        "- (BOOL)acquireForWrite:(BOOL)forWrite;\n"
        "- (void)releaseForWrite:(BOOL)forWrite commitOk:(BOOL)commitOk;\n"
        "- (void)flushShadowCache;\n"
        "@end\n"
        "@interface NBTexture : NBObject",
        "nbtexture_fwd_shadow",
    )
    src = replace_once(
        src,
        "@property(nonatomic) BOOL hasSurfaceSeed;\n- (void)countUse;\n@end",
        "@property(nonatomic) BOOL hasSurfaceSeed;\n"
        "@property(nonatomic,strong) id rotShadow;\n"
        "@property(nonatomic) NSUInteger rotDescRotation;\n"
        "- (void)countUse;\n@end",
        "nbtexture_props",
    )

    # 3. Preserve original rotation getter when backed by rotShadow
    src = replace_once(
        src,
        "- (NSUInteger)rotation {return _descriptor.rotation;}",
        "- (NSUInteger)rotation {return _rotDescRotation?_rotDescRotation:_descriptor.rotation;}",
        "nbtexture_rotation_getter",
    )

    # 4. Propagate rotShadow and rotDescRotation to texture views
    src = replace_once(
        src,
        " if(_surface){view.surface=(IOSurfaceRef)CFRetain(_surface);view.surfacePlane=_surfacePlane;view.hasSurfaceSeed=_hasSurfaceSeed;view.lastSurfaceSeed=_lastSurfaceSeed;[view countUse];}",
        " if(_surface){view.surface=(IOSurfaceRef)CFRetain(_surface);view.surfacePlane=_surfacePlane;view.hasSurfaceSeed=_hasSurfaceSeed;view.lastSurfaceSeed=_lastSurfaceSeed;[view countUse];}\n"
        " if(_rotShadow){view.rotShadow=_rotShadow;view.rotDescRotation=_rotDescRotation;}",
        "nbtexture_view_propagate",
    )

    # 5. Keep replaceRegion/getBytes coherent on rotShadow textures (serialized with in-flight GPU work)
    src = replace_once(
        src,
        " if(!nmb_texture_replace(_handle,region,level,slice,bytes,row,image,length)) {\n"
        "  NBLOG(@\"native-metal: replaceRegion refused: %@\",lastError());\n"
        " } else if(_surface) {",
        " if(_rotShadow) {\n"
        "  OpdRotShadow *rs=(OpdRotShadow *)_rotShadow;\n"
        "  if(![rs acquireForWrite:YES]){NBLOG(@\"native-metal: replaceRegion skipped (rot timeout)\");return;}\n"
        "  const bool ok=nmb_texture_replace(_handle,region,level,slice,bytes,row,image,length);\n"
        "  if(!ok)NBLOG(@\"native-metal: replaceRegion refused: %@\",lastError());\n"
        "  [rs releaseForWrite:YES commitOk:ok];\n"
        "  if(ok)_hasSurfaceSeed=NO;\n"
        "  return;\n"
        " }\n"
        " if(!nmb_texture_replace(_handle,region,level,slice,bytes,row,image,length)) {\n"
        "  NBLOG(@\"native-metal: replaceRegion refused: %@\",lastError());\n"
        " } else if(_surface) {",
        "nbtexture_replace_region",
    )

    src = replace_once(
        src,
        "- (void)getBytes:(void *)bytes bytesPerRow:(NSUInteger)row bytesPerImage:(NSUInteger)image fromRegion:(MTLRegion)r mipmapLevel:(NSUInteger)level slice:(NSUInteger)slice {\n"
        " const uint64_t region[6]={r.origin.x,r.origin.y,r.origin.z,r.size.width,r.size.height,r.size.depth};",
        "- (void)getBytes:(void *)bytes bytesPerRow:(NSUInteger)row bytesPerImage:(NSUInteger)image fromRegion:(MTLRegion)r mipmapLevel:(NSUInteger)level slice:(NSUInteger)slice {\n"
        " if(_rotShadow) {\n"
        "  OpdRotShadow *rs=(OpdRotShadow *)_rotShadow;\n"
        "  if(![rs acquireForWrite:NO]){NBLOG(@\"native-metal: getBytes skipped (rot timeout)\");return;}\n"
        "  [rs flushShadowCache];\n"
        "  const uint64_t region[6]={r.origin.x,r.origin.y,r.origin.z,r.size.width,r.size.height,r.size.depth};\n"
        "  const uint64_t length=(r.size.depth>1?image*(r.size.depth-1):0)+row*r.size.height;\n"
        "  if(!nmb_texture_get_bytes(_handle,bytes,row,image,length,region,level,slice))NBLOG(@\"native-metal: getBytes refused: %@\",lastError());\n"
        "  [rs releaseForWrite:NO commitOk:YES];\n"
        "  return;\n"
        " }\n"
        " const uint64_t region[6]={r.origin.x,r.origin.y,r.origin.z,r.size.width,r.size.height,r.size.depth};",
        "nbtexture_get_bytes",
    )

    # 6. Allow textureOnBufferZeroRot helper (clears only stack descriptor rotation, never mutates caller's d)
    src = replace_once(
        src,
        "static NBTexture *textureOnBuffer(NBBuffer *buffer,MTLTextureDescriptor *d,NSUInteger offset,NSUInteger row,bool surface) {\n"
        " NmbTextureDescriptor descriptor;if(!buffer || !textureDescriptor(d,&descriptor))return nil;\n"
        " NmbTexture *handle=nmb_texture_new_on_buffer(buffer.handle,&descriptor,offset,row,surface);\n"
        " if(!handle){NBLOG(@\"native-metal: texture over buffer refused: %@\",lastError());return nil;}\n"
        " NBTexture *texture=[NBTexture new];texture.handle=handle;nmb_texture_describe(handle,&descriptor);texture.descriptor=descriptor;\n"
        " texture.buffer=buffer;texture.offset=offset;texture.rowBytes=row;return texture;\n"
        "}",
        "static NBTexture *textureOnBufferZeroRot(NBBuffer *buffer,MTLTextureDescriptor *d,NSUInteger offset,NSUInteger row,bool surface,bool zeroRot) {\n"
        " NmbTextureDescriptor descriptor;if(!buffer || !textureDescriptor(d,&descriptor))return nil;\n"
        " if(zeroRot)descriptor.rotation=0;\n"
        " NmbTexture *handle=nmb_texture_new_on_buffer(buffer.handle,&descriptor,offset,row,surface);\n"
        " if(!handle){NBLOG(@\"native-metal: texture over buffer refused: %@\",lastError());return nil;}\n"
        " NBTexture *texture=[NBTexture new];texture.handle=handle;nmb_texture_describe(handle,&descriptor);texture.descriptor=descriptor;\n"
        " texture.buffer=buffer;texture.offset=offset;texture.rowBytes=row;return texture;\n"
        "}\n"
        "static NBTexture *textureOnBuffer(NBBuffer *buffer,MTLTextureDescriptor *d,NSUInteger offset,NSUInteger row,bool surface) {\n"
        " return textureOnBufferZeroRot(buffer,d,offset,row,surface,false);\n"
        "}",
        "texture_on_buffer_zero_rot",
    )

    # 7. Track rotShadow reads/writes and held reservations on NBCommandBuffer
    src = replace_once(
        src,
        "@property(nonatomic,strong) NSMutableSet *surfaces;",
        "@property(nonatomic,strong) NSMutableSet *surfaces;\n"
        "@property(nonatomic,strong) NSMutableSet *rotShadowReads,*rotShadowWrites;\n"
        "@property(nonatomic,strong) NSMutableArray *rotShadowHeldReads,*rotShadowHeldWrites;",
        "cb_rot_sets",
    )

    src = replace_once(
        src,
        "- (void)noteSurfaceWrite:(NBTexture *)texture {\n if(texture.surface)self.nativePresentation=YES;\n}",
        "- (void)noteSurfaceWrite:(NBTexture *)texture {\n"
        " if(texture.surface)self.nativePresentation=YES;\n"
        " id rs=texture.rotShadow;\n"
        " if(rs){std::lock_guard<std::mutex> lock(_surfaceUseLock);if(!_rotShadowWrites)_rotShadowWrites=[NSMutableSet set];[_rotShadowWrites addObject:rs];}\n"
        "}",
        "cb_note_surface_write",
    )

    src = replace_once(
        src,
        "  if(gCountsSurfaceUse && surfaceUseCmdbufEnabled() && [resource isKindOfClass:[NBTexture class]]) {",
        "  if([resource isKindOfClass:[NBTexture class]]) {\n"
        "   id rs=((NBTexture *)resource).rotShadow;\n"
        "   if(rs){std::lock_guard<std::mutex> lock(_surfaceUseLock);if(!_rotShadowReads)_rotShadowReads=[NSMutableSet set];[_rotShadowReads addObject:rs];}\n"
        "  }\n"
        "  if(gCountsSurfaceUse && surfaceUseCmdbufEnabled() && [resource isKindOfClass:[NBTexture class]]) {",
        "cb_own_rot_track",
    )

    # 8. In submit: acquire exclusive/shared reservations in canonical pointer order (prevents GPU write vs CPU writeback tearing/ghosting)
    src = replace_once(
        src,
        "  const uint64_t flushed=flushSurfaces(_surfaces);",
        "  {\n"
        "   NSSet *rReads=nil,*rWrites=nil;\n"
        "   {std::lock_guard<std::mutex> lock(_surfaceUseLock);rReads=[_rotShadowReads copy];rWrites=[_rotShadowWrites copy];}\n"
        "   if(rReads.count || rWrites.count) {\n"
        "    std::vector<std::pair<uintptr_t,std::pair<OpdRotShadow *,BOOL>>> ordered;\n"
        "    for(OpdRotShadow *rs in rWrites)ordered.emplace_back((uintptr_t)(__bridge void *)rs,std::make_pair(rs,YES));\n"
        "    for(OpdRotShadow *rs in rReads)if(![rWrites containsObject:rs])ordered.emplace_back((uintptr_t)(__bridge void *)rs,std::make_pair(rs,NO));\n"
        "    std::sort(ordered.begin(),ordered.end(),[](const auto &a,const auto &b){return a.first<b.first;});\n"
        "    NSMutableArray *heldR=nil,*heldW=nil;\n"
        "    for(const auto &it:ordered) {\n"
        "     OpdRotShadow *rs=it.second.first;const BOOL fw=it.second.second;\n"
        "     if(![rs acquireForWrite:fw])continue;\n"
        "     if(fw){if(!heldW)heldW=[NSMutableArray array];[heldW addObject:rs];}\n"
        "     else{if(!heldR)heldR=[NSMutableArray array];[heldR addObject:rs];}\n"
        "    }\n"
        "    std::lock_guard<std::mutex> lock(_surfaceUseLock);\n"
        "    _rotShadowHeldWrites=heldW;_rotShadowHeldReads=heldR;\n"
        "   }\n"
        "  }\n"
        "  const uint64_t flushed=flushSurfaces(_surfaces);",
        "cb_submit_rot_sync",
    )

    # 9. In finish: writeback held rotated shadows -> physical IOSurface & release reservations BEFORE completedHandlers / drawable present
    src = replace_once(
        src,
        " const uint64_t flushed=flushSurfaces(_surfaces);\n frontStage(traceNumber,self.commitIndex,9,flushed,(uint32_t)_surfaces.count);",
        " {\n"
        "  NSArray *heldW=nil,*heldR=nil;\n"
        "  {std::lock_guard<std::mutex> lock(_surfaceUseLock);heldW=_rotShadowHeldWrites;heldR=_rotShadowHeldReads;_rotShadowHeldWrites=nil;_rotShadowHeldReads=nil;}\n"
        "  const BOOL ok=!self.failedLocally && self.status==MTLCommandBufferStatusCompleted;\n"
        "  for(OpdRotShadow *rs in heldW)[rs releaseForWrite:YES commitOk:ok];\n"
        "  for(OpdRotShadow *rs in heldR)[rs releaseForWrite:NO commitOk:ok];\n"
        " }\n"
        " const uint64_t flushed=flushSurfaces(_surfaces);\n frontStage(traceNumber,self.commitIndex,9,flushed,(uint32_t)_surfaces.count);",
        "cb_finish_rot_writeback",
    )

    src = replace_once(
        src,
        " [_surfaces removeAllObjects];[self disown];",
        " {std::lock_guard<std::mutex> lock(_surfaceUseLock);[_rotShadowReads removeAllObjects];[_rotShadowWrites removeAllObjects];}\n"
        " [_surfaces removeAllObjects];[self disown];",
        "cb_finish_rot_clear",
    )

    # 10. Prevent fireEarly when a command buffer writes to a rotated shadow IOSurface
    src = replace_once(
        src,
        "- (void)fireEarly {\n if(!earlyEligible || encodedWork.passes==0 || !earlyOn())return;",
        "- (void)fireEarly {\n"
        " if(!earlyEligible || encodedWork.passes==0 || !earlyOn())return;\n"
        " {std::lock_guard<std::mutex> lock(_surfaceUseLock);if(_rotShadowWrites.count)return;}",
        "cb_fire_early_guard",
    )

    # 11. Wire rotated IOSurface shadow creation in newTextureWithDescriptor:iosurface:plane:
    src = replace_once(
        src,
        " const size_t bytes=(allocation+page-1)&~(page-1);\n"
        " NBBuffer *buffer=surfaceBuffer(surface,base,bytes);if(!buffer){refuseSurface(4,surface,d,plane,start-(uintptr_t)base,row);return nil;}\n"
        " NBTexture *texture=planes>=2?textureOnSurface(buffer,d,surface,plane,start-(uintptr_t)base,row):textureOnBuffer(buffer,d,start-(uintptr_t)base,row,true);",
        " const size_t bytes=(allocation+page-1)&~(page-1);\n"
        " NBTexture *texture=nil;\n"
        " const size_t surfW=planes?IOSurfaceGetWidthOfPlane(surface,plane):IOSurfaceGetWidth(surface);\n"
        " const size_t surfH=planes?IOSurfaceGetHeightOfPlane(surface,plane):IOSurfaceGetHeight(surface);\n"
        " const uint8_t rotMode=planes<=1?opdResolveIosurfaceRotMode((NSUInteger)rotation,(size_t)d.width,(size_t)d.height,surfW,surfH):0u;\n"
        " const uint32_t rotBpp=rotMode?opdRotBytesPerPixel(d.pixelFormat):0u;\n"
        " if(rotMode && rotBpp && (start-(uintptr_t)base)+(surfH-1u)*row+surfW*(size_t)rotBpp<=allocation) {\n"
        "  OpdRotShadow *shadow=opdFindOrCreateRotShadow(surface,plane,start-(uintptr_t)base,row,surfW,surfH,(size_t)d.width,(size_t)d.height,rotBpp,rotMode,(NSUInteger)rotation,(uint64_t)d.usage,(uint64_t)d.pixelFormat);\n"
        "  if(shadow) {\n"
        "   texture=textureOnBufferZeroRot(shadow.buffer,d,0,shadow->logBpr,false,true);\n"
        "   if(texture){texture.rotShadow=shadow;texture.rotDescRotation=(NSUInteger)rotation;texture.rowBytes=shadow->logBpr;}\n"
        "  }\n"
        " } else if(rotation) {\n"
        "  static std::atomic<uint32_t> missLog{0};\n"
        "  if(missLog.fetch_add(1)<16)\n"
        "   NBLOG(@\"native-metal: rot-shadow skipped id=%u rot=%llu planes=%zu fmt=%lu surf=%zux%zu desc=%lux%lu bpp=%u\",\n"
        "         IOSurfaceGetID(surface),(unsigned long long)rotation,planes,(unsigned long)d.pixelFormat,surfW,surfH,(unsigned long)d.width,(unsigned long)d.height,rotBpp);\n"
        " }\n"
        " if(!texture) {\n"
        "  NBBuffer *buffer=surfaceBuffer(surface,base,bytes);if(!buffer){refuseSurface(4,surface,d,plane,start-(uintptr_t)base,row);return nil;}\n"
        "  texture=planes>=2?textureOnSurface(buffer,d,surface,plane,start-(uintptr_t)base,row):textureOnBuffer(buffer,d,start-(uintptr_t)base,row,true);\n"
        " }",
        "iosurface_rot_shadow_create",
    )

    return src


def main() -> int:
    if len(sys.argv) != 2:
        print(f"usage: {sys.argv[0]} <path/to/NativeBridgeMetalFrontend.mm>", file=sys.stderr)
        return 2
    p = Path(sys.argv[1])
    orig = p.read_text(encoding="utf-8")
    patched = patch_text(orig)
    if patched != orig:
        p.write_text(patched, encoding="utf-8", newline="\n")
        print(f"PASS: patched {p} (+{len(patched) - len(orig)} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
