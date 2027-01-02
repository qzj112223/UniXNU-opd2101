// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2101 board glue for unmodified upstream GopFramebuffer
// (NativeLegacyDisplay.cpp + NativeGOPPresenter.cpp) on iPadOS 17.7.11 (21H461).
// Publishes the UEFI GOP framebuffer (0x9C000000, 1600x2560 BGRX32) as an
// IOMobileFramebufferLegacy provider for CPU scanout (phase 4) and triggers
// opd2101_keystore_probe() during bsd_autoconf().
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <kern/clock.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSString.h>
#include <mach/kmod.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include <sys/proc.h>

extern "C" kmod_info_t g_kernel_kmod_info;
extern "C" kern_return_t OSKextLoadKextWithIdentifier(const char *identifier);
extern "C" void opd2101_legacy_display_static_init(void) __asm__("__GLOBAL__sub_I_NativeLegacyDisplay.cpp");
extern "C" IOService *native_legacy_display_allocate(void);
extern "C" void opd2101_gop_presenter_static_init(void) __asm__("__GLOBAL__sub_I_NativeGOPPresenter.cpp");
extern "C" IOService *native_gop_presenter_create(void);
extern "C" bool native_gop_gpu_offer(IOService *presenter, void *display,
                                     IOMemoryDescriptor *memory, uint64_t stride,
                                     uint32_t width, uint32_t height, uint32_t format);
extern "C" void native_gop_presenter_set_source(IOService *presenter, IOService *nub);
extern "C" void opd2101_keystore_probe(void);
extern "C" void j716f_usb_debug_probe(void);
extern "C" void j716f_native_usb_probe(void) __attribute__((weak_import));
extern "C" void j716f_cpufreq_probe(void);
extern "C" void j716f_hid_input_probe(void);
extern "C" void j716f_buttons_probe(void);
extern "C" void opd2101_touch_start(void);
extern "C" void opd2101_backlight_start(void);
extern "C" void opd2101_audio_start(void);
extern "C" void opd2101_pcie_start(void);
extern "C" void alioth_pcie_init(void);
extern "C" void j716f_audio_probe(void);
extern "C" void j716f_wcn_probe(void);
extern "C" void j716f_slpi_probe(void) __attribute__((weak_import));
extern "C" void opd2101_venus_probe(void) __attribute__((weak_import));
extern "C" void opd2101_venus_autostart(void) __attribute__((weak_import));
extern "C" void opd2101_cam_probe(void) __attribute__((weak_import));
extern "C" void opd2101_thermal_probe(void) __attribute__((weak_import));
extern "C" void opd2101_als_hid_start(void) __attribute__((weak_import));
extern "C" void opd2101_vt_paravirt_static_init(void) __asm__("__GLOBAL__sub_I_VtParavirt.cpp") __attribute__((weak_import));
extern "C" int vt_paravirt_attach(void) __attribute__((weak_import));
extern "C" void j716f_sleep_probe(void) __attribute__((weak_import));
extern "C" void j716f_rtc_probe(void) __attribute__((weak_import));
extern "C" void j716f_power_control_install(void) __attribute__((weak_import));
extern "C" void j716f_battery_probe(void);
extern "C" void j716f_gpu_probe(void);
extern "C" void j716f_dpu_probe(void);
extern "C" volatile uint32_t j716f_legacy_stage;
extern "C" volatile uint32_t j716f_legacy_frame_count;
extern "C" volatile uint32_t j716f_legacy_swap_accepted;
extern "C" volatile uint32_t j716f_legacy_swap_rejected;
extern "C" volatile uint32_t j716f_legacy_transfer_calls;
extern "C" volatile uint32_t j716f_legacy_client_calls;
extern "C" volatile uint32_t j716f_legacy_gpu_handoff_ready;
extern "C" volatile uint32_t j716f_legacy_gpu_fallbacks;
extern "C" volatile uint32_t j716f_legacy_vsync_hz;
extern "C" volatile uint32_t j716f_legacy_vsync_ticks;
extern "C" volatile uint32_t j716f_legacy_copy_count;
extern "C" volatile uint64_t j716f_legacy_copy_ticks_total;
extern "C" volatile uint64_t j716f_legacy_copy_ticks_max;

namespace {
IOService *g_pending_display = nullptr;
IOService *g_active_display = nullptr;
IOService *g_active_nub = nullptr;
IOService *g_active_presenter = nullptr;
IOService *g_gpu_handoff_presenter = nullptr;

IORegistryEntry *g_unit_scale_chosen = nullptr;
bool g_unit_scale_added = false;
bool g_unit_rotation_added = false;

void finishUnitScalePolicy(bool keep) {
  if (g_unit_scale_chosen && !keep) {
    if (g_unit_scale_added) g_unit_scale_chosen->removeProperty("display-scale");
    if (g_unit_rotation_added) g_unit_scale_chosen->removeProperty("display-rotation");
  }
  OSSafeReleaseNULL(g_unit_scale_chosen);
  g_unit_scale_added = false;
  g_unit_rotation_added = false;
}

bool publishOrMatchWord(IORegistryEntry *entry, const char *key, uint32_t value, bool &added) {
  OSObject *previous = entry->getProperty(key);
  if (previous) {
    OSData *data = OSDynamicCast(OSData, previous);
    uint32_t word = 0;
    if (!data || data->getLength() != sizeof(word)) return false;
    memcpy(&word, data->getBytesNoCopy(), sizeof(word));
    return word == value;
  }
  OSData *data = OSData::withBytes(&value, sizeof(value));
  const bool ok = data && entry->setProperty(key, data);
  OSSafeReleaseNULL(data);
  added = ok;
  return ok;
}

bool validGopVideo(const PE_Video &video) {
  return video.v_baseAddr != 0 && video.v_width != 0 && video.v_height != 0 &&
         video.v_depth == 32 && video.v_rotate == 0 &&
         video.v_width <= 16384 && video.v_height <= 16384 &&
         video.v_rowBytes >= video.v_width * 4 &&
         video.v_rowBytes <= UINT64_MAX / video.v_height;
}
}  // namespace

extern "C" {
volatile uint32_t opd2101_legacy_stage = 0;
volatile int opd2101_legacy_meta_status = -1;
volatile uint32_t opd2101_legacy_init_result = 0;
volatile uint32_t opd2101_legacy_start_result = 0;
volatile uint32_t opd2101_legacy_probe_match = 0;
volatile uint32_t opd2101_legacy_parent_match = 0;
volatile uint32_t opd2101_legacy_dt_attached = 0;
volatile int opd2101_legacy_surface_status = -1;
volatile uint32_t opd2101_legacy_surface_found = 0;
volatile int opd2101_legacy_unit_scale_status = -1;
volatile uint64_t opd2101_legacy_object = 0;
volatile uint64_t opd2101_legacy_video_base = 0;
volatile uint64_t opd2101_legacy_video_bytes = 0;
volatile uint32_t opd2101_legacy_frame_count = 0;
volatile uint32_t opd2101_legacy_swap_accepted = 0;
volatile uint32_t opd2101_legacy_swap_rejected = 0;
volatile uint32_t opd2101_legacy_swap_last_reason = 0;
volatile uint32_t opd2101_legacy_transfer_calls = 0;
volatile int opd2101_legacy_transfer_status = -1;
volatile uint32_t opd2101_legacy_client_calls = 0;
volatile int opd2101_legacy_client_status = -1;
volatile uint32_t opd2101_legacy_gpu_handoff_ready = 0;
volatile uint32_t opd2101_legacy_gpu_fallbacks = 0;
volatile int opd2101_legacy_gpu_last_status = 0;
volatile uint32_t opd2101_legacy_vsync_hz = 0;
volatile uint32_t opd2101_legacy_vsync_ticks = 0;
volatile uint32_t opd2101_legacy_copy_count = 0;
volatile uint64_t opd2101_legacy_copy_ticks_total = 0;
volatile uint64_t opd2101_legacy_copy_ticks_max = 0;

bool native_legacy_prepare_scanout(void) {
  return !ml_at_interrupt_context() && ml_get_interrupts_enabled();
}

void native_legacy_pm_observed(unsigned stage, IOReturn status, unsigned long ordinal) {
  if (stage <= 3) {
    IOLog("[OPD2101 fb] pm stage=%u status=0x%x ordinal=%lu\n",
          stage, static_cast<unsigned>(status), ordinal);
  }
}

void native_legacy_surface_rejected(uint64_t width, uint64_t height, uint32_t format,
                                    uint32_t planes, uint64_t stride, uint64_t allocation,
                                    uint64_t bytes) {
  if (opd2101_legacy_swap_rejected <= 8) {
    IOLog("[OPD2101 fb] surface rejected %llux%llu fmt=0x%x planes=%u stride=%llu alloc=%llu bytes=%llu\n",
          static_cast<unsigned long long>(width), static_cast<unsigned long long>(height),
          format, planes, static_cast<unsigned long long>(stride),
          static_cast<unsigned long long>(allocation), static_cast<unsigned long long>(bytes));
  }
}

void native_legacy_frame_observed(unsigned kind, uint64_t count, uint64_t minx, uint64_t miny,
                                  uint64_t maxx, uint64_t maxy) {
  const uint32_t n = __atomic_fetch_add(&opd2101_legacy_frame_count, 1U, __ATOMIC_RELAXED);
  j716f_legacy_frame_count = n + 1U;
  if (n < 16) {
    IOLog("[OPD2101 fb] frame %u kind=%u lit=%llu box=(%llu,%llu)-(%llu,%llu)\n",
          n, kind, static_cast<unsigned long long>(count),
          static_cast<unsigned long long>(minx), static_cast<unsigned long long>(miny),
          static_cast<unsigned long long>(maxx), static_cast<unsigned long long>(maxy));
  }
}

void native_legacy_frame_colors_observed(const uint32_t *, const uint64_t *, uint64_t) {}
void native_legacy_swap_stage(unsigned) {}

void native_legacy_vsync_observed(unsigned event, unsigned hz) {
  static volatile uint32_t vsync_log_cnt = 0;
  static volatile uint32_t vsync_ev1_cnt = 0;
  if (hz) { opd2101_legacy_vsync_hz = hz; j716f_legacy_vsync_hz = hz; }
  if (event == 1u) {
    j716f_legacy_vsync_ticks = __atomic_fetch_add(&opd2101_legacy_vsync_ticks, 1U, __ATOMIC_RELAXED) + 1U;
    const uint32_t e1 = __atomic_fetch_add(&vsync_ev1_cnt, 1U, __ATOMIC_RELAXED);
    if (e1 < 4u) {
      IOLog("[OPD2101 fb] vsync event=1 hz=%u\n", hz);
    }
  } else {
    const uint32_t c = __atomic_fetch_add(&vsync_log_cnt, 1U, __ATOMIC_RELAXED);
    if (c < 16u) {
      IOLog("[OPD2101 fb] vsync event=%u hz=%u\n", event, hz);
    }
  }
}

void native_legacy_swap_validation_observed(bool accepted, unsigned reason, const void *,
                                            const void *) {
  if (accepted) {
    j716f_legacy_swap_accepted = __atomic_fetch_add(&opd2101_legacy_swap_accepted, 1U, __ATOMIC_RELAXED) + 1U;
  } else {
    const uint32_t r = __atomic_fetch_add(&opd2101_legacy_swap_rejected, 1U, __ATOMIC_RELAXED) + 1U;
    j716f_legacy_swap_rejected = r;
    opd2101_legacy_swap_last_reason = reason;
    if (r <= 8) {
      IOLog("[OPD2101 fb] swap rejected reason=%u count=%u\n", reason, r);
    }
  }
}

void native_legacy_copy_timing_observed(uint64_t ticks, uint64_t) {
  __atomic_fetch_add(&opd2101_legacy_copy_count, 1U, __ATOMIC_RELAXED);
  __atomic_fetch_add(&opd2101_legacy_copy_ticks_total, ticks, __ATOMIC_RELAXED);
  for (uint64_t cur = __atomic_load_n(&opd2101_legacy_copy_ticks_max, __ATOMIC_RELAXED);
       ticks > cur && !__atomic_compare_exchange_n(&opd2101_legacy_copy_ticks_max, &cur, ticks,
                                                   true, __ATOMIC_RELAXED, __ATOMIC_RELAXED);) {
  }
}

void native_legacy_transfer_observed(IOReturn status, const void *, uint64_t bytes) {
  const uint32_t calls = __atomic_fetch_add(&opd2101_legacy_transfer_calls, 1U, __ATOMIC_RELAXED) + 1U;
  j716f_legacy_transfer_calls = calls;
  opd2101_legacy_transfer_status = status;
  if (status != kIOReturnSuccess && calls <= 8) {
    IOLog("[OPD2101 fb] transfer failed status=0x%x bytes=%llu\n",
          static_cast<unsigned>(status), static_cast<unsigned long long>(bytes));
  }
}

bool native_legacy_gpu_offer(void *display, IOMemoryDescriptor *memory, uint64_t stride,
                             uint32_t width, uint32_t height, uint32_t format) {
  IOService *presenter = __atomic_load_n(&g_gpu_handoff_presenter, __ATOMIC_ACQUIRE);
  return presenter != nullptr &&
         native_gop_gpu_offer(presenter, display, memory, stride, width, height, format);
}

void native_legacy_gpu_fallback_observed(int status) {
  __atomic_fetch_add(&opd2101_legacy_gpu_fallbacks, 1U, __ATOMIC_RELAXED);
  opd2101_legacy_gpu_last_status = status;
}

void native_legacy_retirement_observed(IOService *) {}

void native_legacy_registration_observed(IOService *) {
  IOLog("[OPD2101 fb] NativeLegacyDisplay registered in IORegistry\n");
}

void native_legacy_client_enter(task_t, uint32_t type) {
  const uint32_t calls = __atomic_fetch_add(&opd2101_legacy_client_calls, 1U, __ATOMIC_RELAXED) + 1U;
  j716f_legacy_client_calls = calls;
  if (calls <= 16u) {
    char pname[32] = {};
    proc_selfname(pname, sizeof(pname));
    IOLog("[OPD2101 fb] client enter #%u type=%u proc=%s\n", calls, type, pname);
  }
}

void native_legacy_client_observed(IOReturn status, IOUserClient *client) {
  opd2101_legacy_client_status = status;
  if (opd2101_legacy_client_calls <= 8) {
    IOLog("[OPD2101 fb] user client status=0x%x cls=%s\n",
          static_cast<unsigned>(status),
          client ? client->getMetaClass()->getClassName() : "-");
  }
}

bool native_legacy_gop_mapping_observed(IOService *object, IOMemoryMap *mapping,
                                        uint32_t width, uint32_t height) {
  if (reinterpret_cast<uintptr_t>(object) != opd2101_legacy_object) {
    panic("[OPD2101 fb] wrong mapping owner");
  }
  IOLog("[OPD2101 fb] GOP mapped pa=0x%llx len=%llu %ux%u\n",
        static_cast<unsigned long long>(mapping->getPhysicalAddress()),
        static_cast<unsigned long long>(mapping->getLength()), width, height);

  unsigned enabled = 0;
  PE_parse_boot_argn("offline-legacy-unit-scale", &enabled, sizeof(enabled));
  if (!enabled) return true;

  opd2101_legacy_unit_scale_status = 1;
  unsigned phase = 0;
  PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
  PE_Video video = {};
  if (enabled < 1 || enabled > 3 || phase != 4 || g_unit_scale_chosen ||
      PE_current_console(&video) || video.v_width != width || video.v_height != height ||
      video.v_rotate != 0 || mapping->getPhysicalAddress() != video.v_baseAddr) {
    return false;
  }

  g_unit_scale_chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
  if (!g_unit_scale_chosen ||
      !publishOrMatchWord(g_unit_scale_chosen, "display-scale", enabled, g_unit_scale_added) ||
      !publishOrMatchWord(g_unit_scale_chosen, "display-rotation",
                          static_cast<uint32_t>(video.v_rotate), g_unit_rotation_added)) {
    finishUnitScalePolicy(false);
    return false;
  }
  opd2101_legacy_unit_scale_status = 0;
  return true;
}

__attribute__((noreturn)) void native_legacy_backend_guard(unsigned slot, void *, void *caller) {
  panic("[OPD2101 fb] NativeLegacyDisplay guarded leaf=%u caller=0x%llx stage=%u",
        slot, static_cast<unsigned long long>(reinterpret_cast<uintptr_t>(caller)),
        opd2101_legacy_stage);
}

void native_legacy_display_probe(void) {
  if (opd2101_legacy_stage != 0) return;
  opd2101_legacy_stage = 1;

  void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
  if (!handle) {
    IOLog("[OPD2101 fb] preModLoad failed\n");
    return;
  }
  opd2101_legacy_display_static_init();
  opd2101_gop_presenter_static_init();
  opd2101_legacy_meta_status = OSMetaClass::postModLoad(handle);
  if (opd2101_legacy_meta_status != kOSReturnSuccess) {
    IOLog("[OPD2101 fb] postModLoad failed status=%d\n", opd2101_legacy_meta_status);
    return;
  }

  PE_Video video = {};
  opd2101_legacy_stage = 2;
  if (PE_current_console(&video) || !validGopVideo(video)) {
    IOLog("[OPD2101 fb] invalid GOP video base=0x%lx %lux%lu depth=%lu row=%lu rot=%u\n",
          video.v_baseAddr, video.v_width, video.v_height, video.v_depth, video.v_rowBytes,
          static_cast<unsigned>(video.v_rotate));
    return;
  }

  IOService *display = native_legacy_display_allocate();
  opd2101_legacy_object = reinterpret_cast<uintptr_t>(display);
  if (!display) return;

  opd2101_legacy_parent_match =
      (display->metaCast("IOMobileFramebufferLegacy") &&
       display->metaCast("IOMobileFramebuffer") &&
       display->metaCast("IOService")) ? 1U : 0U;
  opd2101_legacy_stage = 3;
  opd2101_legacy_init_result = display->init() ? 1U : 0U;

  unsigned phase = 1;
  PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
  if (opd2101_legacy_init_result && (phase == 2 || phase == 3 || phase == 4)) {
    g_pending_display = display;
    IOLog("[OPD2101 fb] NativeLegacyDisplay initialized (phase=%u parent=%u %lux%lu @ 0x%lx)\n",
          phase, opd2101_legacy_parent_match, video.v_width, video.v_height, video.v_baseAddr);
    return;
  }

  opd2101_legacy_stage = 7;
  display->release();
  opd2101_legacy_stage = 8;
}

void native_legacy_display_late_probe(void) {
  opd2101_keystore_probe();
  j716f_hid_input_probe();
  j716f_buttons_probe();
  j716f_usb_debug_probe();
  if (&j716f_native_usb_probe) j716f_native_usb_probe();
  j716f_cpufreq_probe();
  opd2101_touch_start();
  opd2101_backlight_start();
  opd2101_audio_start();
  opd2101_pcie_start();
  alioth_pcie_init();
  j716f_audio_probe();
  if (&j716f_slpi_probe) j716f_slpi_probe();
  if (&opd2101_thermal_probe) opd2101_thermal_probe();
  if (&opd2101_als_hid_start) opd2101_als_hid_start();
  if (&opd2101_venus_autostart) opd2101_venus_autostart();
  if (&opd2101_cam_probe) opd2101_cam_probe();
  // Triggered on demand via COM5 (video.pas / vt.start)
  // if (&opd2101_venus_probe) opd2101_venus_probe();
  // if (&opd2101_vt_paravirt_static_init) opd2101_vt_paravirt_static_init();
  // if (&vt_paravirt_attach) vt_paravirt_attach();
  j716f_wcn_probe();
  j716f_battery_probe();
  if (&j716f_sleep_probe) j716f_sleep_probe();
  if (&j716f_rtc_probe) j716f_rtc_probe();
  if (&j716f_power_control_install) j716f_power_control_install();
  j716f_gpu_probe();
  j716f_dpu_probe();

  IOService *display = g_pending_display;
  if (!display) return;
  g_pending_display = nullptr;

  opd2101_legacy_surface_status = OSKextLoadKextWithIdentifier("com.apple.iokit.IOSurface");
  OSDictionary *matching = OSDictionary::withCapacity(1);
  {
    const OSObject *names[] = {
        OSString::withCString("IOCoreSurfaceRoot"),
        OSString::withCString("IOSurfaceRoot"),
    };
    OSArray *list = (names[0] && names[1]) ? OSArray::withObjects(names, 2) : nullptr;
    if (!matching || !list || !matching->setObject(gIONameMatchKey, list)) {
      OSSafeReleaseNULL(matching);
    }
    OSSafeReleaseNULL(list);
    for (const OSObject *n : names) {
      if (n) n->release();
    }
  }
  IOService *surface = matching ? IOService::waitForMatchingService(matching, 5000000000ULL) : nullptr;
  opd2101_legacy_surface_found = surface != nullptr ? 1U : 0U;
  OSSafeReleaseNULL(surface);
  OSSafeReleaseNULL(matching);

  PE_Video video = {};
  if (opd2101_legacy_surface_status == kOSReturnSuccess && opd2101_legacy_surface_found &&
      !PE_current_console(&video) && validGopVideo(video)) {
    opd2101_legacy_video_base = video.v_baseAddr;
    opd2101_legacy_video_bytes = video.v_rowBytes * video.v_height;
    opd2101_legacy_stage = 4;

    IOService *nub = new IOService;
    bool nub_attached = false;
    bool nub_started = false;
    bool attached = false;
    bool started = false;
    IORegistryEntry *dt_parent = nullptr;
    bool dt_attached = false;

    IOService *parent = IOService::getResourceService();
    IODeviceMemory *memory =
        IODeviceMemory::withRange(video.v_baseAddr, video.v_rowBytes * video.v_height);
    OSArray *ranges = OSArray::withCapacity(1);

    if (nub && memory && ranges && parent && nub->init()) {
      ranges->setObject(memory);
      nub->setDeviceMemory(ranges);
      nub->setName("NativeGOPFramebuffer");
      nub_attached = nub->attach(parent);
      if (nub_attached) nub_started = nub->start(parent);

      if (nub_started) {
        unsigned phase = 0;
        PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
        if (phase == 4) {
          dt_parent = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
          const char type[] = "display-subsystem";
          OSData *type_data = OSData::withBytes(type, sizeof(type));
          if (dt_parent && type_data && nub->setProperty("device_type", type_data)) {
            nub->setName("gop-display", gIODTPlane);
            dt_attached = nub->attachToParent(dt_parent, gIODTPlane);
          }
          OSSafeReleaseNULL(type_data);
          opd2101_legacy_dt_attached = dt_attached ? 1U : 0U;
        }

        if (phase == 3) {
          IOService *presenter = native_gop_presenter_create();
          bool presenter_attached = false;
          if (presenter && presenter->init() &&
              (presenter_attached = presenter->attach(nub)) && presenter->start(nub)) {
            g_active_presenter = presenter;
            g_active_nub = nub;
            nub = nullptr;
            nub_attached = false;
            nub_started = false;
          } else {
            if (presenter_attached) presenter->detach(nub);
            OSSafeReleaseNULL(presenter);
          }
        } else {
          SInt32 score = 0;
          opd2101_legacy_probe_match =
              ((phase != 4 || dt_attached) && display->probe(nub, &score) == display) ? 1U : 0U;
          if (opd2101_legacy_probe_match) attached = display->attach(nub);
          if (attached) {
            opd2101_legacy_stage = 5;
            started = display->start(nub);
            opd2101_legacy_start_result = started ? 1U : 0U;
          }
          if (started && phase == 4) {
            g_active_display = display;
            g_active_nub = nub;
            opd2101_legacy_stage = 10;
            j716f_legacy_stage = 10;
            finishUnitScalePolicy(true);
            unsigned fb_gpu = 0;
            if (PE_parse_boot_argn("fb-gpu", &fb_gpu, sizeof(fb_gpu)) && fb_gpu == 1) {
              IOService *handoff = native_gop_presenter_create();
              bool handoff_attached = false;
              if (handoff && handoff->init()) {
                native_gop_presenter_set_source(handoff, nub);
                handoff_attached = handoff->attach(parent);
                if (handoff_attached && handoff->start(parent)) {
                  __atomic_store_n(&g_gpu_handoff_presenter, handoff, __ATOMIC_RELEASE);
                  j716f_legacy_gpu_handoff_ready = 1U;
                  IOLog("[OPD2101 fb] NativeGOPPresenter GPU handoff active (fb-gpu=1)\n");
                } else {
                  if (handoff_attached) handoff->detach(parent);
                  OSSafeReleaseNULL(handoff);
                  IOLog("[OPD2101 fb] NativeGOPPresenter GPU handoff start failed (CPU fallback)\n");
                }
              } else {
                OSSafeReleaseNULL(handoff);
              }
            }
            OSSafeReleaseNULL(dt_parent);
            OSSafeReleaseNULL(ranges);
            OSSafeReleaseNULL(memory);
            IOLog("[OPD2101 fb] NativeLegacyDisplay published (stage=10 dt=%u scale=%d fb_gpu=%u)\n",
                  opd2101_legacy_dt_attached, opd2101_legacy_unit_scale_status,
                  j716f_legacy_gpu_handoff_ready);
            return;
          }
        }
      }
    }

    opd2101_legacy_stage = 6;
    finishUnitScalePolicy(false);
    if (started) display->stop(nub);
    if (attached) display->detach(nub);
    if (dt_attached && dt_parent) nub->detachFromParent(dt_parent, gIODTPlane);
    if (nub_started) nub->stop(parent);
    if (nub_attached) nub->detach(parent);
    OSSafeReleaseNULL(ranges);
    OSSafeReleaseNULL(memory);
    OSSafeReleaseNULL(nub);
    OSSafeReleaseNULL(dt_parent);
  }

  IOLog("[OPD2101 fb] not published: stage=%u meta=%d init=%u surface=%d/%u probe=%u start=%u dt=%u scale=%d\n",
        opd2101_legacy_stage, opd2101_legacy_meta_status, opd2101_legacy_init_result,
        opd2101_legacy_surface_status, opd2101_legacy_surface_found, opd2101_legacy_probe_match,
        opd2101_legacy_start_result, opd2101_legacy_dt_attached, opd2101_legacy_unit_scale_status);
  opd2101_legacy_stage = 7;
  display->release();
  opd2101_legacy_stage = 8;
}

__attribute__((weak)) bool native_adreno_fences(uint32_t *, uint32_t *) { return false; }
__attribute__((weak)) bool native_adreno_fences_detail(uint32_t *, uint32_t *, uint32_t *) {
  return false;
}
__attribute__((weak)) bool native_adreno_both_rings_fences(uint32_t *, uint32_t *, uint32_t *, uint32_t *) {
  return false;
}
__attribute__((weak)) void native_adreno_arm_display_watch(uint32_t, uint32_t, uint64_t) {}
__attribute__((weak)) void native_adreno_disarm_display_watch(void) {}
__attribute__((weak)) void native_adreno_register_display_wake(void (*)(void *), void *) {}
__attribute__((weak)) bool native_adreno_ring_done_lockfree(uint32_t *, uint32_t *) { return false; }
__attribute__((weak)) void native_adreno_scanout_released(void) {}
__attribute__((weak)) bool native_adreno_surface_fence(uint64_t, uint64_t, uint64_t, void *) { return false; }
__attribute__((weak)) void native_aks_call_detail(uint32_t, uint32_t, uint64_t, int32_t) {}
__attribute__((weak)) int native_aks_per_user_not_found(void) { return 0; }
__attribute__((weak)) int native_aks_soft_screen_lock(void) { return 0; }
__attribute__((weak)) bool native_dpu_query_ubwc_surface(void *, void *) { return false; }
__attribute__((weak)) void *native_dpu_retain_ubwc_companion(void *) { return nullptr; }
__attribute__((weak)) void native_dpu_set_scanout_slot(uint32_t, uint64_t) {}
__attribute__((weak)) bool native_dpu_ubwc_companion_matches(void *, void *) { return false; }
__attribute__((weak)) bool native_dpu_ubwc_ready(void) { return false; }
__attribute__((weak)) void *native_legacy_surface_copy_value(void *, const char *) { return nullptr; }
__attribute__((weak)) uint32_t native_legacy_surface_plane_element(void *, uint32_t) { return 0; }
__attribute__((weak)) uint64_t native_legacy_surface_plane_height(void *, uint32_t) { return 0; }
__attribute__((weak)) uint64_t native_legacy_surface_plane_offset(void *, uint32_t) { return 0; }
__attribute__((weak)) uint64_t native_legacy_surface_plane_size(void *, uint32_t) { return 0; }
__attribute__((weak)) uint64_t native_legacy_surface_plane_stride(void *, uint32_t) { return 0; }
__attribute__((weak)) uint64_t native_legacy_surface_plane_width(void *, uint32_t) { return 0; }
__attribute__((weak)) IOReturn qcom_dsi_backlight_set_level(int32_t) { return kIOReturnUnsupported; }
__attribute__((weak)) IOReturn qcom_dsi_backlight_set_nits(int32_t) { return kIOReturnUnsupported; }
__attribute__((weak)) IOReturn sheng_backlight_set_level(int32_t) { return kIOReturnUnsupported; }
__attribute__((weak)) void sheng_display_standby_notify(bool) {}
__attribute__((weak)) void sheng_display_standby_wait_awake(void) {}
__attribute__((weak)) void sheng_dpu_vblank_arm(bool) {}
__attribute__((weak)) uint64_t sheng_dpu_vblank_last_abs(void) { return 0; }
__attribute__((weak)) int sheng_dpu_vblank_register(void (*)(void *), void *) { return -1; }
__attribute__((weak)) void sheng_gpu_note_display_wait(void) {}
__attribute__((weak)) uint32_t native_ufs_dpu_map(unsigned, const uint64_t *, unsigned) {
  return 0;
}
__attribute__((weak)) volatile uint32_t native_ufs_dpu_state = 0;
__attribute__((weak)) int native_gpu_trace_enabled(void) { return 0; }
__attribute__((weak)) void native_gpu_trace_record(uint32_t, uint32_t, const uint64_t *, uint32_t) {}
}
