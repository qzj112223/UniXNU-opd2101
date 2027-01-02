// SPDX-License-Identifier: BSD-2-Clause-Patent
// Weak stubs for optional j716f diagnostic targets referenced by J716fUsbDebugCdc.cpp
// and J716fCpuFreq.cpp when building OPD2101 without unrelated board drivers.
#include <stddef.h>
#include <stdint.h>

extern "C" {
__attribute__((weak)) int j716f_adsp_boot_now(void) { return -1; }
__attribute__((weak)) void j716f_adsp_snapshot(char *, size_t) {}
__attribute__((weak)) int j716f_adsp_survey_now(void) { return -1; }
__attribute__((weak)) int j716f_audio_amp_probe_now(void) { return -1; }
__attribute__((weak)) int j716f_audio_mic_test_now(uint32_t) { return -1; }
__attribute__((weak)) int j716f_audio_play_tone_now(void) { return -1; }
__attribute__((weak)) int j716f_audio_service_start_now(void) { return -1; }
__attribute__((weak)) int j716f_backlight_set_override(uint32_t, int) { return -1; }
__attribute__((weak)) void j716f_backlight_snapshot(char *, size_t) {}
__attribute__((weak)) void j716f_battery_snapshot(char *, size_t) {}
__attribute__((weak)) void j716f_battery_usb_diag_snapshot(char *, size_t) {}
__attribute__((weak)) void j716f_dpu_snapshot(char *, size_t) {}
__attribute__((weak)) void j716f_dwc3_smmu_probe_ro(char *, size_t) {}
__attribute__((weak)) void j716f_dwc3_snapshot(char *, size_t) {}
__attribute__((weak)) void j716f_dwc3_sample_host(void) {}
__attribute__((weak)) void j716f_dwc3_vbus(int online) { (void)online; }
__attribute__((weak)) void j716f_dwc3_role(int role) { (void)role; }
__attribute__((weak)) volatile uint32_t native_usb_stats[48] = {};
__attribute__((weak)) volatile unsigned long opd2101_dczva_emulated = 0;
__attribute__((weak)) volatile unsigned long opd2101_dczva_misfire = 0;
__attribute__((weak)) volatile unsigned int opd2101_wimg_cnt[256] = {};
__attribute__((weak)) volatile int opd2101_rt_as_wb = 0;
__attribute__((weak)) uint64_t j716f_outside_wcn_dma_base = 0;
__attribute__((weak)) uint64_t j716f_outside_wcn_dma_size = 0;
__attribute__((weak)) void sheng_sched_note_gpu_client_thread(void) {}
__attribute__((weak)) void j716f_gpu_snapshot(char *, size_t) {}
__attribute__((weak)) volatile uint32_t j716f_legacy_client_calls = 0;
__attribute__((weak)) volatile uint32_t j716f_legacy_copy_count = 0;
__attribute__((weak)) volatile uint64_t j716f_legacy_copy_ticks_max = 0;
__attribute__((weak)) volatile uint64_t j716f_legacy_copy_ticks_total = 0;
__attribute__((weak)) volatile uint32_t j716f_legacy_frame_count = 0;
__attribute__((weak)) volatile uint32_t j716f_legacy_gpu_fallbacks = 0;
__attribute__((weak)) volatile uint32_t j716f_legacy_gpu_handoff_ready = 0;
__attribute__((weak)) volatile uint32_t j716f_legacy_stage = 0;
__attribute__((weak)) volatile uint32_t j716f_legacy_swap_accepted = 0;
__attribute__((weak)) volatile uint32_t j716f_legacy_swap_rejected = 0;
__attribute__((weak)) volatile uint32_t j716f_legacy_transfer_calls = 0;
__attribute__((weak)) volatile uint32_t j716f_legacy_vsync_hz = 0;
__attribute__((weak)) volatile uint32_t j716f_legacy_vsync_ticks = 0;
__attribute__((weak)) int j716f_native_usb_load_kexts(char *, size_t) { return -1; }
__attribute__((weak)) bool j716f_native_usb_run_interactive(unsigned) { return false; }
__attribute__((weak)) void j716f_power_control_snapshot(char *, size_t) {}
__attribute__((weak)) void j716f_rtc_scan(char *, size_t) {}
__attribute__((weak)) int j716f_rtc_set_wall(uint64_t) { return -1; }
__attribute__((weak)) int j716f_ufs_rtc_load(uint8_t out64[64]) { (void)out64; return -38; }
__attribute__((weak)) int j716f_ufs_rtc_save(const uint8_t in64[64]) { (void)in64; return -38; }
__attribute__((weak)) void j716f_rtc_snapshot(char *, size_t) {}
__attribute__((weak)) int j716f_sleep_now(void) { return -1; }
__attribute__((weak)) void j716f_sleep_snapshot(char *, size_t) {}
__attribute__((weak)) int j716f_slpi_auto_now(void) { return -1; }
__attribute__((weak)) int j716f_slpi_boot_now(void) { return -1; }
__attribute__((weak)) int j716f_slpi_force_orient(uint32_t) { return -1; }
__attribute__((weak)) void j716f_slpi_snapshot(char *, size_t) {}
__attribute__((weak)) int opd2101_venus_fw_scan(void) { return -38; }
__attribute__((weak)) void opd2101_venus_probe(void) {}
__attribute__((weak)) void opd2101_venus_hfi_start(void) {}
__attribute__((weak)) void opd2101_venus_snapshot(char *, size_t) {}
__attribute__((weak)) void opd2101_cam_probe(void) {}
__attribute__((weak)) void opd2101_cam_snapshot(char *, size_t) {}
__attribute__((weak)) void opd2101_thermal_probe(void) {}
__attribute__((weak)) void opd2101_thermal_snapshot(char *, size_t) {}
__attribute__((weak)) void opd2101_als_hid_start(void) {}
__attribute__((weak)) void opd2101_als_hid_snapshot(char *, size_t) {}
__attribute__((weak)) int j716f_slpi_stream_now(void) { return -1; }
__attribute__((weak)) int j716f_slpi_suid_now(void) { return -1; }
__attribute__((weak)) int j716f_slpi_survey_now(void) { return -1; }
__attribute__((weak)) int j716f_wcn_bt_fw_scan_now(void) { return -1; }
__attribute__((weak)) int j716f_wcn_bt_probe_now(void) { return -1; }
__attribute__((weak)) int j716f_wcn_bt_service_start(void) { return -1; }
__attribute__((weak)) void j716f_wcn_snapshot(char *, size_t) {}
__attribute__((weak)) int j716f_wcn_wifi_fw_now(void) { return -1; }
__attribute__((weak)) int j716f_wcn_wifi_probe_now(void) { return -1; }
__attribute__((weak)) int j716f_wcn_wifi_qmi_now(void) { return -1; }
__attribute__((weak)) void j716f_wifi_net_diag_full(char *, size_t) {}
__attribute__((weak)) int j716f_wifi_stack_scan_now(void) { return -1; }
__attribute__((weak)) void j716f_wifi_stack_snapshot(char *, size_t) {}
__attribute__((weak)) int j716f_wifi_stack_start(void) { return -1; }
__attribute__((weak)) void j716f_wifi_stack_start_async(void) {}
__attribute__((weak)) void j716f_wifi_publish_early_dt(void) {}
__attribute__((weak)) volatile uint64_t ml_outside_memory_pages = 0;
__attribute__((weak)) volatile uint64_t ml_outside_memory_refused = 0;
__attribute__((weak)) volatile uint32_t native_staged_union_stage = 0;
__attribute__((weak)) volatile int native_staged_union_status = 0;
__attribute__((weak)) volatile uint32_t native_touch_rows = 0;
__attribute__((weak)) volatile uint32_t native_touch_stage = 0;
__attribute__((weak)) volatile uint32_t native_touch_stroke_count = 0;
__attribute__((weak)) volatile uint32_t native_touch_injecting = 0;
__attribute__((weak)) void native_sensor_set_sink(void (*)(void *, int32_t, int32_t, int32_t, uint32_t), void *) {}
__attribute__((weak)) void native_gyro_set_sink(void (*)(void *, int32_t, int32_t, int32_t), void *) {}
__attribute__((weak)) void native_orient_set_sink(void (*)(void *, uint32_t), void *) {}
__attribute__((weak)) int native_ufs_stats_text(char *, size_t) { return 0; }
__attribute__((weak)) uint64_t sheng_cpu_idle_mach(int) { return 0; }
}

// ---------------------------------------------------------------------------
// Debug VFS helpers for the COM5 terminal (ls / cat / put).
// The terminal declares them as weak imports; these are the strong definitions.
// They run in the USB debug kernel thread with the kernel's own credentials.
// ---------------------------------------------------------------------------
#include <IOKit/IOLib.h>
#include <sys/fcntl.h>
#include <sys/vnode.h>
#include <sys/uio.h>
#include <sys/dirent.h>
#include <sys/mount.h>
#include <sys/errno.h>
#include <string.h>

extern "C" {
int snprintf(char *, size_t, const char *, ...);
int vnode_open(const char *, int, int, int, vnode_t *, vfs_context_t);
int vnode_close(vnode_t, int, vfs_context_t);
int vnode_getattr(vnode_t, struct vnode_attr *, vfs_context_t);
int vn_rdwr(enum uio_rw, vnode_t, caddr_t, int, off_t, enum uio_seg, int, kauth_cred_t, int *, proc_t);
errno_t vnode_readdir64(vnode_t, struct uio *, int, int *, int *, vfs_context_t);
uio_t uio_create(int, off_t, int, int);
int uio_addiov(uio_t, uint64_t, uint64_t);
void uio_free(uio_t);
vfs_context_t vfs_context_current(void);
vfs_context_t vfs_context_kernel(void);
kauth_cred_t vfs_context_ucred(vfs_context_t);
proc_t vfs_context_proc(vfs_context_t);
}

namespace {
const char kB64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

size_t b64encode(const uint8_t *src, size_t n, char *dst, size_t cap) {
    size_t o = 0;
    if (!cap) return 0;
    for (size_t i = 0; i < n; i += 3) {
        const unsigned a = src[i];
        const unsigned b = i + 1 < n ? src[i + 1] : 0;
        const unsigned c = i + 2 < n ? src[i + 2] : 0;
        const unsigned v = (a << 16) | (b << 8) | c;
        const char q[4] = {kB64[(v >> 18) & 63], kB64[(v >> 12) & 63],
                           i + 1 < n ? kB64[(v >> 6) & 63] : '=',
                           i + 2 < n ? kB64[v & 63] : '='};
        if (o + 4 >= cap) break;
        memcpy(dst + o, q, 4);
        o += 4;
    }
    dst[o] = 0;
    return o;
}

int b64val(char c) {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}

size_t b64decode(const char *s, uint8_t *dst, size_t cap) {
    unsigned acc = 0;
    int bits = 0;
    size_t o = 0;
    for (; s && *s; ++s) {
        if (*s == '=') break;
        const int v = b64val(*s);
        if (v < 0) continue;
        acc = (acc << 6) | (unsigned)v;
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            if (o < cap) dst[o++] = (uint8_t)(acc >> bits);
        }
    }
    return o;
}

void app(char *out, size_t cap, size_t &pos, const char *s) {
    while (s && *s && pos + 1 < cap) out[pos++] = *s++;
    out[pos] = 0;
}

void appNum(char *out, size_t cap, size_t &pos, long long v) {
    char t[32];
    snprintf(t, sizeof(t), "%lld", v);
    app(out, cap, pos, t);
}

void appHex(char *out, size_t cap, size_t &pos, unsigned long long v) {
    char t[32];
    snprintf(t, sizeof(t), "0x%llx", v);
    app(out, cap, pos, t);
}

void trimPath(const char *arg, char *path, size_t cap) {
    if (!cap) return;
    path[0] = 0;
    if (!arg) return;
    while (*arg == ' ' || *arg == '\t') ++arg;
    size_t n = strlen(arg);
    while (n > 0 && (arg[n - 1] == ' ' || arg[n - 1] == '\t' || arg[n - 1] == '\r' || arg[n - 1] == '\n')) --n;
    if (n >= cap) n = cap - 1;
    memcpy(path, arg, n);
    path[n] = 0;
}
}  // namespace

extern "C" size_t j716f_vfs_cat64(const char *arg, char *out, size_t cap) {
    if (!out || cap < 96) return 0;
    out[0] = 0;
    size_t pos = 0;
    char path[384];
    trimPath(arg, path, sizeof(path));
    /* Optional trailing decimal offset: "cat <path> <offset>" for chunked reads of large files. */
    uint64_t offset = 0ULL;
    {
        char *sp = nullptr;
        for (char *q = path; *q; ++q) {
            if (*q == ' ' || *q == '\t') sp = q;
        }
        if (sp && sp[1]) {
            bool digits = true;
            for (const char *q = sp + 1; *q; ++q) {
                if (*q < '0' || *q > '9') { digits = false; break; }
            }
            if (digits) {
                for (const char *q = sp + 1; *q; ++q) offset = offset * 10u + (uint64_t)(*q - '0');
                *sp = 0;
            }
        }
    }
    vfs_context_t ctx = vfs_context_kernel();
    vnode_t vp = nullptr;
    const int err = vnode_open(path, FREAD, 0, 0, &vp, ctx);
    if (err || !vp) {
        app(out, cap, pos, "[vfs] cat err=");
        appNum(out, cap, pos, err);
        app(out, cap, pos, " path=");
        app(out, cap, pos, path);
        app(out, cap, pos, "\r\n");
        return pos;
    }
    struct vnode_attr va;
    VATTR_INIT(&va);
    VATTR_WANTED(&va, va_data_size);
    const uint64_t size = (!vnode_getattr(vp, &va, ctx) && VATTR_IS_SUPPORTED(&va, va_data_size))
                              ? (uint64_t)va.va_data_size : 0ULL;
    if (offset > size) offset = size;
    const size_t avail = (size_t)(size - offset);
    size_t want = avail > 6000u ? 6000u : avail;
    uint8_t *buf = want ? static_cast<uint8_t *>(IOMallocData(want)) : nullptr;
    size_t got = 0;
    if (buf) {
        int resid = (int)want;
        if (!vn_rdwr(UIO_READ, vp, reinterpret_cast<caddr_t>(buf), (int)want, (off_t)offset,
                     UIO_SYSSPACE, IO_NODELOCKED, vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx))) {
            got = want - (size_t)(resid > 0 ? resid : 0);
        }
    }
    vnode_close(vp, FREAD, ctx);
    bool binary = false;
    for (size_t i = 0; i < got; ++i) {
        const uint8_t c = buf[i];
        if (c == 0 || (c < 0x09) || (c > 0x0d && c < 0x20)) { binary = true; break; }
    }
    app(out, cap, pos, "[vfs] cat size=");
    appNum(out, cap, pos, (long long)size);
    app(out, cap, pos, " got=");
    appNum(out, cap, pos, (long long)got);
    app(out, cap, pos, " off=");
    appNum(out, cap, pos, (long long)offset);
    app(out, cap, pos, binary ? " enc=b64\r\n" : " enc=text\r\n");
    if (buf && got) {
        if (binary) {
            char *b64 = static_cast<char *>(IOMallocData(8192));
            if (b64) {
                // Keep well below the terminal's 4096 byte reply buffer.
                size_t use = got > 2850u ? 2850u : got;
                b64encode(buf, use, b64, 8000);
                app(out, cap, pos, b64);
                app(out, cap, pos, "\r\n");
                IOFreeData(b64, 8192);
            }
        } else {
            for (size_t i = 0; i < got && pos + 1 < cap; ++i) out[pos++] = (char)buf[i];
            out[pos] = 0;
        }
    }
    if (buf) IOFreeData(buf, want);
    return pos;
}

extern "C" size_t j716f_vfs_put(const char *arg, char *out, size_t cap) {
    if (!out || cap < 64) return 0;
    out[0] = 0;
    size_t pos = 0;
    // Syntax: <path> <offset> <base64>
    char path[256];
    path[0] = 0;
    size_t pi = 0;
    while (*arg == ' ' || *arg == '\t') ++arg;
    if (*arg == '"') {
        /* quoted path: put "<path with spaces>" <offset> <base64> */
        ++arg;
        while (*arg && *arg != '"' && pi + 1 < sizeof(path)) path[pi++] = *arg++;
        if (*arg && *arg != '"') {
            app(out, cap, pos, "[vfs] put: path too long\r\n");
            return pos;
        }
        if (*arg == '"') ++arg;
    } else {
        while (*arg && *arg != ' ' && *arg != '\t' && pi + 1 < sizeof(path)) path[pi++] = *arg++;
        if (*arg && *arg != ' ' && *arg != '\t') {
            app(out, cap, pos, "[vfs] put: path too long\r\n");
            return pos;
        }
    }
    path[pi] = 0;
    while (*arg == ' ' || *arg == '\t') ++arg;
    unsigned long long offset = 0;
    bool anyDigit = false;
    while (*arg >= '0' && *arg <= '9') { offset = offset * 10u + (unsigned long long)(*arg - '0'); ++arg; anyDigit = true; }
    while (*arg == ' ' || *arg == '\t') ++arg;
    if (!path[0] || !anyDigit) {
        app(out, cap, pos, "[vfs] put usage: put <path> <offset> <base64>\r\n");
        return pos;
    }
    static uint8_t data[512];
    const size_t n = b64decode(arg, data, sizeof(data));
    if (!n) {
        app(out, cap, pos, "[vfs] put: empty payload\r\n");
        return pos;
    }
    vfs_context_t ctx = vfs_context_kernel();
    vnode_t vp = nullptr;
    int flags = FWRITE | O_CREAT;
    if (offset == 0) flags |= O_TRUNC;
    int err = vnode_open(path, flags, 0644, 0, &vp, ctx);
    if (err || !vp) {
        app(out, cap, pos, "[vfs] put open err=");
        appNum(out, cap, pos, err);
        app(out, cap, pos, " path=");
        app(out, cap, pos, path);
        app(out, cap, pos, "\r\n");
        return pos;
    }
    if (offset == 0) {
        extern int vnode_setsize(vnode_t vp, off_t size, int ioflag, vfs_context_t ctx);
        (void)vnode_setsize(vp, 0, 0, ctx);
    }
    size_t written = 0;
    int resid = 0;
    int werr = 0;
    while (written < n) {
        resid = 0;
        const int chunk = (int)(n - written);
        werr = vn_rdwr(UIO_WRITE, vp, reinterpret_cast<caddr_t>(data + written), chunk,
                       (off_t)(offset + written), UIO_SYSSPACE, 0,
                       vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
        if (werr != 0) break;
        if (resid < 0 || resid >= chunk) { werr = EIO; break; }
        written += (size_t)(chunk - resid);
    }
    int ferr = 0;
    if (werr == 0) ferr = VNOP_FSYNC(vp, MNT_WAIT, ctx);
    err = vnode_close(vp, FWRITE, ctx);
    app(out, cap, pos, "[vfs] put path=");
    app(out, cap, pos, path);
    app(out, cap, pos, " off=");
    appNum(out, cap, pos, (long long)offset);
    app(out, cap, pos, " n=");
    appNum(out, cap, pos, (long long)n);
    app(out, cap, pos, " werr=");
    appNum(out, cap, pos, werr);
    app(out, cap, pos, " resid=");
    appNum(out, cap, pos, resid);
    app(out, cap, pos, " fsync=");
    appNum(out, cap, pos, ferr);
    app(out, cap, pos, " closeerr=");
    appNum(out, cap, pos, err);
    app(out, cap, pos, "\r\n");
    (void)appHex;
    return pos;
}
