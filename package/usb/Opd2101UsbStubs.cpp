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
__attribute__((weak)) void j716f_rtc_snapshot(char *, size_t) {}
__attribute__((weak)) int j716f_sleep_now(void) { return -1; }
__attribute__((weak)) void j716f_sleep_snapshot(char *, size_t) {}
__attribute__((weak)) int j716f_slpi_auto_now(void) { return -1; }
__attribute__((weak)) int j716f_slpi_boot_now(void) { return -1; }
__attribute__((weak)) int j716f_slpi_force_orient(uint32_t) { return -1; }
__attribute__((weak)) void j716f_slpi_snapshot(char *, size_t) {}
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
