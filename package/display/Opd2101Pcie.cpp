// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2101 PCIe0 (QCA6390 WLAN) baseline probe -- stage S1, read only.
//
// The WLAN controller is qcom,pcie@1c00000 (parf 0x01c00000, phy 0x01c06000,
// dm_core 0x60000000, elbi 0x60000f20, iatu 0x60001000, conf 0x60100000,
// IO 0x60200000, MEM 0x60300000+0x3d00000; WLAN_EN gpio20, PERST# gpio79).
// Same kona PCIe as UniXNU-alioth, whose board table is byte-identical.
//
// This probe only reads the GCC side (offsets from GCC 0x100000, gcc-kona.c):
//   gcc_pcie_0_gdscr 0x6b004, gcc_pcie_0_axi_clk_misc 0x52008 (bit0..5:
//   slv_axi, mstr_axi, cfg_ahb, aux, pipe, ...), the five *_halt registers
//   (0x6b010 .. 0x6b02c), gcc_pcie_0_bcr 0x6b000, gcc_pcie_0_phy_bcr
//   0x6c01c, gcc_pcie_phy_bcr 0x6f000, gcc_pcie_phy_com_bcr 0x6f010,
//   gcc_pcie_phy_aux 0x6f004, gcc_pcie_0_phy_refgen 0x6f02c,
//   gcc_pcie_wifi_clkref_en 0x8c004, gcc_pcie_tbu 0x9000c.
// Nothing is written and the PARF/PHY/DBI windows are not touched (their
// reads hang while the controller is held in reset -- alioth evidence).
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <libkern/c++/OSSharedPtr.h>
#include <pexpert/pexpert.h>
#include <stdint.h>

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
};

unsigned gStart;

void pcieThread(void *, wait_result_t)
{
    IOSleep(800);
    Mmio gcc;
    if (!gcc.map(0x00100000, 0x00100000)) {
        IOLog("OPD2101 pcie: GCC map failed\n");
        thread_terminate(current_thread());
        return;
    }
    const uint32_t gdscr = gcc.read(0x6b004);
    const uint32_t misc = gcc.read(0x52008);
    IOLog("OPD2101 pcie: gdscr=%08x misc=%08x bcr=%08x phy_bcr=%08x gphy_bcr=%08x phyaux=%08x refgen=%08x clkref=%08x tbu=%08x\n",
          gdscr, misc, gcc.read(0x6b000), gcc.read(0x6c01c), gcc.read(0x6f000), gcc.read(0x6f004),
          gcc.read(0x6f02c), gcc.read(0x8c004), gcc.read(0x9000c));
    IOLog("OPD2101 pcie: halt q2a=%08x slv=%08x mstr=%08x cfg=%08x aux=%08x pipe=%08x\n",
          gcc.read(0x6b010), gcc.read(0x6b014), gcc.read(0x6b01c), gcc.read(0x6b024), gcc.read(0x6b028),
          gcc.read(0x6b02c));
    thread_terminate(current_thread());
}

} // namespace

extern "C" void opd2101_pcie_start(void)
{
    if (__atomic_exchange_n(&gStart, 1u, __ATOMIC_RELAXED)) return;
    thread_t thread;
    if (kernel_thread_start(pcieThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else IOLog("OPD2101 pcie: could not start thread\n");
}
