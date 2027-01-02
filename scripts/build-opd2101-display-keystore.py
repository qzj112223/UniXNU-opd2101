#!/usr/bin/env python3
"""Build minimal libNativeLegacyDisplay.late.a (GopFramebuffer + AppleKeyStoreState) for OPD2101."""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'build/native-legacy-display'
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT / 'kits/XnuPrelink'))

from kernel_target import ARCH, IOS_VERSION, TRIPLE
from native_prelink import backed_offset, macho

PRELINK_SLIDE = 0x1000000
LEGACY_VTABLE_LEN = 358
EXPECTED_PURE_SLOTS = [211, 213, 245, 246, 306, 307, 337, 338, 345]
HID_VTABLE_LEN = 207
EXPECTED_HID_PURE_SLOTS = [180]
XDCI_VTABLE_LEN = 267
EXPECTED_XDCI_PURE_SLOTS = [179, 255, 256, 257, 258, 264, 265]
XHCI_VTABLE_LEN = 299


def require(cond: bool, why: str) -> None:
    if not cond:
        raise SystemExit(f'build-opd2101-display-keystore: {why}')


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(cmd: list[str | Path], cwd: Path | None = None) -> str:
    proc = subprocess.run(
        [str(x) for x in cmd],
        cwd=str(cwd) if cwd else None,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=180,
    )
    if proc.returncode != 0:
        raise SystemExit(f'command failed ({proc.returncode}): {" ".join(str(x) for x in cmd)}\n{proc.stdout}')
    return proc.stdout


def find_tool(names: list[str]) -> Path:
    candidates: list[Path] = []
    cross_clang = os.environ.get('CROSS_CLANG')
    if cross_clang:
        candidates.append(Path(cross_clang).parent)
    toolchain = os.environ.get('UNIXNU_TOOLCHAIN', '/opt/unixnu-linux')
    candidates.extend([Path(toolchain) / 'llvm/bin', Path('/usr/bin')])
    for directory in candidates:
        for name in names:
            tool = directory / name
            if tool.is_file():
                return tool
    for name in names:
        found = shutil.which(name)
        if found:
            return Path(found)
    raise SystemExit(f'Missing required build tool: {names}')


def find_kernelcache() -> Path:
    env_kc = os.environ.get('UNIXNU_KERNELCACHE')
    if env_kc and Path(env_kc).is_file():
        return Path(env_kc)
    for parent in (ROOT.parents[3] if len(ROOT.parents) > 3 else ROOT, ROOT.parent):
        candidate = parent / 'ipsw/21H461/kernelcache.decompressed'
        if candidate.is_file():
            return candidate
    raise SystemExit('Cannot locate 21H461 kernelcache.decompressed')


def make_late_macho(in_path: Path, out_path: Path, init_sym: str) -> None:
    """Disable __DATA,__mod_init_func auto-run and globalize init_sym in a Mach-O 64 object."""
    data = bytearray(in_path.read_bytes())
    magic, _, _, _, ncmds, _, _, _ = struct.unpack_from('<IIIIIIII', data, 0)
    require(magic == 0xFEEDFACF, f'Expected 64-bit Mach-O in {in_path}')
    pos = 32
    found_sect = False
    found_sym = False
    for _ in range(ncmds):
        cmd, cmdsize = struct.unpack_from('<II', data, pos)
        if cmd == 0x19:  # LC_SEGMENT_64
            nsects = struct.unpack_from('<I', data, pos + 64)[0]
            spos = pos + 72
            for _ in range(nsects):
                sectname = bytes(data[spos:spos + 16]).split(b'\x00', 1)[0]
                segname = bytes(data[spos + 16:spos + 32]).split(b'\x00', 1)[0]
                if sectname == b'__mod_init_func' and segname == b'__DATA':
                    data[spos:spos + 16] = b'__opd_init_func\x00'
                    flags = struct.unpack_from('<I', data, spos + 64)[0]
                    struct.pack_into('<I', data, spos + 64, flags & ~0xFF)
                    found_sect = True
                spos += 80
        elif cmd == 0x2:  # LC_SYMTAB
            symoff, nsyms, stroff, _ = struct.unpack_from('<IIII', data, pos + 8)
            target = init_sym.encode('ascii')
            for i in range(nsyms):
                epos = symoff + i * 16
                strx, n_type = struct.unpack_from('<IB', data, epos)
                if strx:
                    end = data.index(b'\x00', stroff + strx)
                    if bytes(data[stroff + strx:end]) == target:
                        data[epos + 4] = n_type | 0x01  # N_EXT
                        found_sym = True
        pos += cmdsize
    require(found_sect, f'__DATA,__mod_init_func not found in {in_path}')
    require(found_sym, f'{init_sym} not found in {in_path}')
    out_path.write_bytes(data)


def audit_legacy_kernelcache(kc_path: Path) -> tuple[int, list[int], dict[str, int]]:
    blob = kc_path.read_bytes()
    img = macho(blob)

    def read_slid(va_slid: int, size: int) -> bytes:
        at = backed_offset(img['segments'], va_slid + PRELINK_SLIDE, size, len(blob))
        require(at is not None, f'unbacked kernelcache VA {va_slid:#x}')
        return blob[at:at + size]

    def vptr_from_ctor(pc_slid: int) -> int:
        a, b, c = struct.unpack('<3I', read_slid(pc_slid, 12))
        require(
            (a & 0x9F00001F) == 0x90000008 and (b & 0xFFC003FF) == 0x91000108 and c == 0x91004108,
            f'unexpected ctor header at {pc_slid:#x}',
        )
        imm = ((a >> 5) & 0x7FFFF) * 4 + ((a >> 29) & 3)
        if imm & (1 << 20):
            imm -= 1 << 21
        pc_unslid = pc_slid + PRELINK_SLIDE
        return (pc_unslid & ~4095) + (imm << 12) + ((b >> 10) & 4095) + 16 - PRELINK_SLIDE

    legacy_vptr = vptr_from_ctor(0xFFFFFFF0057865D8)
    vt_unslid = struct.unpack(f'<{LEGACY_VTABLE_LEN}Q', read_slid(legacy_vptr, LEGACY_VTABLE_LEN * 8))
    require(all(vt_unslid), 'unexpected IOMobileFramebufferLegacy vtable')
    vt_slid = [v - PRELINK_SLIDE for v in vt_unslid]
    pure_target = vt_unslid[EXPECTED_PURE_SLOTS[0]]
    pure = [i for i, val in enumerate(vt_unslid) if val == pure_target]
    require(pure == EXPECTED_PURE_SLOTS, f'pure slots mismatch: {pure}')

    fixed_bindings: dict[str, int] = {
        '__ZN25IOMobileFramebufferLegacyC2EPK11OSMetaClass': 0xFFFFFFF0057865CC,
        '__ZN25IOMobileFramebufferLegacyD2Ev': 0xFFFFFFF005786618,
        '__ZN25IOMobileFramebufferLegacy10gMetaClassE': 0xFFFFFFF006B35940,
        '__ZTV25IOMobileFramebufferLegacy': legacy_vptr - 16,
        '_native_legacy_vsync_notify': 0xFFFFFFF005796720,
        '_native_legacy_set_refresh_properties': 0xFFFFFFF00579EBB8,
    }
    for name, address, field, wide in [
        ('descriptor', 0xFFFFFFF004B9EAD0, 48, True),
        ('width', 0xFFFFFFF004B9EBBC, 88, True),
        ('height', 0xFFFFFFF004B9EBC4, 96, True),
        ('stride', 0xFFFFFFF004B9EBD4, 104, True),
        ('allocation', 0xFFFFFFF004B9EBFC, 144, True),
        ('format', 0xFFFFFFF004B9EBAC, 128, False),
        ('planes', 0xFFFFFFF004B9EBF4, 152, False),
    ]:
        expected = (0xF9400000 if wide else 0xB9400000) | ((field // (8 if wide else 4)) << 10)
        require(
            read_slid(address, 8) == struct.pack('<2I', expected, 0xD65F03C0),
            f'IOSurface getter {name} mismatch at {address:#x}',
        )
        fixed_bindings['_native_legacy_surface_' + name] = address

    return legacy_vptr, vt_slid, pure, fixed_bindings


def audit_hid_kernelcache(kc_path: Path) -> tuple[int, list[int], dict[str, int]]:
    blob = kc_path.read_bytes()
    img = macho(blob)

    def read_slid(va_slid: int, size: int) -> bytes:
        at = backed_offset(img['segments'], va_slid + PRELINK_SLIDE, size, len(blob))
        require(at is not None, f'unbacked HID kernelcache VA {va_slid:#x} (+slide)')
        return blob[at : at + size]

    hid_vptr = 0xFFFFFFF005D045C0
    hid_vt_unslid = struct.unpack(f'<{HID_VTABLE_LEN}Q', read_slid(hid_vptr, HID_VTABLE_LEN * 8))
    require(
        all(hid_vt_unslid) and read_slid(hid_vptr + HID_VTABLE_LEN * 8, 24) == bytes(24),
        'unexpected IOHIDDevice vtable extent or boundary',
    )
    pure_target = hid_vt_unslid[EXPECTED_HID_PURE_SLOTS[0]]
    pure = [i for i, va in enumerate(hid_vt_unslid) if va == pure_target]
    require(pure == EXPECTED_HID_PURE_SLOTS, f'unexpected IOHIDDevice abstract slots: {pure}')
    hid_vt_slid = [va - PRELINK_SLIDE for va in hid_vt_unslid]
    fixed_bindings: dict[str, int] = {
        '__ZN11IOHIDDeviceC2EPK11OSMetaClass': 0xFFFFFFF004AD94F8,
        '__ZN11IOHIDDeviceD2Ev': 0xFFFFFFF004AD9518,
        '__ZN11IOHIDDevice10gMetaClassE': 0xFFFFFFF006AE6FA0,
        '__ZTV11IOHIDDevice': hid_vptr - 16,
    }
    return hid_vptr, hid_vt_slid, fixed_bindings


def write_hid_abi_header() -> Path:
    lines = [
        '// SPDX-License-Identifier: BSD-2-Clause-Patent',
        '// Generated from 21H461 IOHIDDevice vtable audit.',
        '#pragma once',
        '#include <IOKit/IOService.h>',
        '#include <IOKit/IOMemoryDescriptor.h>',
        'class IOHIDDevice : public IOService {',
        ' OSDeclareAbstractStructors(IOHIDDevice)',
        ' unsigned char originalPrivate[0xd0 - sizeof(IOService)];',
        'public:',
        ' using IOService::setProperty;',
        ' IOReturn Dispatch(IORPC) override;',
        ' void free() override;',
        ' bool init(OSDictionary *properties = nullptr) override;',
        ' bool setProperty(const OSSymbol *, OSObject *) override;',
        ' bool willTerminate(IOService *, IOOptionBits) override;',
        ' IOReturn configureReport(IOReportChannelList *, IOReportConfigureAction, void *, void *) override;',
        ' IOReturn updateReport(IOReportChannelList *, IOReportUpdateAction, void *, void *) override;',
        ' bool start(IOService *) override;',
        ' void stop(IOService *) override;',
        ' bool handleOpen(IOService *, IOOptionBits, void *) override;',
        ' void handleClose(IOService *, IOOptionBits) override;',
        ' bool handleIsOpen(const IOService *) const override;',
        ' bool matchPropertyTable(OSDictionary *, SInt32 *) override;',
        ' IOReturn message(UInt32, IOService *, void *) override;',
        ' IOReturn newUserClient(task_t, void *, UInt32, OSDictionary *, IOUserClient **) override;',
    ]
    for i in range(168, HID_VTABLE_LEN):
        if i == 171:
            lines.append(' virtual OSString *newTransportString() const;')
        elif i == 173:
            lines.append(' virtual OSString *newProductString() const;')
        elif i == 180:
            lines.append(' virtual IOReturn newReportDescriptor(IOMemoryDescriptor **) const = 0;')
        elif i == 181:
            lines.append(' virtual IOReturn handleReport(IOMemoryDescriptor *, unsigned, IOOptionBits);')
        else:
            lines.append(
                f' virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) void opaque{i}();'
            )
    lines.append('};')
    lines.append('static_assert(sizeof(IOHIDDevice) == 0xd0, "Original device instance size");')
    header = OUT / 'OriginalHidDeviceABI.h'
    header.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return header


def write_abi_header(pure: list[int]) -> Path:
    lines = [
        '// SPDX-License-Identifier: BSD-2-Clause-Patent',
        '#pragma once',
        '#include <IOKit/IOService.h>',
        '#include <libkern/libkern.h>',
        'struct OriginalLegacySwapRequest;',
        'struct OriginalLegacyStateRequest { uint32_t skipRequested, requested, skipPowered, powered; uint8_t changed; uint8_t pad[11]; };',
        'static constexpr unsigned kLegacyVsyncClients = 5592;',
        'static constexpr unsigned kRequestRect0 = 17, kRequestRect1 = 81, kRequestMasks = 792, kRequestOptions = 804, kRequestDims = 816, kRequestSurfaces = 2624, kRequestNext = 2960;',
        '#define NATIVE_LEGACY_LEAVES(LEAF) LEAF(211) LEAF(245) LEAF(246) LEAF(306) LEAF(307) LEAF(338) LEAF(345)',
        'class IOMobileFramebufferLegacy : public IOService {',
        ' OSDeclareAbstractStructors(IOMobileFramebufferLegacy)',
        ' unsigned char originalPrivate[0x18a0 - sizeof(IOService)];',
        'public:',
        ' void installBootDimensions(uint32_t width, uint32_t height) {',
        '  *reinterpret_cast<uint32_t *>(reinterpret_cast<unsigned char *>(this) + 5808) = width;',
        '  *reinterpret_cast<uint32_t *>(reinterpret_cast<unsigned char *>(this) + 5812) = height;',
        ' }',
        ' const OriginalLegacySwapRequest *pendingSwapRequest() const {',
        '  const OriginalLegacySwapRequest *request = nullptr;',
        '  memcpy(&request, reinterpret_cast<const unsigned char *>(this) + 5480, sizeof(request));',
        '  return request;',
        ' }',
        ' const OriginalLegacySwapRequest *queuedAfter(const OriginalLegacySwapRequest *request) const {',
        '  if (!request) return nullptr;',
        '  const OriginalLegacySwapRequest *next = nullptr;',
        '  memcpy(&next, reinterpret_cast<const unsigned char *>(request) + kRequestNext, sizeof(next));',
        '  return next;',
        ' }',
        ' bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *request) {',
        '  auto self = reinterpret_cast<unsigned char *>(this);',
        '  auto bytes = reinterpret_cast<const unsigned char *>(request);',
        '  const void *current = nullptr, *head = nullptr, *tail = nullptr, *next = nullptr, *previous = nullptr;',
        '  memcpy(&current, self + 5472, 8); memcpy(&head, self + 5480, 8); memcpy( &tail, self + 5488, 8);',
        '  if (!request || current || head != request) return false;',
        '  memcpy(&next, bytes + 2960, 8); memcpy(&previous, bytes + 2968, 8);',
        '  if (previous != self + 5480) return false;',
        '  if (next) {',
        '   const void *link = self + 5480;',
        '   memcpy(const_cast<unsigned char *>(reinterpret_cast<const unsigned char *>(next)) + 2968, &link, 8);',
        '  } else if (tail != bytes + 2960) return false;',
        '  memcpy(self + 5472, &request, 8);',
        '  if (next) { memcpy(self + 5480, &next, 8); }',
        '  else { const void *empty = nullptr, *emptyTail = self + 5480; memcpy(self + 5480, &empty, 8); memcpy(self + 5488, &emptyTail, 8); }',
        '  return true;',
        ' }',
        ' void free() override;',
        ' bool init(OSDictionary *properties = nullptr) override;',
        ' IOReturn setProperties(OSObject *) override;',
        ' void systemWillShutdown(IOOptionBits) override;',
        ' IOService *probe(IOService *, SInt32 *) override;',
        ' bool start(IOService *) override;',
        ' void stop(IOService *) override;',
        ' IOWorkLoop *getWorkLoop() const override;',
        ' IOReturn newUserClient(task_t, void *, UInt32, IOUserClient **) override;',
        ' IOReturn setPowerState(unsigned long, IOService *) override;',
    ]
    for i in range(168, LEGACY_VTABLE_LEN):
        if i == 184:
            lines.append(' virtual bool isMainDisplay();')
        elif i == 188:
            lines.append(' virtual IOReturn getDotPitch(uint32_t *);')
        elif i == 213:
            lines.append(' virtual IOReturn supportedFrameInfo(uint32_t, uint32_t *, char *, uint32_t *) = 0;')
        elif i == 249:
            lines.append(' virtual void getDisplayDimensions(uint32_t *, uint32_t *);')
        elif i == 288:
            lines.append(' virtual bool startHardware();')
        elif i == 290:
            lines.append(' virtual void kickSwapQueue();')
        elif i == 295:
            lines.append(' virtual void completeCurrentSwap();')
        elif i == 296:
            lines.append(' virtual bool validateSwap(const OriginalLegacySwapRequest *);')
        elif i == 301:
            lines.append(' virtual bool getRefreshAttributes(uint64_t *, bool);')
        elif i == 337:
            lines.append(' virtual IOReturn collectCompletionReports(uint32_t, void *, uint32_t *, uint32_t) = 0;')
        elif i == 354:
            lines.append(' virtual int applyStateRequest(OriginalLegacyStateRequest *, bool);')
        elif i in pure:
            lines.append(f' virtual __attribute__((noreturn)) void opaque{i}() = 0;')
        else:
            lines.append(f' virtual __attribute__((deprecated("Unclassified ABI"))) void opaque{i}();')
    lines.append('};')
    lines.append('static_assert(sizeof(IOMobileFramebufferLegacy) == 0x18a0, "Actual original instance extent");')
    header = OUT / 'OriginalLegacyFramebufferABI.h'
    header.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return header


def strip_cmd_io(args: list[str]) -> list[str]:
    out = []
    skip = False
    for a in args:
        if skip:
            skip = False
            continue
        if a == '-o':
            skip = True
            continue
        if a.endswith(('.cpp', '.c', '.o', '.cpo')):
            continue
        out.append(a)
    return out


def audit_usb_xdci_kernelcache(kc_path: Path) -> tuple[int, list[int], dict[str, int]]:
    """Verify exact 21H461 AppleUSBXDCI ABI (0x2440 bytes, 267 vtable slots, 7 pure slots)."""
    blob = kc_path.read_bytes()
    img = macho(blob)

    def read_slid(va_slid: int, size: int) -> bytes:
        at = backed_offset(img['segments'], va_slid + PRELINK_SLIDE, size, len(blob))
        require(at is not None, f'unbacked AppleUSBXDCI kernelcache VA {va_slid:#x} (+slide)')
        return blob[at : at + size]

    xdci_vptr = 0xFFFFFFF005EF3710
    xdci_vt_unslid = struct.unpack(f'<{XDCI_VTABLE_LEN}Q', read_slid(xdci_vptr, XDCI_VTABLE_LEN * 8))
    require(
        all(xdci_vt_unslid) and read_slid(xdci_vptr + XDCI_VTABLE_LEN * 8, 16) == bytes(16),
        'unexpected AppleUSBXDCI vtable extent or boundary',
    )
    pure_target = xdci_vt_unslid[EXPECTED_XDCI_PURE_SLOTS[0]]
    pure = [i for i, va in enumerate(xdci_vt_unslid) if va == pure_target]
    require(pure == EXPECTED_XDCI_PURE_SLOTS, f'unexpected AppleUSBXDCI abstract slots: {pure}')
    xdci_vt_slid = [va - PRELINK_SLIDE for va in xdci_vt_unslid]
    c2_slid = 0xFFFFFFF0055420B4
    c2_words = struct.unpack('<8I', read_slid(c2_slid, 32))
    require(
        c2_words[0] == 0xA9BF7BFD and c2_words[1] == 0x910003FD and c2_words[5] == 0xF9000008 and c2_words[7] == 0xD65F03C0,
        'AppleUSBXDCI C2 constructor signature mismatch',
    )
    require(
        xdci_vt_slid[0] == 0xFFFFFFF0055420D8
        and xdci_vt_slid[14] == 0xFFFFFFF0055439AC
        and xdci_vt_slid[86] == 0xFFFFFFF005542F30
        and xdci_vt_slid[204] == 0xFFFFFFF00518285C
        and xdci_vt_slid[205] == 0xFFFFFFF005181F14
        and xdci_vt_slid[263] == 0xFFFFFFF00554DBD4,
        'AppleUSBXDCI 21H461 vtable anchor mismatch',
    )
    require(
        struct.unpack('<I', read_slid(0xFFFFFFF005542FEC, 4))[0] == 0xB9641268
        and struct.unpack('<I', read_slid(0xFFFFFFF005543014, 4))[0] == 0xF9411A68
        and struct.unpack('<I', read_slid(0xFFFFFFF00554301C, 4))[0] == 0xF9411E68,
        'AppleUSBXDCI 21H461 member offset signature mismatch',
    )
    return xdci_vptr, xdci_vt_slid, {
        '__ZN12AppleUSBXDCIC2EPK11OSMetaClass': c2_slid,
        '__ZN12AppleUSBXDCID2Ev': xdci_vt_slid[0],
        '__ZN12AppleUSBXDCI10gMetaClassE': 0xFFFFFFF006B29010,
        '__ZTV12AppleUSBXDCI': xdci_vptr - 16,
    }


def write_usb_xdci_abi_header() -> Path:
    lines = [
        '// SPDX-License-Identifier: BSD-2-Clause-Patent',
        '// Generated from 21H461 AppleUSBXDCI vtable and AppleT8011USBXDCI audit.',
        '#pragma once',
        '#include <IOKit/IOService.h>',
        'static constexpr unsigned kXdciRegMapOff = 0x230u;',
        'static constexpr unsigned kXdciRegVaOff = 0x238u;',
        'static constexpr unsigned kXdciParamsOff = 0x2410u;',
        'class AppleUSBXDCI : public IOService {',
        ' OSDeclareAbstractStructors(AppleUSBXDCI)',
        ' unsigned char originalPrivate[0x2440 - sizeof(IOService)];',
        'public:',
        ' void free() override;',
        ' bool init(OSDictionary *properties = nullptr) override;',
        ' IOReturn setProperties(OSObject *) override;',
        ' bool willTerminate(IOService *, IOOptionBits) override;',
        ' bool start(IOService *) override;',
        ' void stop(IOService *) override;',
        ' IOWorkLoop *getWorkLoop() const override;',
        ' IOReturn callPlatformFunction(const OSSymbol *, bool, void *, void *, void *, void *) override;',
    ]
    for i in range(168, XDCI_VTABLE_LEN):
        if i == 179:
            lines.append(' virtual bool isTransportActive() = 0;')
        elif i == 204:
            lines.append(' virtual IOReturn handleCableConnected();')
        elif i == 205:
            lines.append(' virtual IOReturn handleCableDisconnected();')
        elif i == 255:
            lines.append(' virtual bool isPowerActive() = 0;')
        elif i == 256:
            lines.append(' virtual IOReturn powerOn() = 0;')
        elif i == 257:
            lines.append(' virtual IOReturn powerOff() = 0;')
        elif i == 258:
            lines.append(' virtual void configureParameters() = 0;')
        elif i == 263:
            lines.append(' virtual IOReturn controllerReset();')
        elif i == 264:
            lines.append(' virtual void enablePeriodicMode() = 0;')
        elif i == 265:
            lines.append(' virtual void disablePeriodicMode() = 0;')
        else:
            lines.append(
                f' virtual __attribute__((deprecated("Unqualified ABI: never call from source"))) void opaque{i}();'
            )
    lines.append('};')
    lines.append('static_assert(sizeof(AppleUSBXDCI) == 0x2440, "Original AppleUSBXDCI instance size");')
    header = OUT / 'OriginalUsbXdciABI.h'
    header.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return header


def audit_usb_xhci_kernelcache(kc_path: Path) -> tuple[int, list[int], dict[str, int]]:
    """Verify exact 21H461 AppleUSBXHCI ABI (0xe48 bytes, 299 vtable slots, 0 pure slots)."""
    blob = kc_path.read_bytes()
    img = macho(blob)

    def read_slid(va_slid: int, size: int) -> bytes:
        at = backed_offset(img['segments'], va_slid + PRELINK_SLIDE, size, len(blob))
        require(at is not None, f'unbacked AppleUSBXHCI kernelcache VA {va_slid:#x} (+slide)')
        return blob[at : at + size]

    xhci_vptr = 0xFFFFFFF005DD4D48
    xhci_vt_unslid = struct.unpack(f'<{XHCI_VTABLE_LEN}Q', read_slid(xhci_vptr, XHCI_VTABLE_LEN * 8))
    require(
        all(xhci_vt_unslid) and read_slid(xhci_vptr + XHCI_VTABLE_LEN * 8, 24) == bytes(24),
        'unexpected AppleUSBXHCI vtable extent or boundary',
    )
    xhci_vt_slid = [va - PRELINK_SLIDE for va in xhci_vt_unslid]
    c2_slid = 0xFFFFFFF004EBDB40
    c2_words = struct.unpack('<8I', read_slid(c2_slid, 32))
    require(
        c2_words[0] == 0xA9BF7BFD and c2_words[1] == 0x910003FD and c2_words[5] == 0xF9000008 and c2_words[7] == 0xD65F03C0,
        'AppleUSBXHCI C2 constructor signature mismatch',
    )
    require(
        xhci_vt_slid[0] == 0xFFFFFFF004EBDB84
        and xhci_vt_slid[14] == 0xFFFFFFF004EC0808
        and xhci_vt_slid[86] == 0xFFFFFFF004EBDC60
        and xhci_vt_slid[188] == 0xFFFFFFF004E1D5AC
        and xhci_vt_slid[291] == 0xFFFFFFF004ECF424
        and xhci_vt_slid[293] == 0xFFFFFFF004ECF438,
        'AppleUSBXHCI 21H461 vtable anchor mismatch',
    )
    return xhci_vptr, xhci_vt_slid, {
        '__ZN12AppleUSBXHCIC2EPK11OSMetaClass': c2_slid,
        '__ZN12AppleUSBXHCID2Ev': xhci_vt_slid[0],
        '__ZN12AppleUSBXHCI10gMetaClassE': 0xFFFFFFF006AF5468,
    }


def write_usb_xhci_abi_header() -> Path:
    lines = [
        '// SPDX-License-Identifier: BSD-2-Clause-Patent',
        '// Generated from 21H461 AppleUSBXHCI vtable audit.',
        '#pragma once',
        '#include <IOKit/IOService.h>',
        'class AppleUSBXHCI : public IOService {',
        ' OSDeclareAbstractStructors(AppleUSBXHCI)',
        ' unsigned char originalPrivate[0xe48 - sizeof(IOService)];',
        'public:',
        ' void free() override;',
        ' bool init(OSDictionary *properties = nullptr) override;',
        ' IOReturn setProperties(OSObject *) override;',
        ' bool didTerminate(IOService *, IOOptionBits, bool *) override;',
        ' void systemWillShutdown(IOOptionBits) override;',
        ' void registerService(IOOptionBits options = 0) override;',
        ' bool start(IOService *) override;',
        ' void stop(IOService *) override;',
        ' bool open(IOService *, IOOptionBits = 0, void * = nullptr) override;',
        ' void close(IOService *, IOOptionBits = 0) override;',
        ' bool handleOpen(IOService *, IOOptionBits, void *) override;',
        ' void handleClose(IOService *, IOOptionBits) override;',
        ' bool handleIsOpen(const IOService *) const override;',
        ' bool terminate(IOOptionBits options = 0) override;',
        ' bool matchPropertyTable(OSDictionary *, SInt32 *) override;',
        ' IOWorkLoop *getWorkLoop() const override;',
        ' IOReturn message(UInt32, IOService *, void * = nullptr) override;',
        ' IOReturn messageClients(UInt32, void * = nullptr, vm_size_t = 0) override;',
        ' void PMstop() override;',
        ' IOReturn setPowerState(unsigned long, IOService *) override;',
        ' unsigned long maxCapabilityForDomainState(IOPMPowerFlags) override;',
        ' IOReturn powerStateDidChangeTo(IOPMPowerFlags, unsigned long, IOService *) override;',
    ]
    for i in range(168, XHCI_VTABLE_LEN):
        if i == 188:
            lines.append(' virtual uint32_t desiredPower();')
        elif i == 291:
            lines.append(' virtual uint64_t read64(void *base, uint32_t offset);')
        elif i == 293:
            lines.append(' virtual void write64(void *base, uint32_t offset, uint64_t value);')
        else:
            lines.append(
                f' virtual __attribute__((deprecated("Unqualified ABI: never call from source"))) void opaque{i}();'
            )
    lines.append('};')
    lines.append('static_assert(sizeof(AppleUSBXHCI) == 0xe48, "Original AppleUSBXHCI instance size");')
    header = OUT / 'OriginalUsbXhciABI.h'
    header.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return header


def main() -> None:
    require(ARCH == 'arm64' and IOS_VERSION.split('.')[0] == '17', f'Unsupported target {ARCH} {IOS_VERSION}')
    OUT.mkdir(parents=True, exist_ok=True)
    staged_dir = OUT / 'staged'
    staged_dir.mkdir(parents=True, exist_ok=True)

    kc_path = find_kernelcache()
    clang = find_tool(['clang', 'clang-24'])
    ar = find_tool(['llvm-ar', 'ar'])
    legacy_vptr, legacy_vt_slid, pure, bindings = audit_legacy_kernelcache(kc_path)
    header = write_abi_header(pure)
    _hid_vptr, hid_vt_slid, hid_bindings = audit_hid_kernelcache(kc_path)
    write_hid_abi_header()
    bindings.update(hid_bindings)
    _xdci_vptr, xdci_vt_slid, xdci_bindings = audit_usb_xdci_kernelcache(kc_path)
    write_usb_xdci_abi_header()
    bindings.update(xdci_bindings)
    _xhci_vptr, xhci_vt_slid, xhci_bindings = audit_usb_xhci_kernelcache(kc_path)
    write_usb_xhci_abi_header()
    bindings.update(xhci_bindings)

    record_path = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
    require(record_path.is_file(), f'missing XNU compile record: {record_path}')
    record = json.loads(record_path.read_text(encoding='utf-8').strip().rstrip(','))
    cwd = Path(record['directory'])
    base_cmd = strip_cmd_io(list(record['arguments']))
    cc = base_cmd[0]
    common_flags = base_cmd[1:]

    legacy_src = ROOT / 'drivers/GopFramebuffer/NativeLegacyDisplay.cpp'
    presenter_src = ROOT / 'drivers/GopFramebuffer/NativeGOPPresenter.cpp'
    keystore_src = ROOT / 'drivers/AppleKeyStoreState/NativeKeyStoreEvents.cpp'
    probe_dir = ROOT / 'package/display'
    src_probe = Path('/mnt/d/macos/porting/opd2101/UniXNU-opd2101/package/display')
    if src_probe.is_dir():
        probe_dir.mkdir(parents=True, exist_ok=True)
        for name in ('Opd2101LegacyDisplayProbe.cpp', 'Opd2101KeyStoreProbe.cpp', 'J716fDpuScanout.cpp', 'J716fDpuSmmu.h',
                     'Opd2101Backlight.cpp', 'GeniI2c.c', 'GeniI2c.h', 'Opd2101Audio.cpp', 'Opd2101Pcie.cpp', 'Opd2101PcieAlioth.c', 'GpuPowerBoard.h', 'Opd2101Tfa9874Cnt.h'):
            shutil.copyfile(src_probe / name, probe_dir / name)
    power_dir = ROOT / 'package/power'
    usb_dir = ROOT / 'package/usb'
    input_dir = ROOT / 'package/input'
    src_power = Path('/mnt/d/macos/porting/opd2101/UniXNU-opd2101/package/power')
    src_usb = Path('/mnt/d/macos/porting/opd2101/UniXNU-opd2101/package/usb')
    src_input = Path('/mnt/d/macos/porting/opd2101/UniXNU-opd2101/package/input')
    if src_power.is_dir():
        power_dir.mkdir(parents=True, exist_ok=True)
        for p in src_power.iterdir():
            if p.is_file():
                shutil.copyfile(p, power_dir / p.name)
    if src_usb.is_dir():
        usb_dir.mkdir(parents=True, exist_ok=True)
        for p in src_usb.iterdir():
            if p.is_file():
                shutil.copyfile(p, usb_dir / p.name)
    if src_input.is_dir():
        input_dir.mkdir(parents=True, exist_ok=True)
        for p in src_input.iterdir():
            if p.is_file():
                shutil.copyfile(p, input_dir / p.name)
    audio_dir = ROOT / 'package/audio'
    src_audio = Path('/mnt/d/macos/porting/opd2101/UniXNU-opd2101/package/audio')
    if src_audio.is_dir():
        audio_dir.mkdir(parents=True, exist_ok=True)
        for p in src_audio.iterdir():
            if p.is_file():
                shutil.copyfile(p, audio_dir / p.name)
    wireless_dir = ROOT / 'package/wireless'
    src_wireless = Path('/mnt/d/macos/porting/opd2101/UniXNU-opd2101/package/wireless')
    if src_wireless.is_dir():
        wireless_dir.mkdir(parents=True, exist_ok=True)
        for p in src_wireless.iterdir():
            if p.is_file():
                shutil.copyfile(p, wireless_dir / p.name)
    sensors_dir = ROOT / 'package/sensors'
    src_sensors = Path('/mnt/d/macos/porting/opd2101/UniXNU-opd2101/package/sensors')
    if src_sensors.is_dir():
        sensors_dir.mkdir(parents=True, exist_ok=True)
        for p in src_sensors.iterdir():
            if p.is_file():
                shutil.copyfile(p, sensors_dir / p.name)
    board_display_src = probe_dir / 'Opd2101LegacyDisplayProbe.cpp'
    dpu_scanout_src = probe_dir / 'J716fDpuScanout.cpp'
    board_keystore_src = probe_dir / 'Opd2101KeyStoreProbe.cpp'
    cpufreq_src = power_dir / 'J716fCpuFreq.cpp'
    sleep_src = power_dir / 'J716fSleep.cpp'
    power_ctl_src = power_dir / 'J716fPowerControl.c'
    rtc_src = power_dir / 'J716fRtc.cpp'
    battery_src = power_dir / 'J716fBattery.cpp'
    rpmh_src = usb_dir / 'J716fQcomRpmh.c'
    usb_cdc_src = usb_dir / 'J716fUsbDebugCdc.cpp'
    usb_dwc3_src = usb_dir / 'J716fQcomDwc3.cpp'
    usb_probe_src = usb_dir / 'J716fUsbProbe.cpp'
    usb_stubs_src = usb_dir / 'Opd2101UsbStubs.cpp'
    hid_src = input_dir / 'NativeHidInput.cpp'
    hid_probe_src = input_dir / 'J716fHidInputProbe.cpp'
    touch_state_src = input_dir / 'J716fTouchState.cpp'
    buttons_src = input_dir / 'J716fButtons.c'
    touch_src = input_dir / 'Opd2101Touch.cpp'
    geni_spi_src = input_dir / 'GeniSpi.c'
    backlight_src = probe_dir / 'Opd2101Backlight.cpp'
    geni_i2c_src = probe_dir / 'GeniI2c.c'
    audio_src = probe_dir / 'Opd2101Audio.cpp'
    audio_stack_c_names = ('QcomSmem.c', 'QcomSmp2p.c', 'QcomGlink.c', 'QcomQmp.c', 'QcomMdt.c',
                           'J716fFat16.c', 'J716fCs35l41.c', 'J716fQ6Apr.c')
    audio_stack_c_srcs = [audio_dir / n for n in audio_stack_c_names]
    audio_stack_probe_src = audio_dir / 'J716fAdspProbe.cpp'
    audio_stack_service_src = audio_dir / 'J716fAudioService.cpp'
    pcie_src = probe_dir / 'Opd2101Pcie.cpp'
    pcie_alioth_src = probe_dir / 'Opd2101PcieAlioth.c'
    for p in (legacy_src, presenter_src, keystore_src, board_display_src, dpu_scanout_src, board_keystore_src, cpufreq_src, rpmh_src, usb_cdc_src, usb_stubs_src, hid_src, hid_probe_src, touch_state_src, buttons_src, touch_src, geni_spi_src, battery_src, backlight_src, geni_i2c_src, audio_src, pcie_src, pcie_alioth_src):
        require(p.is_file(), f'missing source: {p}')

    c_flags = [
        f for f in common_flags
        if not f.startswith(('-std=c++', '-std=gnu++', '-fno-rtti', '-fno-exceptions', '-fapple-kext', '-nostdinc++', '-xc++', '-stdlib='))
        and f not in ('c++', '-Wno-c++98-compat', '-Wno-c++98-compat-pedantic', '-Wno-c++-compat', '-Wno-exit-time-destructors', '-Wno-global-constructors', '-Wno-old-style-cast')
    ]

    def compile_cxx(src: Path, obj: Path, extra: list[str]) -> None:
        cmd = [cc, '-xc++', str(src), '-o', str(obj), *common_flags, '-Wno-error', *extra]
        run(cmd, cwd=cwd)

    def compile_c(src: Path, obj: Path, extra: list[str]) -> None:
        cmd = [cc, '-xc', str(src), '-o', str(obj), *c_flags, '-Wno-error', *extra]
        run(cmd, cwd=cwd)

    # 1. Stage OPD2101 1600x2560 GOP constants (stride = 0x1900) into staged copy.
    legacy_staged = staged_dir / 'NativeLegacyDisplay.cpp'
    legacy_text = legacy_src.read_text(encoding='utf-8')
    dpu_const_anchor = 'static constexpr uint32_t kVig[2]={0x4000,0x6000},kCtlFlush=0x15018,kBootIova=0xb8000000U,kBootStride=0x2fa0;'
    dpu_range_anchor = 'IODeviceMemory *memory=IODeviceMemory::withRange(0xae01000,0x8f000);'
    require(dpu_const_anchor in legacy_text and dpu_range_anchor in legacy_text, 'DPU staging anchors missing')
    legacy_text = legacy_text.replace(
        dpu_const_anchor,
        'static constexpr uint32_t kVig[2]={0x4000,0x6000},kCtlFlush=0x1018,kBootIova=0x9c000000U,kBootStride=0x1900;',
        1,
    ).replace(
        dpu_range_anchor,
        'IODeviceMemory *memory=IODeviceMemory::withRange(0xae01000,0x84000);',
        1,
    ).replace(
        'native_ufs_dpu_map',
        'opd2101_dpu_map',
    ).replace(
        'native_ufs_dpu_state',
        'opd2101_dpu_state',
    )
    legacy_staged.write_text(legacy_text, encoding='utf-8')

    # 2. Compile NativeLegacyDisplay first, extract inherited vtable slot bindings, then assemble original-bindings.o
    legacy_obj = OUT / 'NativeLegacyDisplay.o'
    legacy_late = OUT / 'NativeLegacyDisplay.late.o'
    compile_cxx(legacy_staged, legacy_obj, ['-I', str(OUT), '-I', str(legacy_src.parent)])
    raw = legacy_obj.read_bytes()
    image = macho(raw)
    st = next(p for c, p, _ in image['commands'] if c == 2)
    sy, count, strings, _ = struct.unpack_from('<4I', raw, st + 8)
    symbols: list[tuple[str, int, int]] = []
    for i in range(count):
        si, kind, _, _, val = struct.unpack_from('<IBBHQ', raw, sy + i * 16)
        symbols.append((raw[strings + si:raw.index(b'\0', strings + si)].decode(), val, kind))
    vtable = next(val for name, val, _ in symbols if name == '__ZTV19NativeLegacyDisplay')
    relocations: dict[int, str] = {}
    for seg in image['segments']:
        for sec in seg['sections']:
            if sec['va'] <= vtable < sec['va'] + sec['size']:
                ro, rc = struct.unpack_from('<2I', raw, sec['command_offset'] + 56)
                for i in range(rc):
                    offset, bits = struct.unpack_from('<2I', raw, ro + i * 8)
                    if (bits >> 27) & 1 and (bits >> 28) == 0 and ((bits >> 25) & 3) == 3:
                        relocations[sec['va'] + offset] = symbols[bits & 0xFFFFFF][0]
    compiled = [relocations.get(vtable + 16 + i * 8) for i in range(LEGACY_VTABLE_LEN)]
    require(all(compiled), 'NativeLegacyDisplay vtable missing entries')
    for i, name in enumerate(compiled):
        if name and '25IOMobileFramebufferLegacy' in name and not name.startswith(('__ZN19NativeLegacyDisplay', '__ZNK19NativeLegacyDisplay')):
            require(i not in pure, f'unresolved abstract slot {i}: {name}')
            bindings[name] = legacy_vt_slid[i]

    # 2b. Compile NativeHidInput.cpp and extract inherited IOHIDDevice vtable slot bindings
    hid_obj = OUT / 'NativeHidInput.o'
    hid_late = OUT / 'NativeHidInput.late.o'
    compile_cxx(hid_src, hid_obj, ['-I', str(OUT), '-I', str(input_dir)])
    hraw = hid_obj.read_bytes()
    himg = macho(hraw)
    hst = next(p for c, p, _ in himg['commands'] if c == 2)
    hsy, hcount, hstrings, _ = struct.unpack_from('<4I', hraw, hst + 8)
    hsymbols: list[tuple[str, int, int]] = []
    for i in range(hcount):
        si, kind, _, _, val = struct.unpack_from('<IBBHQ', hraw, hsy + i * 16)
        hsymbols.append((hraw[hstrings + si:hraw.index(b'\0', hstrings + si)].decode(), val, kind))
    hvtable = next(val for name, val, _ in hsymbols if name == '__ZTV14NativeHidInput')
    hrelocs: dict[int, str] = {}
    for seg in himg['segments']:
        for sec in seg['sections']:
            if sec['va'] <= hvtable < sec['va'] + sec['size']:
                ro, rc = struct.unpack_from('<2I', hraw, sec['command_offset'] + 56)
                for i in range(rc):
                    offset, bits = struct.unpack_from('<2I', hraw, ro + i * 8)
                    if (bits >> 27) & 1 and (bits >> 28) == 0 and ((bits >> 25) & 3) == 3:
                        hrelocs[sec['va'] + offset] = hsymbols[bits & 0xFFFFFF][0]
    hcompiled = [hrelocs.get(hvtable + 16 + i * 8) for i in range(HID_VTABLE_LEN)]
    require(all(hcompiled), 'NativeHidInput vtable missing entries')
    for i, name in enumerate(hcompiled):
        if name and '11IOHIDDevice' in name and not name.startswith(('__ZN14NativeHidInput', '__ZNK14NativeHidInput')):
            require(i not in EXPECTED_HID_PURE_SLOTS, f'unresolved HID abstract slot {i}: {name}')
            bindings[name] = hid_vt_slid[i]
    make_late_macho(hid_obj, hid_late, '__GLOBAL__sub_I_NativeHidInput.cpp')

    # 2c. Compile J716fQcomDwc3.cpp and extract inherited AppleUSBXDCI & AppleUSBXHCI vtable bindings
    xdci_obj = OUT / 'J716fQcomDwc3.o'
    xdci_late = OUT / 'J716fQcomDwc3.late.o'
    compile_cxx(usb_dwc3_src, xdci_obj, ['-I', str(OUT), '-I', str(usb_dir), '-I', str(input_dir)])
    xraw = xdci_obj.read_bytes()
    ximg = macho(xraw)
    xst = next(p for c, p, _ in ximg['commands'] if c == 2)
    xsy, xcount, xstrings, _ = struct.unpack_from('<4I', xraw, xst + 8)
    xsymbols: list[tuple[str, int, int]] = []
    for i in range(xcount):
        si, kind, _, _, val = struct.unpack_from('<IBBHQ', xraw, xsy + i * 16)
        xsymbols.append((xraw[xstrings + si:xraw.index(b'\0', xstrings + si)].decode(), val, kind))
    xvtable = next(val for name, val, _ in xsymbols if name == '__ZTV13J716fDwc3Xdci')
    xrelocs: dict[int, str] = {}
    for seg in ximg['segments']:
        for sec in seg['sections']:
            if sec['va'] <= xvtable < sec['va'] + sec['size']:
                ro, rc = struct.unpack_from('<2I', xraw, sec['command_offset'] + 56)
                for i in range(rc):
                    offset, bits = struct.unpack_from('<2I', xraw, ro + i * 8)
                    if (bits >> 27) & 1 and (bits >> 28) == 0 and ((bits >> 25) & 3) == 3:
                        xrelocs[sec['va'] + offset] = xsymbols[bits & 0xFFFFFF][0]
    xcompiled = [xrelocs.get(xvtable + 16 + i * 8) for i in range(XDCI_VTABLE_LEN)]
    require(all(xcompiled), 'J716fDwc3Xdci vtable missing entries')
    for i, name in enumerate(xcompiled):
        if name and '12AppleUSBXDCI' in name and not name.startswith(('__ZN13J716fDwc3Xdci', '__ZNK13J716fDwc3Xdci')):
            require(i not in EXPECTED_XDCI_PURE_SLOTS, f'unresolved XDCI abstract slot {i}: {name}')
            bindings[name] = xdci_vt_slid[i]
    xhci_vtable = next(val for name, val, _ in xsymbols if name == '__ZTV13J716fDwc3Xhci')
    xhci_relocs: dict[int, str] = {}
    for seg in ximg['segments']:
        for sec in seg['sections']:
            if sec['va'] <= xhci_vtable < sec['va'] + sec['size']:
                ro, rc = struct.unpack_from('<2I', xraw, sec['command_offset'] + 56)
                for i in range(rc):
                    offset, bits = struct.unpack_from('<2I', xraw, ro + i * 8)
                    if (bits >> 27) & 1 and (bits >> 28) == 0 and ((bits >> 25) & 3) == 3:
                        xhci_relocs[sec['va'] + offset] = xsymbols[bits & 0xFFFFFF][0]
    xhci_compiled = [xhci_relocs.get(xhci_vtable + 16 + i * 8) for i in range(XHCI_VTABLE_LEN)]
    require(all(xhci_compiled), 'J716fDwc3Xhci vtable missing entries')
    for i, name in enumerate(xhci_compiled):
        if name and '12AppleUSBXHCI' in name and not name.startswith(('__ZN13J716fDwc3Xhci', '__ZNK13J716fDwc3Xhci')):
            bindings[name] = xhci_vt_slid[i]
    make_late_macho(xdci_obj, xdci_late, '__GLOBAL__sub_I_J716fQcomDwc3.cpp')

    bindings.update({
        '__ZN15IOAcceleratorESC2EPK11OSMetaClass': 0xFFFFFFF004BD3B20,
        '__ZN15IOAcceleratorESD2Ev': 0xFFFFFFF004BD3B64,
        '__ZN15IOAcceleratorES10gMetaClassE': 0xFFFFFFF006AEB688,
    })
    asm_path = OUT / 'original-bindings.S'
    asm_path.write_text(
        ''.join(f'.globl {name}\n.set {name}, {va:#x}\n' for name, va in sorted(bindings.items())),
        encoding='utf-8',
    )
    bindings_obj = OUT / 'original-bindings.o'
    run([clang, '-target', TRIPLE, '-c', asm_path, '-o', bindings_obj])

    # 3. Late-stage NativeLegacyDisplay, NativeGOPPresenter, NativeKeyStoreEvents
    make_late_macho(legacy_obj, legacy_late, '__GLOBAL__sub_I_NativeLegacyDisplay.cpp')

    presenter_obj = OUT / 'NativeGOPPresenter.o'
    presenter_late = OUT / 'NativeGOPPresenter.late.o'
    compile_cxx(presenter_src, presenter_obj, ['-I', str(presenter_src.parent)])
    make_late_macho(presenter_obj, presenter_late, '__GLOBAL__sub_I_NativeGOPPresenter.cpp')

    keystore_obj = OUT / 'NativeKeyStoreEvents.o'
    keystore_late = OUT / 'NativeKeyStoreEvents.late.o'
    compile_cxx(keystore_src, keystore_obj, ['-DVNODE_LOOKUP_NOFOLLOW_ANY=0x01', '-I', str(keystore_src.parent)])
    make_late_macho(keystore_obj, keystore_late, '__GLOBAL__sub_I_NativeKeyStoreEvents.cpp')

    # 4. Compile OPD2101 probes + SM8250 EPSS CPUfreq + USB CDC-ACM diagnostic terminal
    display_probe_obj = OUT / 'Opd2101LegacyDisplayProbe.o'
    dpu_scanout_obj = OUT / 'J716fDpuScanout.o'
    keystore_probe_obj = OUT / 'Opd2101KeyStoreProbe.o'
    cpufreq_obj = OUT / 'J716fCpuFreq.o'
    sleep_obj = OUT / 'J716fSleep.o'
    power_ctl_obj = OUT / 'J716fPowerControl.o'
    rtc_obj = OUT / 'J716fRtc.o'
    rpmh_obj = OUT / 'J716fQcomRpmh.o'
    usb_cdc_obj = OUT / 'J716fUsbDebugCdc.o'
    usb_probe_obj = OUT / 'J716fUsbProbe.o'
    usb_stubs_obj = OUT / 'Opd2101UsbStubs.o'
    hid_probe_obj = OUT / 'J716fHidInputProbe.o'
    touch_state_obj = OUT / 'J716fTouchState.o'
    buttons_obj = OUT / 'J716fButtons.o'
    touch_obj = OUT / 'Opd2101Touch.o'
    geni_spi_obj = OUT / 'GeniSpi.o'
    compile_cxx(board_display_src, display_probe_obj, ['-I', str(OUT)])
    compile_cxx(dpu_scanout_src, dpu_scanout_obj, ['-I', str(probe_dir)])
    compile_cxx(board_keystore_src, keystore_probe_obj, ['-I', str(OUT)])
    compile_cxx(cpufreq_src, cpufreq_obj, [])
    compile_cxx(sleep_src, sleep_obj, ['-I', str(power_dir)])
    compile_c(power_ctl_src, power_ctl_obj, ['-I', str(power_dir)])
    compile_cxx(rtc_src, rtc_obj, ['-I', str(power_dir)])
    battery_obj = OUT / 'J716fBattery.o'
    battery_late = OUT / 'J716fBattery.late.o'
    compile_cxx(battery_src, battery_obj, ['-I', str(power_dir)])
    make_late_macho(battery_obj, battery_late, '__GLOBAL__sub_I_J716fBattery.cpp')
    compile_c(rpmh_src, rpmh_obj, ['-I', str(usb_dir)])
    compile_cxx(usb_cdc_src, usb_cdc_obj, ['-I', str(usb_dir)])
    compile_cxx(usb_probe_src, usb_probe_obj, ['-I', str(OUT), '-I', str(usb_dir)])
    compile_cxx(usb_stubs_src, usb_stubs_obj, [])
    compile_cxx(hid_probe_src, hid_probe_obj, ['-I', str(OUT), '-I', str(input_dir)])
    compile_cxx(touch_state_src, touch_state_obj, ['-I', str(input_dir)])
    compile_c(buttons_src, buttons_obj, ['-I', str(input_dir)])
    touch_fw_blob = Path('/mnt/d/macos/porting/opd2101/cache/opd2101-nt36523-fwdt.bin')
    touch_fw_flags = ['-I', str(input_dir)]
    fw_obj = None
    if touch_fw_blob.is_file():
        fw_asm = OUT / 'Opd2101TouchFirmware.S'
        fw_asm.write_text(
            '.section __LASTDATA_CONST,__opd_touch_fw\n.p2align 4\n'
            '.globl _opd2101_touch_fw01\n_opd2101_touch_fw01:\n'
            f'.incbin "{touch_fw_blob}"\n', encoding='utf-8')
        fw_obj = OUT / 'Opd2101TouchFirmware.o'
        run([clang, '-target', TRIPLE, '-c', str(fw_asm), '-o', str(fw_obj)])
        touch_fw_flags.append('-DOPD_TOUCH_FW=1')
    compile_cxx(touch_src, touch_obj, touch_fw_flags)
    compile_c(geni_spi_src, geni_spi_obj, ['-I', str(input_dir)])
    backlight_obj = OUT / 'Opd2101Backlight.o'
    backlight_late = OUT / 'Opd2101Backlight.late.o'
    geni_i2c_obj = OUT / 'GeniI2c.o'
    compile_cxx(backlight_src, backlight_obj, ['-I', str(probe_dir)])
    make_late_macho(backlight_obj, backlight_late, '__GLOBAL__sub_I_Opd2101Backlight.cpp')
    compile_c(geni_i2c_src, geni_i2c_obj, ['-I', str(probe_dir)])
    audio_obj = OUT / 'Opd2101Audio.o'
    compile_cxx(audio_src, audio_obj, ['-I', str(probe_dir)])
    audio_stack_c_objs = [OUT / (x.stem + '.o') for x in audio_stack_c_srcs]
    for _src, _obj in zip(audio_stack_c_srcs, audio_stack_c_objs):
        compile_c(_src, _obj, ['-I', str(audio_dir)])
    audio_stack_probe_obj = OUT / 'J716fAdspProbe.o'
    audio_smmu_inc = ROOT / 'kits/ArmSmmu4K'
    compile_cxx(audio_stack_probe_src, audio_stack_probe_obj,
                ['-I', str(audio_dir), '-I', str(usb_dir), '-I', str(input_dir), '-I', str(audio_smmu_inc)])
    compile_c(audio_dir / 'Opd2101AudioShim.c', OUT / 'Opd2101AudioShim.o', ['-I', str(audio_dir)])
    audio_stack_service_obj = OUT / 'J716fAudioService.o'
    audio_stack_service_late = OUT / 'J716fAudioService.late.o'
    compile_cxx(audio_stack_service_src, audio_stack_service_obj, ['-I', str(audio_dir), '-I', str(usb_dir)])
    make_late_macho(audio_stack_service_obj, audio_stack_service_late, '__GLOBAL__sub_I_J716fAudioService.cpp')
    pcie_obj = OUT / 'Opd2101Pcie.o'
    compile_cxx(pcie_src, pcie_obj, ['-I', str(probe_dir)])
    pcie_alioth_obj = OUT / 'Opd2101PcieAlioth.o'
    compile_c(pcie_alioth_src, pcie_alioth_obj, ['-I', str(probe_dir)])

    # ---------- Wireless (QCA6390 BT + Wi-Fi base) — ported from j716f package/wireless ----------
    wcn_uart_src = wireless_dir / 'Sm8250GeniUart.c'
    wcn_mhi_src = wireless_dir / 'J716fMhiBoot.c'
    wcn_qrtr_src = wireless_dir / 'J716fMhiQrtr.c'
    wcn_bt_sk_src = wireless_dir / 'J716fBtTransport.c'
    wcn_probe_src = wireless_dir / 'J716fWcnProbe.cpp'
    wcn_uart_obj = OUT / 'Sm8250GeniUart.o'
    wcn_mhi_obj = OUT / 'J716fMhiBoot.o'
    wcn_qrtr_obj = OUT / 'J716fMhiQrtr.o'
    wcn_bt_sk_obj = OUT / 'J716fBtTransport.o'
    wcn_probe_obj = OUT / 'J716fWcnProbe.o'
    wcn_fw_src = OUT / 'J716fWcnFirmware.c'
    wcn_fw_obj = OUT / 'J716fWcnFirmware.o'
    wcn_wifi_fw_asm = OUT / 'J716fWifiAmssFw.S'
    wcn_wifi_fw_obj = OUT / 'J716fWifiAmssFw.o'

    wcn_fw_dir = Path('/mnt/d/macos/porting/opd2101/cache/wcn-fw')
    bt_tlv_bytes = 0
    bt_nvm_bytes = 0
    wifi_amss_bytes = 0
    wifi_m3_bytes = 0
    wifi_bdf_bytes = 0
    wifi_amss_path: Path | None = None
    wifi_m3_path: Path | None = None
    wifi_bdf_path: Path | None = None
    if wcn_fw_dir.is_dir():
        tlv_path = wcn_fw_dir / 'htbtfw20.tlv'
        nvm_path = wcn_fw_dir / 'htnv20.bin'
        if tlv_path.is_file() and nvm_path.is_file():
            tlv_blob = tlv_path.read_bytes()
            nvm_blob = nvm_path.read_bytes()
            require(64 <= len(tlv_blob) <= 0x80000 and tlv_blob[0] == 0x01,
                    f'invalid QCA6390 BT TLV image {tlv_path} ({len(tlv_blob)} bytes)')
            require(32 <= len(nvm_blob) <= 0x10000 and nvm_blob[0] == 0x02,
                    f'invalid QCA6390 BT NVM image {nvm_path} ({len(nvm_blob)} bytes)')
            bt_tlv_bytes = len(tlv_blob)
            bt_nvm_bytes = len(nvm_blob)
            wcn_fw_src.write_text(
                f'/* OPD2101 local QCA6390 BT firmware (tlv {sha256_file(tlv_path)}, nvm {sha256_file(nvm_path)}) */\n'
                '#include <stdint.h>\n'
                'const uint8_t j716f_wcn_bt_tlv_fw[] __attribute__((aligned(16))) = {'
                + ','.join(str(b) for b in tlv_blob) + '};\n'
                f'const uint32_t j716f_wcn_bt_tlv_fw_size = {bt_tlv_bytes}u;\n'
                'const uint8_t j716f_wcn_bt_nvm_fw[] __attribute__((aligned(16))) = {'
                + ','.join(str(b) for b in nvm_blob) + '};\n'
                f'const uint32_t j716f_wcn_bt_nvm_fw_size = {bt_nvm_bytes}u;\n',
                encoding='utf-8')
        for fname, min_sz, max_sz, need_elf in (
            ('amss20.bin', 524288, 0x800000, True),
            ('m3.bin', 4096, 0x100000, True),
            ('bdwlan.elf', 4096, 0x40000, False),
        ):
            fp = wcn_fw_dir / fname
            if fp.is_file():
                fsz = fp.stat().st_size
                require(min_sz <= fsz <= max_sz and (not need_elf or fp.read_bytes()[:4] == b'\x7fELF'),
                        f'invalid QCA6390 Wi-Fi image {fp} ({fsz} bytes)')
                if fname == 'amss20.bin':
                    wifi_amss_bytes, wifi_amss_path = fsz, fp.resolve()
                elif fname == 'm3.bin':
                    wifi_m3_bytes, wifi_m3_path = fsz, fp.resolve()
                else:
                    wifi_bdf_bytes, wifi_bdf_path = fsz, fp.resolve()
    if bt_tlv_bytes == 0:
        wcn_fw_src.write_text(
            '/* Public/CI build stub: no proprietary QCA6390 BT firmware linked. */\n'
            '#include <stdint.h>\n'
            'const uint8_t j716f_wcn_bt_tlv_fw[16] __attribute__((aligned(16))) = {0};\n'
            'const uint32_t j716f_wcn_bt_tlv_fw_size = 0u;\n'
            'const uint8_t j716f_wcn_bt_nvm_fw[16] __attribute__((aligned(16))) = {0};\n'
            'const uint32_t j716f_wcn_bt_nvm_fw_size = 0u;\n',
            encoding='utf-8')
    asm_lines = [
        '/* Local optional QCA6390 Wi-Fi amss20.bin / m3.bin / bdwlan.elf */',
        '.section __DATA_CONST,__const',
    ]
    for sym, path, sz in (
        ('_j716f_wcn_wifi_amss_fw', wifi_amss_path, wifi_amss_bytes),
        ('_j716f_wcn_wifi_m3_fw', wifi_m3_path, wifi_m3_bytes),
        ('_j716f_wcn_wifi_bdf_fw', wifi_bdf_path, wifi_bdf_bytes),
    ):
        asm_lines.extend([
            f'.globl {sym}',
            '.p2align 4',
            f'{sym}:',
            f'.incbin "{path}"' if path is not None else '.space 16',
            f'.globl {sym}_size',
            '.p2align 2',
            f'{sym}_size:',
            f'.long {sz}',
        ])
    wcn_wifi_fw_asm.write_text('\n'.join(asm_lines) + '\n', encoding='utf-8')

    compile_c(wcn_uart_src, wcn_uart_obj, ['-I', str(wireless_dir)])
    compile_c(wcn_mhi_src, wcn_mhi_obj, ['-I', str(wireless_dir)])
    compile_c(wcn_qrtr_src, wcn_qrtr_obj, ['-I', str(wireless_dir)])
    compile_c(wcn_fw_src, wcn_fw_obj, [])
    run([clang, '-target', TRIPLE, '-c', str(wcn_wifi_fw_asm), '-o', str(wcn_wifi_fw_obj)])
    bsd_record_path = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/kern_control.o.json'
    require(bsd_record_path.is_file(), f'missing XNU BSD compile record: {bsd_record_path}')
    bsd_record = json.loads(bsd_record_path.read_text(encoding='utf-8').strip().rstrip(','))
    bsd_args = bsd_record['arguments']
    bsd_flags = [
        a for i, a in enumerate(bsd_args[1:])
        if a not in ('-c', '-o', '-xc') and not a.endswith('kern_control.c')
        and (i == 0 or bsd_args[i] not in ('-o', '-c'))
    ]
    # Keep compiler invocation identical to kern_control.o (with -I wireless_dir and -Wno-error)
    bsd_cmd = [bsd_args[0], '-xc', str(wcn_bt_sk_src), '-o', str(wcn_bt_sk_obj), *bsd_flags, '-c', '-Wno-error', '-I', str(wireless_dir)]
    run(bsd_cmd, cwd=Path(bsd_record['directory']))
    compile_cxx(wcn_probe_src, wcn_probe_obj, ['-I', str(wireless_dir), '-I', str(usb_dir), '-I', str(input_dir)])
    wcn_objs = [wcn_uart_obj, wcn_mhi_obj, wcn_qrtr_obj, wcn_bt_sk_obj, wcn_probe_obj, wcn_fw_obj, wcn_wifi_fw_obj]

    # Optional full ath11k + mac80211/cfg80211 Wi-Fi stack (local cache/libJ716fAth11kWifi.a)
    ath11k_archive = Path('/mnt/d/macos/porting/opd2101/cache/libJ716fAth11kWifi.a')
    if ath11k_archive.is_file():
        wcn_wifi_net_src = wireless_dir / 'J716fWifiNet.cpp'
        wcn_wifi_stack_src = wireless_dir / 'J716fWifiStack.cpp'
        wcn_wifi_net_obj = OUT / 'J716fWifiNet.o'
        wcn_wifi_net_late = OUT / 'J716fWifiNet.late.o'
        wcn_wifi_stack_obj = OUT / 'J716fWifiStack.o'
        wifi_cxx_inc = [
            '-I', str(wireless_dir),
            '-I', str(usb_dir),
            '-I', str(ROOT / '.cache/xnu-work/bsd'),
            '-I', str(ROOT / '.cache/xnu-work/libkern'),
            '-I', str(ROOT / '.cache/xnu-work/EXTERNAL_HEADERS'),
        ]
        compile_cxx(wcn_wifi_net_src, wcn_wifi_net_obj, wifi_cxx_inc)
        make_late_macho(wcn_wifi_net_obj, wcn_wifi_net_late, '__GLOBAL__sub_I_J716fWifiNet.cpp')
        compile_cxx(wcn_wifi_stack_src, wcn_wifi_stack_obj, wifi_cxx_inc)
        ath11k_dir = OUT / 'ath11k-objs'
        if ath11k_dir.exists():
            shutil.rmtree(ath11k_dir)
        ath11k_dir.mkdir(parents=True, exist_ok=True)
        run([ar, 'x', str(ath11k_archive.resolve())], cwd=ath11k_dir)
        ath11k_objs = sorted(ath11k_dir.glob('*.o'))
        require(len(ath11k_objs) >= 90, f'unexpected ath11k object count: {len(ath11k_objs)}')
        wcn_objs.extend([wcn_wifi_net_late, wcn_wifi_stack_obj, *ath11k_objs])
        print(f'opd2101-display-keystore: linking ath11k stack ({len(ath11k_objs)} objects)')

    # ---------- GPU (Adreno 650) — ported from j716f package/gpu ----------
    def _find_upstream_dir(rel: str) -> Path:
        for base in (ROOT, *ROOT.parents[:5]):
            cand = base / rel
            if cand.is_dir():
                return cand
        raise SystemExit(f'Cannot locate upstream UniXNU directory: {rel}')

    gpu_dir = Path('/mnt/d/macos/porting/opd2101/UniXNU-opd2101/package/gpu')
    adreno740_dir = _find_upstream_dir('drivers/Adreno740')
    adreno_metal_dir = _find_upstream_dir('drivers/AdrenoMetal')
    adreno_fw_dir = ROOT / 'kits/AdrenoFirmware'
    adreno_pm4_dir = ROOT / 'kits/AdrenoPM4'
    smmu_dir = ROOT / 'kits/ArmSmmu4K'
    gpu_kmd_inc = ['-I', str(gpu_dir), '-I', str(adreno740_dir), '-I', str(adreno_metal_dir),
                   '-I', str(adreno_fw_dir), '-I', str(adreno_pm4_dir), '-I', str(smmu_dir)]

    gpu_objs: list[Path] = []

    gpu_probe_obj = OUT / 'J716fGpuProbe.o'
    compile_cxx(gpu_dir / 'J716fGpuProbe.cpp', gpu_probe_obj, gpu_kmd_inc)
    gpu_objs.append(gpu_probe_obj)

    for name in ('J716fA650Irq.cpp', 'J716fA650Ring.cpp', 'J716fA650GpuContext.cpp'):
        o = OUT / (Path(name).stem + '.o')
        compile_cxx(gpu_dir / name, o, gpu_kmd_inc)
        gpu_objs.append(o)
    for name in ('J716fA650Gmu.c', 'J716fA650GmuContext.c', 'J716fA650Cp.c', 'J716fA650Zap.c'):
        o = OUT / (Path(name).stem + '.o')
        compile_c(gpu_dir / name, o, gpu_kmd_inc)
        gpu_objs.append(o)

    kmd_names = (
        'NativeAdrenoCpu.cpp', 'NativeAdrenoMemory.cpp', 'NativeAdrenoPool.cpp',
        'NativeAdrenoSmmuMemory.cpp', 'NativeAdrenoSmmuContext.cpp', 'NativeAdrenoVm.cpp',
        'NativeAdrenoClient.cpp', 'NativeAdrenoUserClient.cpp', 'NativeAdrenoSubmit.cpp',
        'NativeAdrenoPreempt.cpp', 'NativeAdrenoTimer.cpp', 'NativeAdrenoSha256.cpp',
        'NativeAdrenoPublish.cpp',
    )
    xnu17_gpu_compat = OUT / 'opd_xnu17_gpu_compat.h'
    xnu17_gpu_compat.write_text(
        '#pragma once\n#include <stdint.h>\n#include <kern/task.h>\n'
        '#ifndef PRIO_DARWIN_GPU_ALLOW\n#define PRIO_DARWIN_GPU_ALLOW 0x1\n#endif\n'
        '#ifndef PRIO_DARWIN_GPU_DENY\n#define PRIO_DARWIN_GPU_DENY 0x2\n#endif\n'
        '#ifndef PRIO_DARWIN_GPU_BACKGROUND\n#define PRIO_DARWIN_GPU_BACKGROUND 0x4\n#endif\n'
        '#ifndef PRIO_DARWIN_GPU_UTILITY\n#define PRIO_DARWIN_GPU_UTILITY 0x8\n#endif\n'
        'static inline int32_t task_get_gpu_role(task_t task) { (void)task; return PRIO_DARWIN_GPU_ALLOW; }\n',
        encoding='utf-8')
    for name in kmd_names:
        o = OUT / (Path(name).stem + '.o')
        extra = gpu_kmd_inc + ['-Wno-overloaded-virtual']
        compile_src = adreno740_dir / name
        if name == 'NativeAdrenoUserClient.cpp':
            extra = extra + ['-include', str(xnu17_gpu_compat)]
            uc_text = (adreno740_dir / name).read_text(encoding='utf-8')
            uc_anchor_decl = 'extern "C" {volatile uint32_t native_adreno_wc_enabled=1,native_adreno_owned_coherent=0;extern volatile uint32_t native_adreno_io_coherent;}'
            uc_anchor_coh = 'const bool coherent=(entry->memory.imported() && native_adreno_io_coherent && !(permissions&2u)) || (!entry->memory.imported() && ownedCoherent());'
            if uc_anchor_decl in uc_text and uc_anchor_coh in uc_text:
                uc_text = uc_text.replace(uc_anchor_decl, uc_anchor_decl + '\nextern "C" {volatile uint32_t native_adreno_import_rw_coherent=0;}', 1)
                uc_text = uc_text.replace(uc_anchor_coh, 'const bool coherent=(entry->memory.imported() && native_adreno_io_coherent && (!(permissions&2u) || native_adreno_import_rw_coherent)) || (!entry->memory.imported() && ownedCoherent());', 1)
            compile_src = OUT / 'NativeAdrenoUserClient.cpp'
            compile_src.write_text(uc_text, encoding='utf-8')
        compile_cxx(compile_src, o, extra)
        gpu_objs.append(o)

    adreno_pm4_obj = OUT / 'AdrenoPM4.o'
    compile_c(adreno_pm4_dir / 'AdrenoPM4.c', adreno_pm4_obj, ['-I', str(adreno_pm4_dir)])
    gpu_objs.append(adreno_pm4_obj)
    for name in ('AdrenoFirmware.c', 'AdrenoHfi.c', 'AdrenoHfiStartup.c', 'AdrenoHfiVotes.c'):
        o = OUT / (Path(name).stem + '.o')
        compile_c(adreno_fw_dir / name, o, ['-I', str(adreno_fw_dir)])
        gpu_objs.append(o)
    for smmu_src in sorted(smmu_dir.glob('ArmSmmu4K*.c')):
        if smmu_src.name.startswith('test_'):
            continue
        o = OUT / (smmu_src.stem + '.o')
        compile_c(smmu_src, o, ['-I', str(smmu_dir)])
        gpu_objs.append(o)

    # OPD2101 A650 firmware from the stock vendor image (14.0.0.1801).
    gpu_fw_root = Path('/mnt/d/macos/porting/opd2101/cache')
    for fname, symbol, size_symbol in (
        ('a650_gmu.bin', 'j716f_gpu_gmu_firmware', 'j716f_gpu_gmu_firmware_size'),
        ('a650_sqe.fw', 'j716f_gpu_sqe_firmware', 'j716f_gpu_sqe_firmware_size'),
        ('a650_zap.elf', 'j716f_gpu_zap_firmware', 'j716f_gpu_zap_firmware_size'),
    ):
        blob_path = gpu_fw_root / fname
        if not blob_path.is_file():
            continue
        blob = blob_path.read_bytes()
        csrc = OUT / (symbol + '.c')
        csrc.write_text(
            '/* OPD2101 ' + fname + ' */\n#include <stdint.h>\n'
            'const uint8_t ' + symbol + '[] __attribute__((aligned(16))) = {\n'
            + ','.join(str(b) for b in blob) + '\n};\n'
            'const uint32_t ' + size_symbol + ' = ' + str(len(blob)) + 'u;\n',
            encoding='utf-8')
        o = OUT / (symbol + '.o')
        compile_c(csrc, o, [])
        gpu_objs.append(o)

    accel_obj = OUT / 'NativeAdrenoAccelerator.o'
    accel_late = OUT / 'NativeAdrenoAccelerator.late.o'
    compile_cxx(adreno740_dir / 'NativeAdrenoAccelerator.cpp', accel_obj,
                ['-I', str(adreno740_dir), '-I', str(adreno_metal_dir), '-Wno-overloaded-virtual'])
    make_late_macho(accel_obj, accel_late, '__GLOBAL__sub_I_NativeAdrenoAccelerator.cpp')

    # ---------- Sensors (SLPI / SSC + HID orientation bridge) — ported from j716f package/sensors ----------
    sensors_qrtr_src = sensors_dir / 'J716fQrtrCore.c'
    sensors_ext4_src = sensors_dir / 'J716fExt4Ro.c'
    sensors_frpc_src = sensors_dir / 'J716fFastRpcCore.c'
    sensors_probe_src = sensors_dir / 'J716fSlpiProbe.cpp'
    sensors_qrtr_obj = OUT / 'J716fQrtrCore.o'
    sensors_ext4_obj = OUT / 'J716fExt4Ro.o'
    sensors_frpc_obj = OUT / 'J716fFastRpcCore.o'
    sensors_probe_obj = OUT / 'J716fSlpiProbe.o'
    compile_c(sensors_qrtr_src, sensors_qrtr_obj, ['-I', str(sensors_dir)])
    compile_c(sensors_ext4_src, sensors_ext4_obj, ['-I', str(sensors_dir)])
    compile_c(sensors_frpc_src, sensors_frpc_obj, ['-I', str(sensors_dir)])
    compile_cxx(sensors_probe_src, sensors_probe_obj, ['-I', str(sensors_dir), '-I', str(audio_dir), '-I', str(input_dir), '-I', str(audio_smmu_inc)])
    emb_fs_src = OUT / 'Opd2101SlpiVendorFs.c'
    emb_fs_obj = OUT / 'Opd2101SlpiVendorFs.o'
    emb_root = Path('/mnt/d/macos/porting/opd2101/cache/slpi-vendor-sensors')
    emb_lines = [
        '/* Auto-generated OPD2101 read-only sensor configs for SLPI apps_std */',
        '#include <stdint.h>',
        'struct Opd2101EmbFile { const char *path; const uint8_t *data; uint32_t size; };',
    ]
    emb_entries: list[tuple[str, str, int]] = []
    if emb_root.is_dir():
        idx = 0
        for fp in sorted(emb_root.rglob('*')):
            if not fp.is_file():
                continue
            rel = '/' + fp.relative_to(emb_root).as_posix()
            blob = fp.read_bytes()
            sym = f'opd_slpi_emb_{idx}'
            idx += 1
            if blob:
                emb_lines.append(f'static const uint8_t {sym}[] = {{{",".join(str(b) for b in blob)}}};')
            else:
                emb_lines.append(f'static const uint8_t {sym}[1] = {{0}};')
            emb_entries.append((rel, sym, len(blob)))
    emb_lines.append('const struct Opd2101EmbFile opd2101_slpi_emb_files[] = {')
    for rel, sym, sz in emb_entries:
        c_rel = rel.replace('\\', '\\\\').replace('"', '\\"')
        emb_lines.append(f'    {{"{c_rel}", {sym}, {sz}u}},')
    if not emb_entries:
        emb_lines.append('    {0, 0, 0u},')
    emb_lines.append('};')
    emb_lines.append(f'const uint32_t opd2101_slpi_emb_file_count = {len(emb_entries)}u;')
    emb_fs_src.write_text('\n'.join(emb_lines) + '\n', encoding='utf-8')
    compile_c(emb_fs_src, emb_fs_obj, [])
    sensors_objs = [sensors_qrtr_obj, sensors_ext4_obj, sensors_frpc_obj, sensors_probe_obj, emb_fs_obj]

    video_dir = ROOT / 'package/video'
    camera_dir = ROOT / 'package/camera'
    venus_src = video_dir / 'Opd2101VenusProbe.cpp'
    iris_media_src = video_dir / 'Opd2101IrisMedia.cpp'
    iris_iova_src = video_dir / 'IrisIova.c'
    iris_mmu_src = video_dir / 'IrisMmu.c'
    vt_paravirt_src = video_dir / 'VtParavirt.cpp'
    vt_host_src = video_dir / 'VtHost.cpp'
    cam_src = camera_dir / 'Opd2101CamProbe.cpp'
    cam_service_src = camera_dir / 'Opd2101CameraService.cpp'
    venus_obj = OUT / 'Opd2101VenusProbe.o'
    iris_media_obj = OUT / 'Opd2101IrisMedia.o'
    iris_iova_obj = OUT / 'IrisIova.o'
    iris_mmu_obj = OUT / 'IrisMmu.o'
    vt_paravirt_obj = OUT / 'VtParavirt.o'
    vt_paravirt_late = OUT / 'VtParavirt.late.o'
    vt_host_obj = OUT / 'VtHost.o'
    cam_obj = OUT / 'Opd2101CamProbe.o'
    cam_service_obj = OUT / 'Opd2101CameraService.o'
    cam_service_late = OUT / 'Opd2101CameraService.late.o'
    thermal_src = ROOT / 'package/power/Opd2101Thermal.cpp'
    als_hid_src = ROOT / 'package/sensors/Opd2101AlsHid.cpp'
    thermal_obj = OUT / 'Opd2101Thermal.o'
    als_hid_obj = OUT / 'Opd2101AlsHid.o'
    vt_flags = ['-I', str(video_dir), '-I', str(audio_smmu_inc), '-DQCOM_IRIS_HEAP_TABLES']
    compile_c(iris_iova_src, iris_iova_obj, ['-I', str(video_dir), '-I', str(audio_smmu_inc)])
    compile_c(iris_mmu_src, iris_mmu_obj, ['-I', str(video_dir), '-I', str(audio_smmu_inc)])
    compile_cxx(venus_src, venus_obj, ['-I', str(audio_dir), '-I', str(usb_dir), '-I', str(video_dir), '-I', str(audio_smmu_inc)])
    compile_cxx(iris_media_src, iris_media_obj, vt_flags)
    compile_cxx(vt_paravirt_src, vt_paravirt_obj, vt_flags)
    make_late_macho(vt_paravirt_obj, vt_paravirt_late, '__GLOBAL__sub_I_VtParavirt.cpp')
    compile_cxx(vt_host_src, vt_host_obj, vt_flags)
    compile_cxx(cam_src, cam_obj, ['-I', str(usb_dir), '-I', str(ROOT / 'package/display'), '-I', str(camera_dir)])
    compile_cxx(cam_service_src, cam_service_obj, ['-I', str(camera_dir)])
    make_late_macho(cam_service_obj, cam_service_late, '__GLOBAL__sub_I_Opd2101CameraService.cpp')
    compile_cxx(thermal_src, thermal_obj, [])
    compile_cxx(als_hid_src, als_hid_obj, ['-I', str(ROOT / 'package/sensors')])
    media_objs = [iris_iova_obj, iris_mmu_obj, venus_obj, iris_media_obj, vt_paravirt_late, vt_host_obj, cam_obj, cam_service_late, thermal_obj, als_hid_obj]

    archive = OUT / 'libNativeLegacyDisplay.late.a'
    archive.unlink(missing_ok=True)
    members = [bindings_obj, legacy_late, presenter_late, keystore_late, hid_late, xdci_late, display_probe_obj, dpu_scanout_obj, keystore_probe_obj, cpufreq_obj, sleep_obj, power_ctl_obj, rtc_obj, rpmh_obj, usb_cdc_obj, usb_probe_obj, usb_stubs_obj, hid_probe_obj, touch_state_obj, buttons_obj, touch_obj, geni_spi_obj, backlight_late, geni_i2c_obj, audio_obj, pcie_obj, pcie_alioth_obj, *audio_stack_c_objs, audio_stack_probe_obj, audio_stack_service_late, OUT / 'Opd2101AudioShim.o']
    if fw_obj is not None:
        members.append(fw_obj)
    members.append(battery_late)
    members.extend(gpu_objs)
    members.extend(wcn_objs)
    members.extend(sensors_objs)
    members.extend(media_objs)
    members.append(accel_late)
    run([ar, 'rcs', archive, *members])

    tracked = [legacy_src, presenter_src, keystore_src, board_display_src, dpu_scanout_src, board_keystore_src, cpufreq_src, sleep_src, rpmh_src, usb_cdc_src, usb_stubs_src, hid_src, hid_probe_src, touch_state_src, buttons_src, touch_src, geni_spi_src, battery_src, backlight_src, geni_i2c_src, audio_src, pcie_src, pcie_alioth_src, *audio_stack_c_srcs, audio_stack_probe_src, audio_stack_service_src, wcn_uart_src, wcn_mhi_src, wcn_qrtr_src, wcn_bt_sk_src, wcn_probe_src, sensors_qrtr_src, sensors_ext4_src, sensors_frpc_src, sensors_probe_src, venus_src, iris_media_src, vt_paravirt_src, vt_host_src, cam_src, cam_service_src, thermal_src, als_hid_src]
    report = {
        'archive_sha256': sha256_file(archive),
        'source_sha256': {os.path.relpath(p, ROOT): sha256_file(p) for p in tracked},
        'generated_abi_sha256': sha256_file(header),
        'kernelcache_sha256': sha256_file(kc_path),
        'legacy_vptr': hex(legacy_vptr),
        'bindings_count': len(bindings),
    }
    (OUT / 'build-report.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(f'opd2101-display-keystore: PASS ({len(members)} objects, archive={archive.stat().st_size} B)')


if __name__ == '__main__':
    main()
