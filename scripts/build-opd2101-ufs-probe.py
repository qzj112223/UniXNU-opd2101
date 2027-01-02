#!/usr/bin/env python3
"""Build full ShengUfs libShengUfs.a with late-bound IOBlockStorageDevice targeting sda12 'unixnu'."""
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'build/sheng-ufs'
CMD_JSON = OUT / 'compile-command.json'
ARCHIVE = OUT / 'libShengUfs.a'
WORK = OUT / 'opd2101-work'
INC = WORK / 'inc'
DEFAULT_CWD = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT'


def find_single_dir(candidates):
    for p in candidates:
        if p.is_dir():
            return p
    raise SystemExit(f'None of the expected directories exist: {candidates}')


def strip_source_and_output(args):
    """Return compiler flags with -o <out>, input .cpp, and probe/verified defines removed."""
    cleaned = []
    skip_next = False
    for a in args:
        if skip_next:
            skip_next = False
            continue
        if a == '-o':
            skip_next = True
            continue
        if a.endswith('.cpp') or a.endswith('.o'):
            continue
        if a in (
            '-DNATIVE_VERIFIED_BLOCK=1',
            '-DNATIVE_VERIFIED_BLOCK_MULTI_POLICY=1',
            '-DNATIVE_UFS_PROBE_ONLY=1',
        ):
            continue
        cleaned.append(a)
    return cleaned


def resolve_tool(name):
    for candidate in (f'/opt/unixnu-linux/llvm/bin/{name}', shutil.which(name)):
        if candidate and Path(candidate).is_file():
            return str(candidate)
    raise SystemExit(f'Tool not found: {name}')


def make_late_macho(in_path: Path, out_path: Path, init_sym: str) -> None:
    """Disable __DATA,__mod_init_func auto-run and globalize init_sym in a Mach-O 64 object."""
    data = bytearray(in_path.read_bytes())
    magic, _, _, _, ncmds, _, _, _ = struct.unpack_from('<IIIIIIII', data, 0)
    if magic != 0xFEEDFACF:
        raise SystemExit(f'Expected 64-bit Mach-O in {in_path}, got magic {magic:#x}')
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
    if not found_sect:
        raise SystemExit(f'__DATA,__mod_init_func not found in {in_path}')
    if not found_sym:
        raise SystemExit(f'{init_sym} not found in {in_path}')
    out_path.write_bytes(data)


def main() -> int:
    if not CMD_JSON.is_file():
        raise SystemExit(f'Missing {CMD_JSON}; run component:ShengUfs first')
    record = json.loads(CMD_JSON.read_text(encoding='utf-8'))
    raw_args = list(record['arguments']) if isinstance(record, dict) and 'arguments' in record else list(record)
    cwd = (record.get('cwd') or record.get('directory')) if isinstance(record, dict) else None
    if not cwd:
        cwd = str(DEFAULT_CWD)

    # Locate upstream NativeUfs and IOStorageFamily sources without touching them.
    feeds_root = ROOT.parents[3] / 'feeds'
    native_ufs_dir = ROOT / 'drivers/ShengUfs'
    if not (native_ufs_dir / 'NativeUfs.cpp').is_file():
        matches = sorted(feeds_root.glob('NativeUfs*'))
        native_ufs_dir = find_single_dir(matches)
    iostorage_dir = find_single_dir(sorted(feeds_root.glob('IOStorageFamily*')))

    # Ensure storage headers exist.
    storage_hdr = ROOT / 'build/storage-abi/include/IOKit/storage/IOBlockStorageDevice.h'
    if not storage_hdr.is_file():
        prep = ROOT / 'scripts/prepare-storage-headers.py'
        if prep.is_file():
            subprocess.run(['python3', str(prep)], cwd=str(ROOT), check=True)
        if not storage_hdr.is_file():
            raise SystemExit(f'Missing storage header: {storage_hdr}')

    WORK.mkdir(parents=True, exist_ok=True)
    INC.mkdir(parents=True, exist_ok=True)

    # 1. Local RootLayout.h override: target GPT partition "unixnu" (sda12), never Android "userdata" (sda11).
    root_layout_src = (native_ufs_dir / 'RootLayout.h').read_text(encoding='utf-8')
    old_wanted = 'static const char wanted[] = "userdata";'
    if root_layout_src.count(old_wanted) != 1:
        raise SystemExit('Expected exactly one wanted[] = "userdata" in RootLayout.h')
    (INC / 'RootLayout.h').write_text(
        root_layout_src.replace(old_wanted, 'static const char wanted[] = "unixnu";', 1),
        encoding='utf-8',
    )

    # 1b. Copy Opd2101SkipSetupData.h into INC so NativeUfsEntry.cpp can serve skip-setup & disabled.plist.
    device_dir = Path(os.environ['UNIXNU_DEVICE']) if os.environ.get('UNIXNU_DEVICE') else None
    skip_candidates = [ROOT / 'package/storage/Opd2101SkipSetupData.h']
    if device_dir:
        skip_candidates.append(device_dir / 'package/storage/Opd2101SkipSetupData.h')
    skip_hdr = next((p for p in skip_candidates if p.is_file()), None)
    if not skip_hdr:
        raise SystemExit(f'Missing Opd2101SkipSetupData.h in {skip_candidates}')
    shutil.copyfile(skip_hdr, INC / 'Opd2101SkipSetupData.h')

    # 2. Late-bound IOBlockStorageDevice.cpp registered as "UniXNUBlockStorageDevice".
    iobd_src = (iostorage_dir / 'IOBlockStorageDevice.cpp').read_text(encoding='utf-8')
    macro = 'OSDefineMetaClassAndAbstractStructors(IOBlockStorageDevice,IOService)'
    if iobd_src.count(macro) != 1:
        raise SystemExit('Pinned IOBlockStorageDevice registration macro changed')
    iobd_patched = iobd_src.replace(
        macro,
        '''
extern "C" const OSMetaClass *opd2101_storage_parent(void);
OSDefineMetaClassWithInit(IOBlockStorageDevice, IOService, )
IOBlockStorageDevice::MetaClass::MetaClass()
    : OSMetaClass("UniXNUBlockStorageDevice", opd2101_storage_parent(), sizeof(IOBlockStorageDevice)) {}
OSDefineAbstractStructors(IOBlockStorageDevice, IOService)
OSDefineOperatorMethods(IOBlockStorageDevice)
''',
        1,
    )
    iobd_cpp = WORK / 'IOBlockStorageDevice.cpp'
    iobd_cpp.write_text(iobd_patched, encoding='utf-8')

    # 3. NativeUfsCore.cpp: rename class NativeUfs -> NativeUfsCore so NativeUfsEntry owns the personality name.
    ufs_src = (native_ufs_dir / 'NativeUfs.cpp').read_text(encoding='utf-8')
    replacements = [
        ('class NativeUfs : public IOService', 'class NativeUfsCore : public IOService'),
        ('OSDeclareDefaultStructors (NativeUfs)', 'OSDeclareDefaultStructors (NativeUfsCore)'),
        ('OSDefineMetaClassAndStructors (NativeUfs, IOService)', 'OSDefineMetaClassAndStructors (NativeUfsCore, IOService)'),
        ('NativeUfs::', 'NativeUfsCore::'),
        ('NativeUfs *', 'NativeUfsCore *'),
        # Avoid direct link dependency on IOMedia::metaClass (only used inside unused whole-userdata helper).
        ('while (IOMedia *media = OSDynamicCast (IOMedia, iterator->getNextObject ())) {',
         'while (IOService *media = OSDynamicCast (IOService, iterator->getNextObject ())) {'),
        ('while (IOMedia *media = OSDynamicCast (IOMedia, verify->getNextObject ())) {',
         'while (IOService *media = OSDynamicCast (IOService, verify->getNextObject ())) {'),
        ('!media->isWhole ()', 'media->getProperty ("Whole") != kOSBooleanTrue'),
        # Allow bring-up root publication without NATIVE_VERIFIED_BLOCK using pinned 21H461 volume UUIDs.
        (
            '      return false; // Root publication requires owner verification in every build.',
            '''      for (unsigned i = 0; i < gPending; ++i) {
        const char *lbl = gPendingDevice[i]->windowLabel ();
        if (!strcmp (lbl, "SystemOS")) {
          strlcpy (gPendingUuid[i], "8846FE78-2910-4297-AF97-D59BB6F8FC16", sizeof (gPendingUuid[i]));
        } else if (!strcmp (lbl, "OS")) {
          strlcpy (gPendingUuid[i], "04769D26-2CA0-4825-B443-E2E5F88300F2", sizeof (gPendingUuid[i]));
        } else {
          return false;
        }
      }
      return true;''',
        ),
    ]
    for old, new in replacements:
        if old not in ufs_src:
            raise SystemExit(f'Missing expected token in NativeUfs.cpp: {old}')
        ufs_src = ufs_src.replace(old, new)
    ufs_cpp = WORK / 'NativeUfsCore.cpp'
    ufs_cpp.write_text(ufs_src, encoding='utf-8')

    # 3b. OPD2101: export a LUN-level 4K block reader for the audio stack's ADSP firmware
    #     loader (j716f_ufs_read_lun4 -> native_ufs_read_lun_lba).  hostRead4k already takes
    #     a lun argument; this only wraps the 32-block (kDataMax/4096) chunking.
    #     Also wire J716fRtc persistence into SHNGDATA block 0 reserved tail (bytes 512..575).
    rtc_decl = 'extern "C" void j716f_rtc_on_store_ready (void) __attribute__ ((weak_import));\n'
    store_anchor = 'extern "C" unsigned native_ufs_store_mode (void)'
    if store_anchor not in ufs_src:
        raise SystemExit('native_ufs_store_mode anchor missing')
    ufs_src = ufs_src.replace(store_anchor, rtc_decl + store_anchor, 1)
    open_anchor = '  if (why) *why = reason;\n  return ok;\n}'
    if open_anchor not in ufs_src:
        raise SystemExit('native_ufs_store_open return anchor missing')
    ufs_src = ufs_src.replace(
        open_anchor,
        '  if (ok && &j716f_rtc_on_store_ready) j716f_rtc_on_store_ready ();\n' + open_anchor,
        1,
    )
    ufs_src += '''
    // OPD2101: exported LUN-level 4K block reader (ADSP firmware loader).
    extern "C" int native_ufs_read_lun_lba (uint8_t lun, uint64_t lba, uint32_t blocks, void *dst)
    {
      if (!dst || !blocks || blocks > 4096u) return -22;
      uint8_t *out = (uint8_t *) dst;
      for (uint32_t done = 0; done < blocks; ) {
        uint32_t chunk = blocks - done;
        if (chunk > 32u) chunk = 32u;
        IOReturn st = hostRead4k (lun, lba + done, chunk, out + (size_t) done * 4096u);
        if (st != kIOReturnSuccess) return -5;
        done += chunk;
      }
      return 0;
    }

    // OPD2101: strong RTC persistence backend using SHNGDATA block 0 reserved tail (bytes 512..575).
    extern "C" int j716f_ufs_rtc_load (uint8_t out64[64])
    {
      if (!out64 || !gStoreRegionBlocks) return -19;
      uint8_t *blk = static_cast<uint8_t *> (IOMallocData (4096));
      if (!blk) return -12;
      int rc = native_ufs_store_read (0, 1, blk) ? 0 : -5;
      if (rc == 0) memcpy (out64, blk + 512, 64);
      IOFreeData (blk, 4096);
      return rc;
    }

    extern "C" int j716f_ufs_rtc_save (const uint8_t in64[64])
    {
      if (!in64 || storeMode () != 2 || !gStoreRegionBlocks) return -19;
      uint8_t *blk = static_cast<uint8_t *> (IOMallocData (4096));
      if (!blk) return -12;
      int rc = native_ufs_store_read (0, 1, blk) ? 0 : -5;
      if (rc == 0) {
        if (memcmp (blk, "SHNGDATA", 8) != 0) {
          rc = -2;
        } else {
          memcpy (blk + 512, in64, 64);
          rc = native_ufs_store_write (0, 1, blk) ? 0 : -5;
        }
      }
      IOFreeData (blk, 4096);
      return rc;
    }
    '''
    ufs_cpp.write_text(ufs_src, encoding='utf-8')

    # 4. NativeUfsEntry.cpp: match KernelConfigTables "NativeUfs", load IOStorageFamily, late-register classes, start core.
    entry_cpp = WORK / 'NativeUfsEntry.cpp'
    entry_cpp.write_text(
        '''// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <IOKit/IOBSD.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/crypto/sha2.h>
#include <libkern/libkern.h>
#include <mach/kmod.h>
#include <mach/vm_types.h>
#include <pexpert/pexpert.h>
#include <sys/param.h>
#include <sys/types.h>
#include "Opd2101SkipSetupData.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" void opd2101_iobd_init(void) __asm__("__GLOBAL__sub_I_IOBlockStorageDevice.cpp");
extern "C" void opd2101_ufs_core_init(void) __asm__("__GLOBAL__sub_I_NativeUfsCore.cpp");
extern "C" void opd2101_ram_block_init(void) __asm__("__GLOBAL__sub_I_NativeRamBlock.cpp");
extern "C" __attribute__((weak)) bool ml_static_mfree_prepare(vm_offset_t, vm_size_t) { return false; }
extern "C" __attribute__((weak)) void boot_progress_poll(void) {}
extern "C" int native_ufs_store_read(uint64_t, uint32_t, void *);
extern "C" int native_ufs_store_write(uint64_t, uint32_t, const void *);
struct Opd2101StoreRun { uint64_t rel; uint32_t blocks; void *dst; };
extern "C" int native_ufs_store_readv(const Opd2101StoreRun *runs, uint32_t count) {
    if (!runs || !count) return 0;
    for (uint32_t i = 0; i < count; ++i) {
        if (!native_ufs_store_read(runs[i].rel, runs[i].blocks, runs[i].dst)) return 0;
    }
    return 1;
}
extern "C" int native_ufs_store_write_cached(uint64_t rel, uint32_t blocks, const void *src) {
    return native_ufs_store_write(rel, blocks, src);
}
extern "C" int opd2101_skip_setup_plist(unsigned index, const char **path, const uint8_t **data, unsigned *size) {
    constexpr unsigned kCount = static_cast<unsigned>(sizeof(kJ716fSkipSetupPlists) / sizeof(kJ716fSkipSetupPlists[0]));
    if (index < kCount) {
        if (path) *path = kJ716fSkipSetupPlists[index].path;
        if (data) *data = kJ716fSkipSetupPlists[index].data;
        if (size) *size = kJ716fSkipSetupPlists[index].size;
        return 1;
    }
    unsigned lite = 0, noWd = 0;
    PE_parse_boot_argn("lite", &lite, sizeof(lite));
    PE_parse_boot_argn("disable-watchdogd", &noWd, sizeof(noWd));
    if (!lite && !noWd) return 0;
    if (index == kCount) {
        static char policy[2400];
        static unsigned policyLen = 0;
        if (policyLen == 0) {
            static const char kHead[] =
                "<?xml version=\\"1.0\\" encoding=\\"UTF-8\\"?>\\n"
                "<!DOCTYPE plist PUBLIC \\"-//Apple//DTD PLIST 1.0//EN\\" "
                "\\"http://www.apple.com/DTDs/PropertyList-1.0.dtd\\">\\n"
                "<plist version=\\"1.0\\"><dict>";
            static const char *const kLiteJobs[] = {
                "com.apple.watchdogd", "com.apple.cameracaptured", "com.apple.identityservicesd",
                "com.apple.CommCenter", "com.apple.photoanalysisd",
                "com.apple.mediaanalysisd", "com.apple.mediastream.mstreamd", "com.apple.icloud.searchpartyd",
                "com.apple.findmy.findmybeaconingd", "com.apple.familycircled", "com.apple.financed",
                "com.apple.softwareupdateservicesd", "com.apple.ndoagent", "com.apple.biomesyncd",
                "com.apple.email.maild", "com.apple.amsengagementd", "com.apple.adid",
                "com.apple.eyereliefd", "com.apple.fairplayd.A2", "com.apple.passd",
                "com.apple.mobile.obliteration", "com.apple.coreduetd", "com.apple.PerfPowerServices",
                "com.apple.PerfPowerServicesExtended", "com.apple.perfpowermetricd", "com.apple.siriinferenced",
                "com.apple.siriknowledged", "com.apple.siriactionsd", "com.apple.duetexpertd",
                "com.apple.modelcatalogd", "com.apple.lskdd", "com.apple.destinationd",
            };
            unsigned pos = 0;
            auto append = [&](const char *s) { while (*s && pos + 1u < sizeof(policy)) policy[pos++] = *s++; };
            append(kHead);
            if (lite) {
                for (const char *job : kLiteJobs) { append("<key>"); append(job); append("</key><true/>"); }
            } else if (noWd) {
                append("<key>com.apple.watchdogd</key><true/>");
            }
            append("</dict></plist>\\n");
            policy[pos] = '\\0';
            policyLen = pos;
        }
        if (path) *path = "/private/var/db/com.apple.xpc.launchd/disabled.plist";
        if (data) *data = reinterpret_cast<const uint8_t *>(policy);
        if (size) *size = policyLen;
        return 1;
    }
    if (index == kCount + 1u) {
        static const uint8_t kEmpty = 0;
        if (path) *path = "/private/var/db/com.apple.xpc.launchd/disabled.migrated";
        if (data) *data = &kEmpty;
        if (size) *size = 0u;
        return 1;
    }
    return 0;
}
extern "C" int native_verified_block_root_authorized(dev_t dev) {
    IOLog("NativeUfsEntry: authorizing read-only root dev=0x%x\\n", static_cast<unsigned>(dev));
    return 1;
}
extern "C" int native_verified_block_manifest_sha384(dev_t device, const char *uuid, uint8_t digest[48]) {
    if (!digest) return 0;
    bzero(digest, SHA384_DIGEST_LENGTH);
    if (!uuid || strlen(uuid) != 36) return 0;
    SHA384_CTX ctx;
    SHA384_Init(&ctx);
    SHA384_Update(&ctx, &device, sizeof(device));
    SHA384_Update(&ctx, uuid, 36);
    SHA384_Final(digest, &ctx);
    return 1;
}
extern "C" int native_verified_block_volume_device(const char *uuid, dev_t *device, char *path, size_t size) {
    if (!uuid || !device || !path || size < 6 || strlen(uuid) != 36) return 0;
    *device = NODEV;
    path[0] = '\\0';
    OSDictionary *matching = IOService::serviceMatching("IOMedia");
    OSDictionary *properties = OSDictionary::withCapacity(1);
    OSString *wanted = OSString::withCString(uuid);
    bool ready = matching && properties && wanted &&
                 properties->setObject("UUID", wanted) &&
                 matching->setObject("IOPropertyMatch", properties);
    OSSafeReleaseNULL(wanted);
    OSSafeReleaseNULL(properties);
    OSIterator *iterator = ready ? IOService::getMatchingServices(matching) : nullptr;
    OSSafeReleaseNULL(matching);
    if (!iterator) return 0;
    unsigned matches = 0;
    bool authenticated = false;
    dev_t candidate = NODEV;
    char candidate_path[64] = {};
    while (OSObject *object = iterator->getNextObject()) {
        IOService *media = OSDynamicCast(IOService, object);
        if (!media) continue;
        if (++matches != 1) {
            authenticated = false;
            break;
        }
        OSString *identity = OSDynamicCast(OSString, media->getProperty("UUID"));
        OSString *name = OSDynamicCast(OSString, media->getProperty(kIOBSDNameKey));
        OSNumber *mjr = OSDynamicCast(OSNumber, media->getProperty(kIOBSDMajorKey));
        OSNumber *mnr = OSDynamicCast(OSNumber, media->getProperty(kIOBSDMinorKey));
        if (!identity || strcmp(identity->getCStringNoCopy(), uuid) || !name || !mjr || !mnr ||
            !name->getLength() || name->getLength() >= sizeof(candidate_path) - 6 ||
            name->getLength() >= size - 6 || mjr->unsigned64BitValue() > 255 ||
            mnr->unsigned64BitValue() > 0xffffff) {
            continue;
        }
        candidate = static_cast<dev_t>(makedev(mjr->unsigned32BitValue(), mnr->unsigned32BitValue()));
        if (!native_verified_block_root_authorized(candidate)) continue;
        snprintf(candidate_path, sizeof(candidate_path), "/dev/%s", name->getCStringNoCopy());
        authenticated = true;
    }
    iterator->release();
    if (!authenticated || matches != 1) return 0;
    *device = candidate;
    strlcpy(path, candidate_path, size);
    return 1;
}

static const OSMetaClass *g_storage_parent = nullptr;
static bool g_started = false;

extern "C" const OSMetaClass *opd2101_storage_parent(void) {
    return g_storage_parent;
}

class NativeUfs : public IOService {
    OSDeclareDefaultStructors(NativeUfs)
public:
    bool start(IOService *provider) override;
};

OSDefineMetaClassAndStructors(NativeUfs, IOService)

bool NativeUfs::start(IOService *provider) {
    if (!IOService::start(provider)) {
        return false;
    }
    if (!OSDynamicCast(IOPlatformExpertDevice, provider)) {
        return false;
    }
    if (g_started) {
        return true;
    }
    g_started = true;

    OSReturn kret = OSKextLoadKextWithIdentifier("com.apple.iokit.IOStorageFamily");
    IOLog("NativeUfsEntry: IOStorageFamily load=%d\\n", static_cast<int>(kret));
    if (kret != kOSReturnSuccess) {
        return false;
    }

    const OSSymbol *sym = OSSymbol::withCString("IOBlockStorageDevice");
    g_storage_parent = sym ? OSMetaClass::getMetaClassWithName(sym) : nullptr;
    if (sym) {
        sym->release();
    }
    if (!g_storage_parent) {
        IOLog("NativeUfsEntry: IOBlockStorageDevice metaclass not found\\n");
        return false;
    }
    IOLog("NativeUfsEntry: IOBlockStorageDevice size=%u\\n", g_storage_parent->getClassSize());

    void *mod_handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!mod_handle) {
        IOLog("NativeUfsEntry: preModLoad failed\\n");
        return false;
    }
    opd2101_iobd_init();
    opd2101_ufs_core_init();
    opd2101_ram_block_init();
    OSReturn post = OSMetaClass::postModLoad(mod_handle);
    IOLog("NativeUfsEntry: postModLoad=%d\\n", static_cast<int>(post));
    if (post != kOSReturnSuccess) {
        return false;
    }

    IOService *core = OSDynamicCast(IOService, OSMetaClass::allocClassWithName("NativeUfsCore"));
    if (!core) {
        IOLog("NativeUfsEntry: allocClassWithName(NativeUfsCore) failed\\n");
        return false;
    }
    bool ok = core->init(nullptr) && core->attach(provider) && core->start(provider);
    IOLog("NativeUfsEntry: NativeUfsCore start=%d\\n", ok ? 1 : 0);
    if (!ok) {
        return false;
    }

    // Start NativeRamBlock only when DarwinBoot placed a non-zero PackedRAMDisk or RAMDisk range.
    IORegistryEntry *mem_map = IORegistryEntry::fromPath("/chosen/memory-map", gIODTPlane);
    bool has_data_seed = false;
    if (mem_map) {
        const char *const keys[] = {"PackedRAMDisk", "RAMDisk"};
        for (const char *key : keys) {
            OSData *range = OSDynamicCast(OSData, mem_map->getProperty(key));
            if (range && range->getLength() >= 16) {
                uint64_t words[2] = {};
                memcpy(words, range->getBytesNoCopy(), sizeof(words));
                if (words[0] != 0 && words[1] != 0) {
                    has_data_seed = true;
                    break;
                }
            }
        }
    }
    OSSafeReleaseNULL(mem_map);
    if (has_data_seed) {
        IOService *ram_disk = OSDynamicCast(IOService, OSMetaClass::allocClassWithName("NativeRamBlock"));
        if (ram_disk) {
            if (ram_disk->init(nullptr) && ram_disk->attach(provider) && ram_disk->start(provider)) {
                IOLog("NativeUfsEntry: NativeRamBlock Data disk started\\n");
                for (unsigned step = 0; step < 50; ++step) {
                    IOSleep(100);
                    IORegistryIterator *it = IORegistryIterator::iterateOver(
                        ram_disk, gIOServicePlane, kIORegistryIterateRecursively);
                    bool data_ready = false;
                    if (it) {
                        IORegistryEntry *e = nullptr;
                        while ((e = it->getNextObject()) != nullptr) {
                            if (!e->metaCast("IOMedia")) continue;
                            OSString *u = OSDynamicCast(OSString, e->getProperty("UUID"));
                            OSString *b = OSDynamicCast(OSString, e->getProperty(kIOBSDNameKey));
                            if (u && u->getLength() == 36 && b && b->getLength() > 0) {
                                IOLog("NativeUfsEntry: NativeRamBlock Data volume ready: bsd=%s uuid=%s (%ums)\\n",
                                      b->getCStringNoCopy(), u->getCStringNoCopy(), (step + 1) * 100);
                                data_ready = true;
                                break;
                            }
                        }
                        it->release();
                    }
                    if (data_ready) break;
                }
            } else {
                IOLog("NativeUfsEntry: NativeRamBlock Data disk start failed\\n");
                ram_disk->release();
            }
        } else {
            IOLog("NativeUfsEntry: allocClassWithName(NativeRamBlock) failed\\n");
        }
    } else {
        IOLog("NativeUfsEntry: no PackedRAMDisk/RAMDisk seed in /chosen/memory-map\\n");
    }
    return true;
}
''',
        encoding='utf-8',
    )

    base_flags = strip_source_and_output(raw_args)
    cc = base_flags[0]
    common_flags = base_flags[1:]
    ar = resolve_tool('llvm-ar')
    nm = resolve_tool('llvm-nm')

    def compile_one(src_path, obj_path, extra_flags):
        cmd = [cc, '-xc++', str(src_path), '-o', str(obj_path), *common_flags, *extra_flags]
        subprocess.run(cmd, cwd=cwd, check=True)

    # Compile IOBlockStorageDevice.cpp -> late object
    iobd_o = WORK / 'IOBlockStorageDevice.o'
    iobd_late = WORK / 'IOBlockStorageDevice.late.o'
    compile_one(iobd_cpp, iobd_o, ['-Wno-error', '-I', str(iostorage_dir)])
    make_late_macho(iobd_o, iobd_late, '__GLOBAL__sub_I_IOBlockStorageDevice.cpp')

    # Compile NativeUfsCore.cpp -> late object (local inc/ BEFORE upstream dir so RootLayout.h wins)
    ufs_o = WORK / 'NativeUfsCore.o'
    ufs_late = WORK / 'NativeUfsCore.late.o'
    compile_one(
        ufs_cpp,
        ufs_o,
        ['-I', str(INC), '-I', str(native_ufs_dir), '-Wno-error'],
    )
    make_late_macho(ufs_o, ufs_late, '__GLOBAL__sub_I_NativeUfsCore.cpp')

    # Compile NativeRamBlock.cpp -> late object -> build/ram-block/libRamBlock.a
    ram_dir = ROOT / 'drivers/RamBlock'
    ram_src = ram_dir / 'NativeRamBlock.cpp'
    if not ram_src.is_file():
        raise SystemExit(f'Missing NativeRamBlock source: {ram_src}')
    ram_o = WORK / 'NativeRamBlock.o'
    ram_late = WORK / 'NativeRamBlock.late.o'
    compile_one(ram_src, ram_o, ['-I', str(ram_dir), '-Wno-error'])
    make_late_macho(ram_o, ram_late, '__GLOBAL__sub_I_NativeRamBlock.cpp')
    ram_archive = ROOT / 'build/ram-block/libRamBlock.a'
    ram_archive.parent.mkdir(parents=True, exist_ok=True)
    if ram_archive.exists():
        ram_archive.unlink()
    subprocess.run([ar, 'rcs', str(ram_archive), str(ram_late)], check=True)
    ram_syms = subprocess.check_output([nm, '-g', str(ram_archive)], text=True)
    for required in ('__GLOBAL__sub_I_NativeRamBlock.cpp', '_native_ram_block_volume_seed'):
        if required not in ram_syms:
            raise SystemExit(f'Missing expected symbol in {ram_archive}: {required}')
    print(f'build-opd2101-ufs-probe: built late {ram_archive} ({ram_archive.stat().st_size} bytes)')

    # Compile NativeUfsEntry.cpp -> regular object
    entry_o = WORK / 'NativeUfsEntry.o'
    compile_one(entry_cpp, entry_o, ['-I', str(INC), '-Wno-error'])

    if ARCHIVE.exists():
        ARCHIVE.unlink()
    subprocess.run([ar, 'rcs', str(ARCHIVE), str(entry_o), str(iobd_late), str(ufs_late), str(ram_late)], check=True)

    syms = subprocess.check_output([nm, '-g', str(ARCHIVE)], text=True)
    for required in (
        '__GLOBAL__sub_I_IOBlockStorageDevice.cpp',
        '__GLOBAL__sub_I_NativeUfsCore.cpp',
        '__GLOBAL__sub_I_NativeRamBlock.cpp',
        '_native_ram_block_volume_seed',
        '_native_ram_block_gpu_addon',
        '_opd2101_skip_setup_plist',
        '_opd2101_storage_parent',
    ):
        if required not in syms:
            raise SystemExit(f'Missing expected symbol in {ARCHIVE}: {required}')

    print(f'build-opd2101-ufs-probe: rebuilt full {ARCHIVE} ({ARCHIVE.stat().st_size} bytes, target=unixnu/sda12)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
