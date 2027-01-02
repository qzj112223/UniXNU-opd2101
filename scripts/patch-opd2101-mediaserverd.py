#!/usr/bin/env python3
"""Insert an LC_LOAD_DYLIB into the stock iPadOS 17.7.11 (21H461) /usr/sbin/mediaserverd and
re-hash its ad-hoc CodeDirectory in place (no macOS codesign needed).

usage: patch-opd2101-mediaserverd.py IMAGE --dylib /usr/libexec/libopd2101camhook.dylib \
           --output OUT [--report OUT.json]

The stock binary is extracted from the SHNGROOT OS APFS image (usr/sbin/mediaserverd,
UF_COMPRESSED, 210,592 B, arm64, ios 17.7, ad-hoc SHA-256 4 KiB-page CodeDirectory).
The new load command goes into the zero padding between the end of the load commands
(32 + sizeofcmds = 3344) and the first section (18952): 15,608 B of room, a 64-byte
dylib_command fits.  Only page 0 changes, so the CodeDirectory page hashes are rebuilt
exactly like native_ios17.py resign_adhoc() does for bluetoothd; the entitlements
(special slots -2/-5/-7) are verified untouched.
"""
import argparse
import hashlib
import json
import struct
from pathlib import Path

STOCK_SHA256 = "4c8f3b388c452b4024bee8829b3fabe1c34542592bdf7379e2fc7dd0add05079"
STOCK_CDHASH = "a2868335fe3106a0d1c00f90711d825a305d8b3d"
LC_LOAD_DYLIB = 0xC
LC_SEGMENT_64 = 0x19
LC_CODE_SIGNATURE = 0x1D
S_ZEROFILL = 0x1


def load_commands(data: bytes):
    ncmds, sizeofcmds = struct.unpack_from("<II", data, 16)
    at = 32
    out = []
    for _ in range(ncmds):
        cmd, size = struct.unpack_from("<II", data, at)
        out.append((cmd, size, at))
        at += size
    if at != 32 + sizeofcmds:
        raise ValueError(f"load command end {at} != 32+sizeofcmds {32 + sizeofcmds}")
    return ncmds, sizeofcmds, out


def first_section_offset(data: bytes, cmds) -> int:
    lowest = None
    for cmd, size, at in cmds:
        if cmd != LC_SEGMENT_64:
            continue
        nsects = struct.unpack_from("<I", data, at + 64)[0]
        for j in range(nsects):
            so = at + 72 + j * 80
            off = struct.unpack_from("<I", data, so + 48)[0]
            flags = struct.unpack_from("<I", data, so + 64)[0]
            if off and (flags & 0xFF) != S_ZEROFILL and (lowest is None or off < lowest):
                lowest = off
    if lowest is None:
        raise ValueError("no file-backed section found")
    return lowest


def parse_cs(data: bytes, cs_off: int, cs_size: int):
    sb = data[cs_off:cs_off + cs_size]
    magic, sblen, count = struct.unpack_from(">III", sb, 0)
    if magic != 0xFADE0CC0:
        raise ValueError(f"unexpected SuperBlob magic {magic:#x}")
    slots = {}
    for i in range(count):
        slot, off = struct.unpack_from(">II", sb, 12 + i * 8)
        bm, blen = struct.unpack_from(">II", sb, off)
        slots[slot] = (off, blen, bm)
    if 0 not in slots:
        raise ValueError("CodeSignature has no CodeDirectory")
    return sb, slots


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("image", type=Path)
    ap.add_argument("--dylib", required=True, help="install path written into LC_LOAD_DYLIB")
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--report", type=Path)
    args = ap.parse_args()

    orig = args.image.read_bytes()
    if hashlib.sha256(orig).hexdigest() != STOCK_SHA256:
        raise SystemExit("not the 21H461 mediaserverd this patcher was made for (sha256 mismatch)")
    data = bytearray(orig)

    ncmds, sizeofcmds, cmds = load_commands(orig)
    cs_off = cs_size = 0
    for cmd, size, at in cmds:
        if cmd == LC_CODE_SIGNATURE:
            cs_off, cs_size = struct.unpack_from("<II", orig, at + 8)
    if not cs_off:
        raise SystemExit("no LC_CODE_SIGNATURE")

    header_end = 32 + sizeofcmds
    first_sect = first_section_offset(orig, cmds)
    name = args.dylib.encode() + b"\x00"
    cmdsize = (24 + len(name) + 7) & ~7
    if header_end + cmdsize > first_sect:
        raise SystemExit(f"no room for LC_LOAD_DYLIB: need {cmdsize}, free {first_sect - header_end}")
    if any(data[header_end:header_end + cmdsize]):
        raise SystemExit("header padding is not zero where the new load command goes")
    lc = struct.pack("<IIIIII", LC_LOAD_DYLIB, cmdsize, 24, 2, 0x00010000, 0x00010000)
    data[header_end:header_end + cmdsize] = lc + name + b"\x00" * (cmdsize - len(lc) - len(name))
    struct.pack_into("<II", data, 16, ncmds + 1, sizeofcmds + cmdsize)

    sb, slots = parse_cs(orig, cs_off, cs_size)
    cd_off, cd_len, cd_magic = slots[0]
    cd = bytearray(sb[cd_off:cd_off + cd_len])
    if struct.unpack_from(">I", cd, 0)[0] != 0xFADE0C02:
        raise SystemExit("slot 0 is not a CodeDirectory")
    cmagic, clen, ver, flags, hoff, ioff, nspec, ncode, climit, hsize, htype, plat, pshift = (
        struct.unpack_from(">IIIIIIIIIBBBB", cd, 0)
    )
    if hashlib.sha256(cd).hexdigest()[:40] != STOCK_CDHASH:
        raise SystemExit("stock CodeDirectory hash mismatch")
    if (hsize, htype, pshift) != (32, 2, 12) or climit != cs_off:
        raise SystemExit(f"unexpected CD shape: hsize={hsize} htype={htype} pshift={pshift} climit={climit:#x}")
    page = 1 << pshift
    if (climit + page - 1) // page != ncode:
        raise SystemExit("nCodeSlots mismatch")

    # special slots (-2 requirements, -5 XML entitlements, -7 DER entitlements) must verify
    for s_slot in (2, 5, 7):
        if s_slot <= nspec and s_slot in slots:
            s_off, s_len, _ = slots[s_slot]
            want = bytes(cd[hoff - s_slot * hsize:hoff - (s_slot - 1) * hsize])
            if hashlib.sha256(sb[s_off:s_off + s_len]).digest() != want:
                raise SystemExit(f"special slot -{s_slot} hash mismatch")

    # the stock page hashes must describe the stock image
    old_hashes = b"".join(
        hashlib.sha256(orig[i * page:min((i + 1) * page, climit)]).digest() for i in range(ncode)
    )
    if bytes(cd[hoff:hoff + ncode * hsize]) != old_hashes:
        raise SystemExit("stock page hash self-check failed")

    new_hashes = b"".join(
        hashlib.sha256(bytes(data[i * page:min((i + 1) * page, climit)])).digest() for i in range(ncode)
    )
    cd[hoff:hoff + ncode * hsize] = new_hashes
    data[cs_off + cd_off:cs_off + cd_off + cd_len] = cd
    new_cdhash = hashlib.sha256(cd).hexdigest()[:40]

    # sanity: only the CodeDirectory page hashes (inside the CD blob) changed
    if new_cdhash == STOCK_CDHASH:
        raise SystemExit("nothing changed?")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(bytes(data))
    report = {
        "stock_sha256": STOCK_SHA256,
        "stock_cdhash": STOCK_CDHASH,
        "output_sha256": hashlib.sha256(bytes(data)).hexdigest(),
        "output_cdhash": new_cdhash,
        "output_bytes": len(data),
        "dylib": args.dylib,
        "lc_load_dylib_cmdsize": cmdsize,
        "ncmds": ncmds + 1,
        "sizeofcmds": sizeofcmds + cmdsize,
        "pages": ncode,
        "changed_pages": [i for i in range(ncode) if new_hashes[i * hsize:(i + 1) * hsize] != old_hashes[i * hsize:(i + 1) * hsize]],
    }
    if args.report:
        args.report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
