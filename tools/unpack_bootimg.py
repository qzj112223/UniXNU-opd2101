#!/usr/bin/env python3
"""Unpack an Android boot image (header v0-v4) with AOSP field offsets."""

from __future__ import annotations

import argparse
import hashlib
import json
import struct
from pathlib import Path


MAGIC = b"ANDROID!"


def align(value: int, page_size: int) -> int:
    return (value + page_size - 1) // page_size * page_size


def c_string(raw: bytes) -> str:
    return raw.split(b"\0", 1)[0].decode("utf-8", errors="replace")


def sha256(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def parse_boot(data: bytes) -> tuple[dict, dict[str, bytes]]:
    if not data.startswith(MAGIC):
        raise ValueError("not an Android boot image: missing ANDROID! magic")

    header_version = struct.unpack_from("<I", data, 40)[0]
    images: dict[str, bytes] = {}
    info: dict = {
        "file_size": len(data),
        "file_sha256": sha256(data),
        "header_version": header_version,
    }

    if header_version <= 2:
        (
            kernel_size,
            kernel_addr,
            ramdisk_size,
            ramdisk_addr,
            second_size,
            second_addr,
            tags_addr,
            page_size,
            header_version_field,
            os_version,
        ) = struct.unpack_from("<10I", data, 8)
        if header_version_field != header_version:
            raise ValueError("header version fields disagree")

        name = c_string(data[48:64])
        cmdline = c_string(data[64:576])
        image_id = data[576:608].hex()
        extra_cmdline = c_string(data[608:1632])

        recovery_dtbo_size = 0
        recovery_dtbo_offset = 0
        header_size = 1632
        dtb_size = 0
        dtb_addr = 0
        if header_version >= 1:
            recovery_dtbo_size, recovery_dtbo_offset, header_size = struct.unpack_from(
                "<IQI", data, 1632
            )
        if header_version >= 2:
            dtb_size, dtb_addr = struct.unpack_from("<IQ", data, 1648)

        info.update(
            {
                "kernel_size": kernel_size,
                "kernel_addr": kernel_addr,
                "ramdisk_size": ramdisk_size,
                "ramdisk_addr": ramdisk_addr,
                "second_size": second_size,
                "second_addr": second_addr,
                "tags_addr": tags_addr,
                "page_size": page_size,
                "os_version": os_version,
                "os_version_hex": f"0x{os_version:08x}",
                "name": name,
                "cmdline": cmdline,
                "image_id_hex": image_id,
                "extra_cmdline": extra_cmdline,
                "recovery_dtbo_size": recovery_dtbo_size,
                "recovery_dtbo_offset": recovery_dtbo_offset,
                "header_size": header_size,
                "dtb_size": dtb_size,
                "dtb_addr": dtb_addr,
            }
        )

        offset = page_size

        def take(size: int) -> bytes:
            nonlocal offset
            raw = data[offset : offset + size]
            offset += align(size, page_size)
            return raw

        if kernel_size:
            images["kernel"] = take(kernel_size)
        if ramdisk_size:
            images["ramdisk"] = take(ramdisk_size)
        if second_size:
            images["second"] = take(second_size)
        if recovery_dtbo_size:
            images["recovery_dtbo"] = take(recovery_dtbo_size)
        if dtb_size:
            images["dtb"] = take(dtb_size)
    else:
        kernel_size, ramdisk_size, os_version, header_size = struct.unpack_from(
            "<4I", data, 8
        )
        cmdline = c_string(data[44:1580])
        signature_size = struct.unpack_from("<I", data, 1580)[0] if header_version >= 4 else 0
        page_size = 4096
        info.update(
            {
                "kernel_size": kernel_size,
                "ramdisk_size": ramdisk_size,
                "os_version": os_version,
                "os_version_hex": f"0x{os_version:08x}",
                "header_size": header_size,
                "cmdline": cmdline,
                "signature_size": signature_size,
            }
        )
        offset = align(header_size, page_size)

        def take(size: int) -> bytes:
            nonlocal offset
            raw = data[offset : offset + size]
            offset += align(size, page_size)
            return raw

        if kernel_size:
            images["kernel"] = take(kernel_size)
        if ramdisk_size:
            images["ramdisk"] = take(ramdisk_size)
        if signature_size:
            images["boot_signature"] = take(signature_size)

    info["images_end"] = offset
    info["trailing_bytes"] = len(data) - offset
    info["avb_footer"] = data[-64:].startswith(b"AVBf")
    for name, raw in images.items():
        entry = {"size": len(raw), "sha256": sha256(raw)}
        if name == "kernel" and len(raw) >= 0x40:
            entry["arm64_image_magic"] = raw[0x38:0x3C].decode("latin1")
            text_offset, image_size, flags = struct.unpack_from("<QQQ", raw, 0x08)
            entry["arm64_text_offset"] = text_offset
            entry["arm64_image_size"] = image_size
            entry["arm64_flags"] = flags
        if name in {"dtb", "recovery_dtbo"} and len(raw) >= 4:
            entry["fdt_magic"] = raw[:4].hex()
        info.setdefault("image_details", {})[name] = entry
    return info, images


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("boot_img", type=Path)
    parser.add_argument("outdir", type=Path)
    args = parser.parse_args()

    data = args.boot_img.read_bytes()
    info, images = parse_boot(data)
    args.outdir.mkdir(parents=True, exist_ok=True)
    for name, raw in images.items():
        (args.outdir / f"{name}.bin").write_bytes(raw)
    (args.outdir / "boot_info.json").write_text(
        json.dumps(info, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )

    print(f"file={args.boot_img} size={info['file_size']} sha256={info['file_sha256']}")
    for key in (
        "header_version",
        "header_size",
        "page_size",
        "kernel_size",
        "ramdisk_size",
        "second_size",
        "dtb_size",
        "dtb_addr",
        "os_version_hex",
        "cmdline",
        "extra_cmdline",
        "trailing_bytes",
        "avb_footer",
    ):
        if key in info:
            value = info[key]
            if isinstance(value, int) and key.endswith("_addr"):
                value = f"0x{value:x}"
            print(f"{key}={value}")
    for name, detail in info.get("image_details", {}).items():
        print(f"image[{name}]={json.dumps(detail, ensure_ascii=False)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
