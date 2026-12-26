#!/usr/bin/env python3
"""Split and inspect a concatenated FDT bundle such as a boot v2 dtb section."""

from __future__ import annotations

import argparse
import hashlib
import io
import json
import struct
from pathlib import Path


FDT_MAGIC = b"\xd0\x0d\xfe\xed"


def sha256(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("bundle", type=Path)
    parser.add_argument("outdir", type=Path)
    parser.add_argument("--dts", action="store_true")
    parser.add_argument("--dts-only", default="", help="comma-separated indices to render as DTS")
    args = parser.parse_args()

    data = args.bundle.read_bytes()
    args.outdir.mkdir(parents=True, exist_ok=True)
    fdt_parser = None
    if args.dts or args.dts_only:
        from pyfdt.pyfdt import FdtBlobParse

        fdt_parser = FdtBlobParse

    only = {int(x) for x in args.dts_only.split(",") if x.strip()}
    offset = 0
    index = 0
    entries = []
    while offset < len(data):
        if data[offset : offset + 4] != FDT_MAGIC:
            print(f"warning: trailing {len(data) - offset} non-FDT bytes at 0x{offset:x}")
            break
        if offset + 8 > len(data):
            break
        total_size = struct.unpack_from(">I", data, offset + 4)[0]
        if total_size < 40 or offset + total_size > len(data):
            raise ValueError(f"invalid FDT size {total_size} at offset 0x{offset:x}")
        blob = data[offset : offset + total_size]
        entry = {
            "index": index,
            "offset": offset,
            "size": total_size,
            "sha256": sha256(blob),
        }
        dtb_path = args.outdir / f"dtb_{index:02d}.dtb"
        dtb_path.write_bytes(blob)
        entry["dtb_file"] = dtb_path.name

        if fdt_parser is not None:
            try:
                dts = fdt_parser(io.BytesIO(blob)).to_fdt().to_dts()
                entry["model"] = first_root_property(dts, "model")
                entry["board_id"] = first_root_property(dts, "qcom,board-id")
                entry["msm_id"] = first_root_property(dts, "qcom,msm-id")
                entry["oplus_dtsi_no"] = first_root_property(dts, "oplus,dtsi_no")
                entry["oplus_pcb_range"] = first_root_property(dts, "oplus,pcb_range")
                if args.dts or index in only:
                    dts_path = args.outdir / f"dtb_{index:02d}.dts"
                    dts_path.write_text(dts, encoding="utf-8")
                    entry["dts_file"] = dts_path.name
            except Exception as exc:
                entry["parse_error"] = f"{type(exc).__name__}: {exc}"
        entries.append(entry)
        offset += total_size
        index += 1

    summary = {
        "source": str(args.bundle),
        "size": len(data),
        "sha256": sha256(data),
        "fdt_count": index,
        "covered_bytes": offset,
        "entries": entries,
    }
    (args.outdir / "fdt_bundle.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    for x in entries:
        print(
            f"[{x['index']:02d}] off={x['offset']:>8} size={x['size']:>6} "
            f"dtsi={x.get('oplus_dtsi_no', '')} msm={x.get('msm_id', '')} "
            f"model={x.get('model', '')}"
        )
    return 0


def first_root_property(dts: str, name: str) -> str:
    """Find a property appearing before the first child node."""
    lines = dts.splitlines()
    saw_root = False
    for line in lines:
        stripped = line.strip()
        if stripped == "/ {":
            saw_root = True
            continue
        if not saw_root:
            continue
        if stripped.endswith("{"):
            break
        prefix = f"{name} = "
        if stripped.startswith(prefix) and stripped.endswith(";"):
            return stripped[len(prefix) : -1].strip()
    return ""


if __name__ == "__main__":
    raise SystemExit(main())
