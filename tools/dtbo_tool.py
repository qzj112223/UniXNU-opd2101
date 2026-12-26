#!/usr/bin/env python3
"""Extract an Android dtbo.img table and optionally render each DTB as DTS."""

from __future__ import annotations

import argparse
import hashlib
import io
import json
import re
import struct
from pathlib import Path


DTBO_MAGIC = 0xD7B7AB1E
FDT_MAGIC = b"\xd0\x0d\xfe\xed"
ROOT_PROPERTIES = {
    "model",
    "compatible",
    "qcom,board-id",
    "qcom,msm-id",
    "oplus,dtsi_no",
    "oplus,pcb_range",
}


def sha256(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def root_properties_from_dts(text: str) -> dict[str, str]:
    """Return root-level scalar properties emitted by pyfdt."""
    result: dict[str, str] = {}
    depth = 0
    for line in text.splitlines():
        stripped = line.strip()
        if depth == 1 and stripped.endswith("{"):
            # Recurse into root children; root properties occur before the first child.
            depth += 1
            continue
        if depth == 1 and "=" in stripped and stripped.endswith(";"):
            name, value = stripped[:-1].split("=", 1)
            name = name.strip()
            if name in ROOT_PROPERTIES:
                result[name] = value.strip()
        depth += stripped.count("{")
        depth -= stripped.count("}")
    return result


def parse_dtbo(path: Path, outdir: Path, render_dts: bool) -> dict:
    data = path.read_bytes()
    if len(data) < 32:
        raise ValueError("dtbo.img is shorter than the 32-byte header")
    (
        magic,
        total_size,
        header_size,
        entry_size,
        entry_count,
        entries_offset,
        page_size,
        version,
    ) = struct.unpack_from(">8I", data, 0)
    if magic != DTBO_MAGIC:
        raise ValueError(f"bad dtbo magic: 0x{magic:08x}")
    if entry_size < 32 or entries_offset + entry_size * entry_count > len(data):
        raise ValueError("dtbo entry table extends beyond input")
    if total_size > len(data):
        raise ValueError(f"dtbo total_size {total_size} exceeds file size {len(data)}")

    outdir.mkdir(parents=True, exist_ok=True)
    summary = {
        "source": str(path),
        "file_size": len(data),
        "file_sha256": sha256(data),
        "dtbo_magic": f"0x{magic:08x}",
        "total_size": total_size,
        "header_size": header_size,
        "entry_size": entry_size,
        "entry_count": entry_count,
        "entries_offset": entries_offset,
        "page_size": page_size,
        "version": version,
        "trailing_bytes": len(data) - total_size,
        "avb_footer": data[-64:].startswith(b"AVBf"),
        "entries": [],
    }

    fdt_parser = None
    if render_dts:
        try:
            from pyfdt.pyfdt import FdtBlobParse
        except ImportError as exc:
            raise SystemExit("pyfdt is required for --dts: pip install pyfdt") from exc
        fdt_parser = FdtBlobParse

    for index in range(entry_count):
        base = entries_offset + index * entry_size
        dt_size, dt_offset, dt_id, rev, *custom = struct.unpack_from(">8I", data, base)
        blob = data[dt_offset : dt_offset + dt_size]
        entry = {
            "index": index,
            "dt_size": dt_size,
            "dt_offset": dt_offset,
            "id": dt_id,
            "rev": rev,
            "custom": custom,
            "sha256": sha256(blob),
            "valid_fdt_magic": blob.startswith(FDT_MAGIC),
        }
        dtb_name = f"dtbo_{index:02d}_id{dt_id:08x}_rev{rev}.dtb"
        (outdir / dtb_name).write_bytes(blob)
        entry["dtb_file"] = dtb_name
        if fdt_parser is not None and entry["valid_fdt_magic"]:
            try:
                fdt = fdt_parser(io.BytesIO(blob)).to_fdt()
                dts = fdt.to_dts()
                props = root_properties_from_dts(dts)
                entry["root_properties"] = props
                entry["model"] = props.get("model")
                entry["compatible"] = props.get("compatible")
                entry["oplus_dtsi_no"] = props.get("oplus,dtsi_no")
                entry["oplus_pcb_range"] = props.get("oplus,pcb_range")
                entry["board_id"] = props.get("qcom,board-id")
                dts_name = dtb_name.removesuffix(".dtb") + ".dts"
                (outdir / dts_name).write_text(dts, encoding="utf-8")
                entry["dts_file"] = dts_name
            except Exception as exc:  # pyfdt does not implement every FDT corner
                entry["parse_error"] = f"{type(exc).__name__}: {exc}"
        summary["entries"].append(entry)

    (outdir / "dtbo_info.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    return summary


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("dtbo_img", type=Path)
    parser.add_argument("outdir", type=Path)
    parser.add_argument("--dts", action="store_true", help="render every DTB with pyfdt")
    args = parser.parse_args()

    summary = parse_dtbo(args.dtbo_img, args.outdir, args.dts)
    print(
        f"entries={summary['entry_count']} total_size={summary['total_size']} "
        f"file_size={summary['file_size']} trailing={summary['trailing_bytes']}"
    )
    for entry in summary["entries"]:
        props = entry.get("root_properties", {})
        print(
            f"[{entry['index']:02d}] size={entry['dt_size']:>7} id={entry['id']} rev={entry['rev']} "
            f"dtsi={props.get('oplus,dtsi_no', '?')} pcb={props.get('oplus_pcb_range', '?')} "
            f"model={props.get('model', '?')}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
