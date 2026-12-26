#!/usr/bin/env python3
"""Rebuild libShengUfs.a with -DNATIVE_UFS_PROBE_ONLY=1 (read-only controller probe)."""
import json
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'build/sheng-ufs'
CMD_JSON = OUT / 'compile-command.json'
OBJ = OUT / 'NativeUfs.o'
ARCHIVE = OUT / 'libShengUfs.a'


def main() -> int:
    if not CMD_JSON.is_file():
        raise SystemExit(f'Missing {CMD_JSON}; run component:ShengUfs first')
    record = json.loads(CMD_JSON.read_text(encoding='utf-8'))
    args = list(record['arguments']) if isinstance(record, dict) and 'arguments' in record else list(record)
    args = [a for a in args if a not in ('-DNATIVE_VERIFIED_BLOCK=1', '-DNATIVE_VERIFIED_BLOCK_MULTI_POLICY=1')]
    if '-DNATIVE_UFS_PROBE_ONLY=1' not in args:
        # Insert after compiler executable.
        args.insert(1, '-DNATIVE_UFS_PROBE_ONLY=1')
    cwd = (record.get('cwd') or record.get('directory')) if isinstance(record, dict) else None
    if not cwd:
        cwd = str(ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT')
    subprocess.run(args, cwd=cwd, check=True)
    if ARCHIVE.exists():
        ARCHIVE.unlink()
    ar = shutil.which('llvm-ar') or shutil.which('ar')
    if not ar:
        raise SystemExit('Neither llvm-ar nor ar found on PATH')
    subprocess.run([ar, 'rcs', str(ARCHIVE), str(OBJ)], check=True)
    nm = shutil.which('llvm-nm') or shutil.which('nm')
    if nm:
        undef = subprocess.check_output([nm, '-u', str(OBJ)], text=True)
        bad = [line for line in undef.splitlines() if 'IOBlockStorageDevice' in line]
        if bad:
            raise SystemExit(f'Unexpected IOBlockStorageDevice imports in probe-only build: {bad}')
    print(f'build-opd2101-ufs-probe: rebuilt {ARCHIVE} ({ARCHIVE.stat().st_size} bytes, probe-only)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
