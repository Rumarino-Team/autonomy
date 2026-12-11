#!/usr/bin/env python3
"""Download LightStereo-S-SceneFlow.onnx (Sophon mirror) to ./lightstereo.onnx."""

from __future__ import annotations

import argparse
import subprocess
import sys
import tarfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
DEFAULT_OUT = REPO / "lightstereo.onnx"
ARCHIVE_URL = "open@sophgo.com:sophon-demo/LightStereo/onnx.tar.gz"
ONNX_NAME = "LightStereo-S-SceneFlow.onnx"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-o", "--output", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()

    work = REPO / ".cache" / "lightstereo_download"
    work.mkdir(parents=True, exist_ok=True)

    try:
        subprocess.run(
            [sys.executable, "-m", "dfss", f"--url={ARCHIVE_URL}"],
            check=True,
            cwd=work,
        )
    except (subprocess.CalledProcessError, FileNotFoundError) as exc:
        print(f"dfss download failed ({exc}). Install with: pip install dfss", file=sys.stderr)
        return 1

    archive = work / "onnx.tar.gz"
    if not archive.is_file():
        print(f"missing {archive} after dfss", file=sys.stderr)
        return 1

    with tarfile.open(archive, "r:gz") as tar:
        member = next((m for m in tar.getnames() if m.endswith(ONNX_NAME)), None)
        if member is None:
            print(f"{ONNX_NAME} not in archive", file=sys.stderr)
            return 1
        tar.extract(member, path=work)
        src = work / Path(member).name
        args.output.write_bytes(src.read_bytes())

    print(f"wrote {args.output} ({args.output.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    sys.exit(main())