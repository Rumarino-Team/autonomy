#!/usr/bin/env python3
"""Load ONNX models through tinygrad OnnxRunner and report op coverage."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path


PRESETS: dict[str, tuple[Path, tuple[int, int, int, int]]] = {
    "yolo": (Path("yolov8n.onnx"), (1, 3, 640, 640)),
    "stereo": (Path("lightstereo.onnx"), (1, 3, 384, 1248)),
}


def list_onnx_ops(path: Path) -> set[str]:
    try:
        import onnx
    except ImportError:
        return set()
    model = onnx.load(str(path))
    return {node.op_type for node in model.graph.node}


def probe(path: Path, input_shape: tuple[int, ...]) -> int:
    print(f"\n=== {path} ===")
    if not path.is_file() or path.stat().st_size == 0:
        print("missing or empty file")
        return 1

    ops = sorted(list_onnx_ops(path))
    if ops:
        print(f"ONNX op types ({len(ops)}): {', '.join(ops)}")
    else:
        print("ONNX op list unavailable (install `onnx` package)")

    try:
        from tinygrad import Tensor
        from tinygrad.nn.onnx import OnnxRunner
    except ImportError as exc:
        print(f"tinygrad not installed: {exc}")
        return 2

    try:
        runner = OnnxRunner(str(path))
        inputs = {name: Tensor.zeros(input_shape) for name in runner.graph_inputs}
        if not inputs:
            print("OnnxRunner: no graph inputs")
            return 1
        print(f"graph inputs: {list(runner.graph_inputs.keys())} shape {input_shape}")
        out = runner(inputs)
        keys = list(out.keys()) if isinstance(out, dict) else ["output"]
        print(f"OnnxRunner: load + one forward OK ({len(keys)} output(s))")
        return 0
    except Exception as exc:  # noqa: BLE001
        print(f"OnnxRunner failed: {type(exc).__name__}: {exc}")
        msg = str(exc).lower()
        if "not implemented" in msg or "unsupported" in msg:
            print(f"likely unsupported: {exc}")
        return 1


def shape_for_path(path: Path, fallback: tuple[int, ...]) -> tuple[int, ...]:
    name = path.name.lower()
    if "lightstereo" in name or "stereo" in name:
        return PRESETS["stereo"][1]
    if "yolo" in name:
        return PRESETS["yolo"][1]
    return fallback


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "models",
        nargs="*",
        type=Path,
        default=[PRESETS["yolo"][0], PRESETS["stereo"][0]],
    )
    parser.add_argument(
        "--shape",
        nargs=4,
        type=int,
        metavar=("N", "C", "H", "W"),
        help="Default NCHW when shape cannot be inferred from the filename",
    )
    args = parser.parse_args()
    fallback = tuple(args.shape) if args.shape else PRESETS["yolo"][1]
    rc = 0
    for model in args.models:
        resolved = model if model.is_absolute() else Path.cwd() / model
        shape = shape_for_path(resolved, fallback)
        rc = max(rc, probe(resolved, shape))
    return rc


if __name__ == "__main__":
    sys.exit(main())