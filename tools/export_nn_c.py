#!/usr/bin/env python3
"""Export ONNX vision models to C sources for linking with `zig build -Dnn`."""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
OUT = REPO / "vendor" / "nn"

YOLO_SHAPE = (1, 3, 640, 640)
STEREO_SHAPE = (1, 3, 384, 1248)


class YoloOnnx:
    def __init__(self, path: Path):
        from tinygrad.nn.onnx import OnnxRunner

        self.runner = OnnxRunner(str(path))

    def forward(self, images):
        out = self.runner({"images": images})
        return out[next(iter(out))] if isinstance(out, dict) else out


class StereoOnnx:
    def __init__(self, path: Path):
        from tinygrad.nn.onnx import OnnxRunner

        self.runner = OnnxRunner(str(path))

    def forward(self, left, right):
        out = self.runner({"left": left, "right": right})
        return out[next(iter(out))] if isinstance(out, dict) else out


def export_tinygrad(model, out_c: Path, inputs: tuple) -> None:
    from extra.export_model import export_model

    t0 = time.time()
    prg, in_bufs, out_bufs, _state = export_model(model, "clang", *inputs)
    if out_c.stem == "stereo":
        prg = (
            "int autonomy_nn_stereo_weights_present(void) { return 1; }\n\n"
            + prg
        )
    out_c.write_text(prg, encoding="utf-8")
    print(f"wrote {out_c} ({len(prg)} bytes, {time.time() - t0:.1f}s) in_bufs={in_bufs} out_bufs={out_bufs}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--yolo", type=Path, default=REPO / "yolov8n.onnx")
    parser.add_argument("--stereo", type=Path, default=REPO / "lightstereo.onnx")
    parser.add_argument("--skip-yolo", action="store_true")
    parser.add_argument("--skip-stereo", action="store_true")
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)

    try:
        from tinygrad import Tensor
    except ImportError as exc:
        print(f"needs tinygrad: {exc}", file=sys.stderr)
        return 2

    try:
        if not args.skip_yolo:
            if args.yolo.is_file():
                export_tinygrad(
                    YoloOnnx(args.yolo),
                    OUT / "yolo.c",
                    (Tensor.zeros(YOLO_SHAPE),),
                )
            else:
                print(f"yolo onnx not found: {args.yolo}", file=sys.stderr)
        if not args.skip_stereo:
            if args.stereo.is_file():
                export_tinygrad(
                    StereoOnnx(args.stereo),
                    OUT / "stereo.c",
                    (
                        Tensor.zeros(STEREO_SHAPE),
                        Tensor.zeros(STEREO_SHAPE),
                    ),
                )
            else:
                print(f"stereo onnx not found: {args.stereo}", file=sys.stderr)
    except Exception as exc:  # noqa: BLE001
        print(f"export failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())