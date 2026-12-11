# Compiled vision networks

ONNX lives at the repo root (same layout as `yolov8n.onnx`):

| Model | File | Input |
|-------|------|--------|
| YOLOv8n | `yolov8n.onnx` | `images` 1×3×640×640 |
| LightStereo-S | `lightstereo.onnx` | `left` / `right` 1×3×384×1248 |

Download LightStereo if missing:

```bash
pip install dfss   # in a venv
python3 tools/download_lightstereo_onnx.py
```

Probe tinygrad support:

```bash
python3 tools/tinygrad_probe.py
```

Export to C and link:

```bash
python3 tools/export_nn_c.py              # both models
python3 tools/export_nn_c.py --skip-yolo  # stereo only
zig build -Dnn
```

Exported `yolo.c` / `stereo.c` are gitignored (large). After stereo export, `autonomy_nn_stereo_weights_present()` in `stereo.c` should return 1 (add that symbol to the export wrapper or patch the generated file).

ZED capture: `zig build -Dzed-camera` (V4L2 side-by-side). Resize/crop to 1248×384 before stereo inference unless you re-export at another resolution.