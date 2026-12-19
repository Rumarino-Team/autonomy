"""MNIST-shaped forward pass with tinygrad schedule + cache debug.

Schedule lines (kernel count, ms, cache hit/miss) print when DEBUG>=3, e.g.:

  CACHELEVEL=0 DEV=CPU:LLVM DEBUG=3 SCACHE=2 python tinygrad_models/mnist.py

  GPU (needs host C compiler for HCQ CPU kernels):

  sudo apt install clang   # or conda-forge clang on PATH
  CACHELEVEL=0 DEV=NV DEBUG=3 SCACHE=2 python tinygrad_models/mnist.py

Run twice: first should say CACHE MISS, second often yellow "cache hit" (memory or disk).

Richer timeline after a run with VIZ=1:

  VIZ=1 DEBUG=3 ... python tinygrad_models/mnist.py
  python -m tinygrad.viz.cli -q 'schedule|cache|linear'
"""
from __future__ import annotations

import os
import shutil

os.environ.setdefault("VALIDATE_WITH_CPU", "0")
# Host-side kernels (timing, copies) compile on CPU; prefer Clang over broken LLVM IR on Linux.
_dev = os.environ.get("DEV", "")
if shutil.which("clang") and "CPU:CLANG" not in _dev:
    os.environ["DEV"] = f"{_dev};CPU:CLANG" if _dev else "CPU:CLANG"

from tinygrad import Tensor, GlobalCounters, nn
from tinygrad.helpers import getenv, profile_marker
from tinygrad.nn.datasets import mnist


class MNIST:
    def __init__(self):
        self.l1 = nn.Linear(784, 128)
        self.l2 = nn.Linear(128, 10)

    def __call__(self, x: Tensor) -> Tensor:
        return self.l2(self.l1(x).relu())


def _one_batch(use_random: bool) -> Tensor:
    if use_random:
        return Tensor.randn(1, 784)
    _x_train, _y_train, x_test, _y_test = mnist()
    return x_test[0:1].reshape(1, 784)


def forward_once(model: MNIST, x: Tensor, label: str) -> Tensor:
    profile_marker(f"forward {label}")
    GlobalCounters.reset()
    out = model(x)
    out = out.realize()
    out_np = out.numpy()
    print(
        f"\n=== {label} ===\n"
        f"  logits shape {out.shape}, argmax class {int(out_np.argmax())}\n"
        f"  kernels {GlobalCounters.kernel_count}, "
        f"time {GlobalCounters.time_sum_s * 1e3:.3f} ms, "
        f"mem {GlobalCounters.global_mem} B, "
        f"ops {GlobalCounters.global_ops}"
    )
    return out


def main() -> None:
    use_random = getenv("RANDOM", 1)
    model = MNIST()
    x = _one_batch(bool(use_random))
    print(f"input {x.shape} (RANDOM={use_random}, device={os.environ.get('DEV', 'default')})")

    forward_once(model, x, "pass 1 (cold schedule)")
    # Same graph shape → scheduler cache (SCACHE) can hit on pass 2.
    forward_once(model, x, "pass 2 (warm schedule)")


if __name__ == "__main__":
    main()