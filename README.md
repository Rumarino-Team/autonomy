# Autonomy

Needs Zig 0.17+, CMake, and a C/C++ toolchain. On Debian/Ubuntu:

```sh
sudo apt install build-essential cmake pkg-config python3 \
  libsdl2-dev libgl1-mesa-dev libx11-dev libxcursor-dev \
  libxinerama-dev libxrandr-dev libxi-dev
```

## Hardware (Jetson + Proteus)

**On the vehicle:**

```sh
zig build -Dzed-camera   # ZED 2i V4L2 capture (no ZED SDK)
zig build -Dnn           # tinygrad-exported yolo.c / stereo.c
./zig-out/bin/src_3
```

Perception uses in-process `Camera` + `ComputerVision` (no `libauv_*.so` plugins). Thruster firmware: `zig build proteus`.

**On a ground station** (telemetry)

```sh
zig build viewer
./zig-out/bin/viewer --video none --teleop-host JETSON_IP
```

With ZED RTP from the vehicle:

```sh
./zig-out/bin/viewer --video 127.0.0.1:5610 --teleop-host JETSON_IP
```

```sh
zig build test
```


## MuJoCo + embedded visualizer

```sh
git submodule update --init vendor/mujoco
zig build -Dsimulator
zig build run -Dsimulator
zig build run -Dsimulator -- --headless
zig build test -Dsimulator
```
