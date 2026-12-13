# Autonomy

Needs Zig 0.17+, CMake, and a C/C++ toolchain. On Debian/Ubuntu:

```sh
sudo apt install build-essential cmake pkg-config python3 \
  libsdl2-dev libgl1-mesa-dev libx11-dev libxcursor-dev \
  libxinerama-dev libxrandr-dev libxi-dev
```


## Simulation (MuJoCo)

```sh
git submodule update --init vendor/mujoco
zig build -Dsimulator
zig build run -Dsimulator                          # headless robosub mission
zig build run -Dsimulator -- --realtime            # paced to wall-clock time
zig build run -Dsimulator -- --gui                 # embedded raylib window (implies --realtime)
zig build run -Dsimulator -- --visualizer HOST     # UDP telemetry/commands to HOST
```

The visualizer is built into the runtime. The GUI reads and writes `State` directly, and closing the window ends the mission.

Each `-Dsimulator` build re-runs MuJoCo's CMake configure (about 1 s). Once the dependencies are downloaded, you can make that step much faster:

```sh
cmake -S vendor/mujoco -B vendor/mujoco/build -DFETCHCONTENT_FULLY_DISCONNECTED=ON
```

## Hardware (Jetson + Proteus)

```sh
zig build -Dzed-camera   # ZED 2i V4L2 capture (no ZED SDK)
zig build -Dnn           # tinygrad-exported yolo.c / stereo.c
zig build proteus        # ATmega328P thruster firmware -> zig-out/bin/proteus.{elf,hex}
```

On `Linux`, `MicroController` sends `ThrusterCommand` packets to the Proteus firmware over serial (`serial_device`, `serial_baud`). The packet layout is in `src/microcontroller/protocol.zig`, which is shared by the host and the firmware (`src/arduino/sketches/Proteus/Proteus.zig`). Firmware exists only for `proteus`.

## Networking

When `visualizer_host` is set, the runtime binds UDP port 7101 and sends `Telemetry` to the visualizer on port 7111. It accepts `ControlCommand` and `MissionCommand` packets back. Each packet is `[kind][payload, little-endian][CRC32]`.

## Tests

```sh
zig build test -Dsimulator
```
