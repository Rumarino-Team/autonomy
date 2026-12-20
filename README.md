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
zig build -Dsimulator                                          # build headless
zig build run -Dsimulator                                      # headless, max speed
zig build run -Dsimulator -- --realtime                        # match wall clock
zig build run -Dsimulator -Doptimize=ReleaseFast               # faster headless
zig build run -Dsimulator -Dgui                                # GUI, max speed
zig build run -Dsimulator -Dgui -Doptimize=ReleaseFast -- --fast  # fastest GUI
```

The visualizer is built into the runtime. The GUI reads and writes `State` directly, and closing the window ends the mission.

Each `-Dsimulator` build re-runs MuJoCo's CMake configure (about 1 s). Once the dependencies are downloaded, you can make that step much faster:

```sh
cmake -S vendor/mujoco -B vendor/mujoco/build -DFETCHCONTENT_FULLY_DISCONNECTED=ON
```

## Hardware (Jetson + Proteus)

```sh
TODO: STILL IN DEVELOPMENT
```

ZED 2i capture uses V4L2 for video and hidraw for the MCU IMU. Install a udev rule so the process can open the HID device, for example:

```
KERNEL=="hidraw*", ATTRS{idVendor}=="2b03", ATTRS{idProduct}=="f681", MODE="0666"
KERNEL=="hidraw*", ATTRS{idVendor}=="2b03", ATTRS{idProduct}=="f781", MODE="0666"
KERNEL=="hidraw*", ATTRS{idVendor}=="2b03", ATTRS{idProduct}=="f881", MODE="0666"
```

Build the Linux camera path with `zig build -Dzed-camera`.

ZED X Nano is GMSL2 and Jetson-only. Install the Stereolabs ZED X Driver for the capture card and L4T version, then start `zed_x_daemon`. Capture uses two V4L2 Bayer nodes named `zedx` and `/dev/spsc_bmi0` for the IMU. Do not run the ZED SDK or leave `IMU_Daemon` as the SPSC consumer while this process owns the device.

```
KERNEL=="spsc_bmi*", MODE="0666"
KERNEL=="video*", MODE="0666"
```

Build the Nano path with `zig build -Dzed-x-nano`. The first SPSC reads are logged as hex dumps so the provisional IMU packet layout can be confirmed on the robot.

Jetson bring-up:

```sh
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --set-fmt-video=width=1920,height=1200,pixelformat=BA10 --stream-mmap --stream-count=30
v4l2-ctl -d /dev/video1 --set-fmt-video=width=1920,height=1200,pixelformat=BA10 --stream-mmap --stream-count=30
ls -l /dev/spsc_bmi0 /sys/class/bmi_spsc
```
