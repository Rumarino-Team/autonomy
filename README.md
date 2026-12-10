# Autonomy

Needs Zig 0.17+, CMake, and a C/C++ toolchain. On Debian/Ubuntu:

```sh
sudo apt install build-essential cmake pkg-config python3 \
  libsdl2-dev libgl1-mesa-dev libx11-dev libxcursor-dev \
  libxinerama-dev libxrandr-dev libxi-dev
```

## Hardware (Jetson + Proteus)

**On the vehicle** (ZED SDK under `/usr/local/zed`, CUDA under `/usr/local/cuda`):

```sh
zig build -Dzed -Dzed-prefix=/usr/local/zed -Dcuda-prefix=/usr/local/cuda
./zig-out/bin/src_3
```

Use the **Proteus** profile, serial port, and `libauv_proteus_hwd.so` paths from the viewer (UDP control **8080**, telemetry **5600**). Set **telemetry** on the Jetson to your ground-station IP `:5600` when the viewer is not on the same host.

**On a ground station** (telemetry )

```sh
zig build viewer
./zig-out/bin/viewer --video none --teleop-host JETSON_IP
```

Live video from the vehicle (GStreamer H.264 over RTP, port **5612**). Proteus
encodes the left eye with x264 at up to 720p and 30 fps; if the encoder falls behind, old
frames are dropped instead of queued, so memory and delay stay bounded.

On the Jetson (GStreamer 1.20+, i.e. JetPack 6):

```sh
sudo apt install libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-ugly
zig build -Dzed -Dzed-rtp
AUV_VIDEO_RTP_DEST=<viewer ip>:5612 zig build -Dzed -Dzed-rtp run -- \
  ./zig-out/lib/libauv_proteus_hwd.so prequalify_coco proteus_hwd
```

On the viewer machine (no ZED SDK or CUDA needed):

```sh
sudo apt install libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-libav
zig build viewer -Dviewer-gstreamer
./zig-out/bin/viewer --video rtp://0.0.0.0:5612 --teleop-host JETSON_IP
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




## Stonefish (Legacy Simulator)

Run from the **repo root**.

```sh
git submodule update --init vendor/stonefish
zig build -Dstonefish
./zig-out/bin/src_3
```
