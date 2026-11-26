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

Use the **Proteus** profile, serial port, and `libauv_proteus_hwd.so` paths from the viewer (UDP control **8080**, telemetry **5600**). Control UDP uses **AUTODNA v6** documents (`write` / `read`): one root row of fixed fields. Catalog and snapshot columns are `ColumnSpan` indexes into one data arena. **Same-build only**: schema Wyhash via `matchesDocument`. Live config and runtime status are plain `LiveConfigDoc` / `RuntimeStatusDoc` rows (full `MissionConfig` in status). Rebuild the viewer against this tree. Set **telemetry** on the Jetson to your ground-station IP `:5600` when the viewer is not on the same host.

**On a ground station** (telemetry )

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

## Hardware (MentorPi Acker)

```sh
zig build mobile-robot
./zig-out/bin/mobile-robot --serial /dev/rrc
```

Wheelbase, track, wheel diameter, motor mapping, steering calibration, speed limit, and the heading PID live on `rover` in `presetMentorPi()` in `src/MissionConfig.zig`. Rebuild the runtime to change them. The runtime starts idle. It reads pose and clearance as newline-delimited `MobileFrame` JSON on stdin, which can come from a future onboard sensor process. Both `sampled_at_ns` timestamps must be in the Pi's `CLOCK_MONOTONIC` timebase. For example, a frame has this shape with illustrative timestamps:

```json
{"pose":{"x_m":0,"y_m":0,"yaw_rad":0,"sampled_at_ns":12300000000},"clearance":{"clear":true,"sampled_at_ns":12300000000}}
```

From another terminal, send the existing mission packets to the rover. Point coordinates are in meters in the pose's odometry frame.

```sh
./zig-out/bin/mobile-robot control 127.0.0.1:8080 start
./zig-out/bin/mobile-robot control 127.0.0.1:8080 point 1.0 0.0
./zig-out/bin/mobile-robot control 127.0.0.1:8080 status
./zig-out/bin/mobile-robot control 127.0.0.1:8080 stop
```

Use `--telemetry HOST:PORT` to send rover snapshots to a ground station. The runtime uses the existing `RuntimeStatusDoc` for lifecycle status and publishes rover snapshots as `TelemetryDoc` from `src/mobile/MobileRobot.zig`. Run `zig build test-mobile` to test the rover path with injected observations.

Build and launch the actuator viewer on the ground station with `zig build rover-viewer` and `./zig-out/bin/rover-viewer ROVER_IP:8080`. Set the rover's `--telemetry` address to the ground station IP on port 5600. Press S to start, E to enable sliders, and X to stop. The motor sliders show normalized forward and reverse setpoints, and the steering slider uses the configured calibrated limits. The reported values are commands sent to the board. The runtime stops the motors 500 ms after direct commands stop arriving.

To build, upload, and launch both programs from the laptop, run `scripts/rover-viewer.sh`. By default the script uses the `pi-eth` SSH settings to connect to `raspberrypi.local`; an optional argument selects another SSH host. Install Zig on the laptop and configure key-based SSH with IPv4 connectivity between the laptop and rover. The rover account needs passwordless sudo to stop and start `start_node.service`. The script temporarily stops that service to use the board's serial port and restarts it when the viewer closes.




## Stonefish (Legacy Simulator)

Run from the **repo root**.

```sh
git submodule update --init vendor/stonefish
zig build -Dstonefish
./zig-out/bin/src_3
```
