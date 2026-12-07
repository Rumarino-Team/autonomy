# Explanation of the Code:

This branch is not part of the main development branch of the repository and we don't have any motivation to merge this. This is  made explictily as a experiment for a Robotics class inmy university.


# How to run the mobile rover

## What you need

- **Laptop:** Zig 0.17+, CMake, and build tools. On Debian/Ubuntu:
  ```sh
  sudo apt install build-essential cmake pkg-config
  ```

  For the ground-station viewer UI:
  ```sh
  sudo apt install libsdl2-dev libgl1-mesa-dev libx11-dev libxcursor-dev \
    libxinerama-dev libxrandr-dev libxi-dev
  ```
- **Rover (Raspberry Pi):** SSH access from the laptop (key-based login). The default SSH host is `pi-eth` (`raspberrypi.local` over IPv4). The rover account needs passwordless `sudo` to stop `start_node.service` while the camera is in use.
- **Vision (default):** An OpenAI API key and the head camera on the Pi (usually `/dev/video0`). Put the key in `~/.config/autonomy/openai_api_key` (one line, `chmod 600`) or export `OPENAI_API_KEY` before you run the script.

## Run (laptop + rover)

From the **repository root** on the laptop:

```sh
./scripts/rover-viewer.sh
```

This builds the laptop viewer, cross-compiles `mobile-robot` for the Pi, copies it over SSH, stops ROS camera services if needed, starts the runtime on the rover, and opens the viewer on the laptop.

Optional arguments:

```sh
./scripts/rover-viewer.sh MY_SSH_HOST          # different SSH host alias
./scripts/rover-viewer.sh --no-vision          # no camera / VLM; manual drive only
./scripts/rover-viewer.sh --device=/dev/videoN # if the camera is not video0
```

Allow **UDP 5601** inbound on the laptop from the rover (camera preview). The script uses the SSH connection to pick laptop and rover IPs for telemetry and preview.

### Viewer controls (short)

- **S** — start runtime  
- **E** — enable manual drive; hold **Space** to send motor commands  
- **1** / **2** — actuators vs direction teleop  
- **X** — stop runtime

With vision: describe an object, **Propose color**, then **Start tracking** when the box looks right. **Stop following** ends the mission.

### One-time on the Pi (if ROS keeps grabbing the camera)

```sh
scripts/pi-disable-ros-autostart.sh
```

Use `scripts/pi-disable-ros-autostart.sh --enable` to turn ROS autostart back on.
