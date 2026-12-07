#!/usr/bin/env bash
# Laptop workflow: flash Proteus firmware on the Jetson, cross-build arduino_sender,
# copy it to the Jetson, and start an interactive thruster test session over SSH.
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
jetson_ip="${JETSON_IP:-192.168.50.2}"
jetson_ssh_user="${JETSON_SSH_USER:-rumarino}"
ssh_host="${JETSON_SSH_HOST:-${JETSON_HOST:-${jetson_ssh_user}@${jetson_ip}}}"
remote_dir="${JETSON_REMOTE_DIR:-~/autonomy}"
arduino_port="${JETSON_ARDUINO_PORT:-/dev/ttyACM0}"
zig_target="${JETSON_ZIG_TARGET:-aarch64-linux-gnu}"
mission_pid_file="${JETSON_MISSION_PID_FILE:-.autonomy-mission.pid}"
ssh_opts=(-o ConnectTimeout=10 -o BatchMode=yes)
rsync_ssh="ssh ${ssh_opts[*]}"

flash=1
run=1
stop_mission=0

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

  1. Flash the Proteus Arduino sketch on the Jetson (unless --no-flash)
  2. Cross-build arduino_sender on this laptop for the Jetson
  3. Rsync zig-out/bin/arduino_sender to the Jetson
  4. Run arduino_sender interactively over SSH (unless --no-run)

  In the session, use t0:0.5 .. t5:0.5, neutral, help, q.

Environment (same as jetson_deploy.sh / jetson_flash_arduino.sh):
  JETSON_SSH_HOST, JETSON_REMOTE_DIR, JETSON_ARDUINO_PORT, JETSON_ZIG_TARGET

Options:
  -h, --help        Show this help
  --no-flash        Skip Arduino compile/upload on the Jetson
  --no-run          Build and sync only; do not start arduino_sender
  --stop-mission    Stop src_3 on the Jetson before running (frees ${arduino_port})
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h | --help) usage; exit 0 ;;
    --no-flash) flash=0 ;;
    --no-run) run=0 ;;
    --stop-mission) stop_mission=1 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 1 ;;
  esac
  shift
done

cd "$root"

if ! command -v zig >/dev/null 2>&1; then
  echo "zig not found on this laptop; install Zig 0.17+ and retry." >&2
  exit 1
fi

if ! ssh "${ssh_opts[@]}" "$ssh_host" true 2>/dev/null; then
  echo "Cannot SSH to ${ssh_host}." >&2
  exit 1
fi

if [[ "$flash" == 1 ]]; then
  echo "==> flash Proteus Arduino on ${ssh_host}"
  "$root/tools/jetson_flash_arduino.sh"
  echo "==> waiting for Mega USB serial to re-enumerate"
  sleep 6
fi

echo "==> cross-build arduino_sender (-Dtarget=${zig_target})"
zig build arduino-sender -Dtarget="${zig_target}"

sender_bin="${root}/zig-out/bin/arduino_sender"
if [[ ! -x "$sender_bin" ]]; then
  echo "missing ${sender_bin} after build" >&2
  exit 1
fi

echo "==> rsync arduino_sender -> ${ssh_host}:${remote_dir}/zig-out/bin/"
ssh "${ssh_opts[@]}" "$ssh_host" "mkdir -p ${remote_dir}/zig-out/bin"
rsync -avz -e "$rsync_ssh" "$sender_bin" "${ssh_host}:${remote_dir}/zig-out/bin/"

if [[ "$run" != 1 ]]; then
  echo "==> done (binary on Jetson; re-run without --no-run to start the session)"
  exit 0
fi

if [[ "$stop_mission" == 1 ]]; then
  echo "==> stop vehicle runtime on ${ssh_host} (free serial port)"
  ssh "${ssh_opts[@]}" "$ssh_host" bash -s -- "$remote_dir" "$mission_pid_file" <<'REMOTE'
set -euo pipefail
remote_dir="$1"
mission_pid_file="$2"
cd "$remote_dir"
if [[ -r "$mission_pid_file" ]]; then
  pid="$(cat "$mission_pid_file")"
  kill -TERM "$pid" 2>/dev/null || true
  for _ in 1 2 3 4 5 6 7 8 9 10; do
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.2
  done
  kill -KILL "$pid" 2>/dev/null || true
  rm -f "$mission_pid_file"
fi
if pgrep -x src_3 >/dev/null 2>&1; then
  pkill -TERM -x src_3 || true
  sleep 0.5
  pkill -KILL -x src_3 2>/dev/null || true
fi
REMOTE
fi

if ssh "${ssh_opts[@]}" "$ssh_host" "pgrep -x src_3 >/dev/null 2>&1"; then
  echo "src_3 is still running on the Jetson; it may hold ${arduino_port}." >&2
  echo "Stop the mission first, or re-run with --stop-mission" >&2
  exit 1
fi

echo "==> starting arduino_sender on ${ssh_host} (Ctrl-D or q to exit)"
exec ssh -t "${ssh_opts[@]}" "$ssh_host" \
  "cd ${remote_dir} && exec env AUV_ARDUINO_PORT='${arduino_port}' AUV_ARDUINO_VERBOSE=1 ./zig-out/bin/arduino_sender"