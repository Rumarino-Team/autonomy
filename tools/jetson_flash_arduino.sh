#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
jetson_ip="${JETSON_IP:-192.168.50.2}"
jetson_ssh_user="${JETSON_SSH_USER:-rumarino}"
ssh_host="${JETSON_SSH_HOST:-${JETSON_HOST:-${jetson_ssh_user}@${jetson_ip}}}"
remote_dir="${JETSON_REMOTE_DIR:-~/autonomy}"
arduino_port="${JETSON_ARDUINO_PORT:-/dev/ttyACM0}"
arduino_fqbn="${ARDUINO_FQBN:-arduino:avr:mega:cpu=atmega2560}"
sketch_rel="arduino/sketches/Proteus"
ssh_opts=(-o ConnectTimeout=10 -o BatchMode=yes)
rsync_ssh="ssh ${ssh_opts[*]}"

cd "$root"

echo "==> syncing Arduino sketch to ${ssh_host}:${remote_dir}/${sketch_rel}"
rsync -az -e "$rsync_ssh" \
  "$root/${sketch_rel}/" "${ssh_host}:${remote_dir}/${sketch_rel}/"

echo "==> compiling and flashing ${arduino_fqbn} on ${ssh_host}"
ssh "${ssh_opts[@]}" "$ssh_host" bash -s -- \
  "$remote_dir" "$sketch_rel" "$arduino_port" "$arduino_fqbn" <<'REMOTE'
set -euo pipefail

remote_dir="$1"
sketch_rel="$2"
arduino_port="$3"
arduino_fqbn="$4"

if ! command -v arduino-cli >/dev/null 2>&1; then
  tmp="$(mktemp -d)"
  trap 'rm -rf "$tmp"' EXIT
  cd "$tmp"
  curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh |
    BINDIR="$tmp" sh
  sudo install -m 0755 "$tmp/arduino-cli" /usr/local/bin/arduino-cli
fi

arduino-cli config init >/dev/null 2>&1 || true
if ! arduino-cli core list | awk 'NR > 1 { print $1 }' | grep -qx 'arduino:avr'; then
  arduino-cli core update-index
  arduino-cli core install arduino:avr
fi

test -e "$arduino_port"
arduino-cli board list
arduino-cli compile --fqbn "$arduino_fqbn" "$remote_dir/$sketch_rel"
arduino-cli upload \
  --port "$arduino_port" \
  --fqbn "$arduino_fqbn" \
  "$remote_dir/$sketch_rel"
REMOTE

echo "==> Arduino flash complete"
