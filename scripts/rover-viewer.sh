#!/usr/bin/env bash
set -euo pipefail

usage() {
    printf 'Usage: %s [SSH_HOST]\n' "${0##*/}" >&2
    printf 'Defaults to pi-eth at raspberrypi.local. Chassis calibration is the compiled mentorpi preset.\n' >&2
}

if [[ ${1:-} == --help || ${1:-} == -h ]]; then usage; exit 0; fi
if (( $# > 1 )); then usage; exit 2; fi
host=${1:-pi-eth}

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo"
ssh_opts=(-4 -o BatchMode=yes -o ConnectTimeout=8 -o StrictHostKeyChecking=yes)
if (( $# == 0 )); then
    ssh_opts+=(-o HostName=raspberrypi.local)
fi

# SSH_CONNECTION identifies the laptop and rover addresses on this connection.
if ! connection=$(ssh "${ssh_opts[@]}" "$host" 'printf "%s\n" "$SSH_CONNECTION"'); then
    printf 'Could not connect to %s over IPv4. Check the SSH host and the laptop and rover network addresses.\n' "$host" >&2
    exit 1
fi
read -r laptop_ip _ rover_ip _ <<< "$connection"
if [[ ! $laptop_ip =~ ^[0-9.]+$ || ! $rover_ip =~ ^[0-9.]+$ ]]; then
    printf 'Could not determine IPv4 addresses from SSH_CONNECTION.\n' >&2
    exit 1
fi

printf 'Building for the laptop and rover...\n'
zig build rover-viewer
zig build mobile-robot -Dtarget=aarch64-linux -Doptimize=ReleaseSafe --prefix zig-out/mentorpi-arm64

remote_dir=$(ssh "${ssh_opts[@]}" "$host" 'umask 077; mkdir -p "$HOME/autonomy-rover"; mktemp -d "$HOME/autonomy-rover/.viewer-XXXXXXXX"')
if [[ ! $remote_dir =~ ^/home/[^/]+/autonomy-rover/\.viewer-[[:alnum:]]+$ ]]; then
    printf 'Unexpected remote working directory: %s\n' "$remote_dir" >&2
    exit 1
fi
scp "${ssh_opts[@]}" zig-out/mentorpi-arm64/bin/mobile-robot "$host:$remote_dir/mobile-robot"

remote_pid=
cleanup() {
    local result=$?
    trap - EXIT INT TERM
    if [[ -n $remote_pid ]]; then
        kill -TERM "$remote_pid" 2>/dev/null || true
        wait "$remote_pid" 2>/dev/null || true
    fi
    exit "$result"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

printf 'Starting rover runtime. The HiWonder board driver will restart when the viewer closes.\n'
ssh -tt "${ssh_opts[@]}" "$host" bash -s -- "$remote_dir" "$laptop_ip" <<'REMOTE' &
set -euo pipefail
dir=$1
laptop_ip=$2
service=start_node.service
runtime_pid=
restore_service=0
cleanup() {
    result=$?
    trap - EXIT INT TERM HUP
    if [[ -n $runtime_pid ]]; then
        kill -TERM "$runtime_pid" 2>/dev/null || true
        wait "$runtime_pid" 2>/dev/null || true
    fi
    if (( restore_service )); then
        sudo -n systemctl start "$service" || result=1
    fi
    rm -f -- "$dir/mobile-robot"
    rmdir -- "$dir" || true
    exit "$result"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

if systemctl is-active --quiet "$service"; then
    sudo -n -l /usr/bin/systemctl stop "$service" >/dev/null
    sudo -n -l /usr/bin/systemctl start "$service" >/dev/null
    board_pid=$(sudo -n fuser /dev/rrc 2>/dev/null | tr ' ' '\n' | while read -r pid; do
        [[ -n $pid && $(ps -o comm= -p "$pid" | tr -d ' ') == ros_robot_contr ]] && { printf '%s\n' "$pid"; break; }
    done)
    if [[ -z $board_pid ]]; then
        printf 'HiWonder board driver was not found on /dev/rrc.\n' >&2
        exit 1
    fi
    parent=$(ps -o ppid= -p "$board_pid" | tr -d ' ')
    if ! ps -o args= -p "$parent" | grep -Fq 'ros2 launch bringup bringup.launch.py'; then
        printf 'Unexpected HiWonder driver parent process.\n' >&2
        exit 1
    fi
    restore_service=1
    sudo -n systemctl stop "$service"
    if kill -0 "$board_pid" 2>/dev/null; then kill -INT "$parent"; fi
    for _ in {1..80}; do
        if ! kill -0 "$board_pid" 2>/dev/null; then break; fi
        sleep .1
    done
    if kill -0 "$board_pid" 2>/dev/null; then
        printf 'HiWonder board driver did not stop.\n' >&2
        exit 1
    fi
fi

"$dir/mobile-robot" --serial /dev/rrc --telemetry "$laptop_ip:5600" </dev/null &
runtime_pid=$!
wait "$runtime_pid"
REMOTE
remote_pid=$!

# Wait for the runtime to answer before opening the viewer.
ready=0
for _ in {1..100}; do
    if ! kill -0 "$remote_pid" 2>/dev/null; then
        wait "$remote_pid" || true
        printf 'Rover runtime exited before becoming ready.\n' >&2
        exit 1
    fi
    if ssh "${ssh_opts[@]}" "$host" "$remote_dir/mobile-robot control 127.0.0.1:8080 status" >/dev/null 2>&1; then
        ready=1
        break
    fi
    sleep .2
done
if (( ! ready )); then
    printf 'Rover runtime did not become ready.\n' >&2
    exit 1
fi

printf 'Viewer connected to %s. Press S to start and E to enable controls.\n' "$rover_ip"
"$repo/zig-out/bin/rover-viewer" "$rover_ip:8080"
