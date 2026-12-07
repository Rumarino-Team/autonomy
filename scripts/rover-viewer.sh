#!/usr/bin/env bash
set -euo pipefail

usage() {
    printf 'Usage: %s [SSH_HOST]\n' "${0##*/}" >&2
    printf 'Defaults to pi-eth at raspberrypi.local. Chassis calibration is the compiled mentorpi preset.\n' >&2
}

vision_args=()
video_device=/dev/video0
vision=1
positional=()
for arg in "$@"; do
    case "$arg" in
        --help|-h) usage; exit 0 ;;
        --no-vision) vision=0 ;;
        --device=*) video_device=${arg#--device=} ;;
        --device) ;;
        *) positional+=("$arg") ;;
    esac
done
for i in "${!positional[@]}"; do
    if [[ ${positional[i]} == --device && -n ${positional[i+1]:-} ]]; then
        video_device=${positional[i+1]}
    fi
done
if (( ${#positional[@]} > 1 )); then usage; exit 2; fi
host=${positional[0]:-pi-eth}

if (( vision )); then
    # A key file wins over a stale OPENAI_API_KEY already exported in the shell.
    key_from_file=
    for key_file in \
        "${OPENAI_KEY_FILE:-}" \
        "$HOME/.config/autonomy/openai_api_key" \
        "$HOME/.autonomy/openai_api_key"; do
        [[ -n $key_file && -f $key_file ]] || continue
        key_from_file=$(tr -d '[:space:]' <"$key_file")
        break
    done
    if [[ -n $key_from_file ]]; then
        OPENAI_API_KEY=$key_from_file
        export OPENAI_API_KEY
    fi
    if [[ -z ${OPENAI_API_KEY:-} ]]; then
        printf 'Set OPENAI_API_KEY in the environment, or save the key (one line, no quotes) in ~/.config/autonomy/openai_api_key\n' >&2
        exit 1
    fi
    vision_args=(--preview 0.0.0.0:5601)
fi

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

if (( vision )); then
    if ssh "${ssh_opts[@]}" "$host" 'systemctl is-enabled start_node.service 2>/dev/null | grep -q enabled'; then
        printf 'Disabling ROS autostart on the Pi for this session (run scripts/pi-disable-ros-autostart.sh once for a permanent fix).\n'
        ssh "${ssh_opts[@]}" "$host" 'sudo -n systemctl stop start_node.service 2>/dev/null; sudo -n systemctl disable start_node.service 2>/dev/null' || true
    fi
fi

printf 'Building for the laptop and rover...\n'
zig build rover-viewer
printf '%s\n' 'Cross-compiling mobile-robot for the Pi (LLVM link step may take 1-2 minutes)...'
zig build mobile-robot -Dtarget=aarch64-linux -Doptimize=ReleaseSafe --prefix zig-out/mentorpi-arm64

openai_key_b64=
if (( vision )); then
    if base64 --help 2>&1 | grep -q -- '-w'; then
        openai_key_b64=$(printf '%s' "$OPENAI_API_KEY" | base64 -w0)
    else
        openai_key_b64=$(printf '%s' "$OPENAI_API_KEY" | base64 | tr -d '\n')
    fi
fi

printf 'Stopping a previous rover runtime if one is still running...\n'
ssh "${ssh_opts[@]}" "$host" 'for pid in $(pgrep -x mobile-robot || true); do
    cmd=$(tr "\0" " " < /proc/$pid/cmdline 2>/dev/null || true)
    case $cmd in
        */autonomy-rover/.viewer-*/mobile-robot*) kill -TERM "$pid" 2>/dev/null || true ;;
    esac
done
for _ in 1 2 3 4 5 6 7 8 9 10; do
    ss -uln | grep -q ":8080" || exit 0
    sleep 0.2
done
exit 0'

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

printf 'Starting rover runtime on %s (vision preview → %s:5601).\n' "$rover_ip" "$laptop_ip"
# No -t/-tt: a PTY dumps the heredoc into an interactive Pi shell instead of bash -s.
ssh -T "${ssh_opts[@]}" "$host" bash -s -- "$remote_dir" "$laptop_ip" "$vision" "$video_device" "$openai_key_b64" <<'REMOTE' &
set -euo pipefail
dir=$1
laptop_ip=$2
vision=$3
video_device=$4
key_b64=$5
if (( vision )); then
    [[ -n $key_b64 ]] || { printf 'OpenAI API key missing on laptop.\n' >&2; exit 1; }
    export OPENAI_API_KEY="$(printf '%s' "$key_b64" | base64 -d)"
    [[ -n $OPENAI_API_KEY ]] || { printf 'OpenAI API key decode failed.\n' >&2; exit 1; }
fi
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

release_board_serial() {
    board_pid=$(sudo -n fuser /dev/rrc 2>/dev/null | tr ' ' '\n' | while read -r pid; do
        [[ -n $pid && $(ps -o comm= -p "$pid" 2>/dev/null | tr -d ' ') == ros_robot_contr ]] && { printf '%s\n' "$pid"; break; }
    done)
    [[ -n $board_pid ]] || return 0
    parent=$(ps -o ppid= -p "$board_pid" 2>/dev/null | tr -d ' ')
    if kill -0 "$board_pid" 2>/dev/null; then kill -INT "$parent" 2>/dev/null || kill -TERM "$board_pid" 2>/dev/null || true; fi
    for _ in {1..80}; do
        if ! kill -0 "$board_pid" 2>/dev/null; then return 0; fi
        sleep .1
    done
    printf 'HiWonder board driver still holds /dev/rrc.\n' >&2
    return 1
}

if systemctl is-active --quiet "$service"; then
    sudo -n -l /usr/bin/systemctl stop "$service" >/dev/null
    sudo -n -l /usr/bin/systemctl start "$service" >/dev/null
    board_pid=$(sudo -n fuser /dev/rrc 2>/dev/null | tr ' ' '\n' | while read -r pid; do
        [[ -n $pid && $(ps -o comm= -p "$pid" | tr -d ' ') == ros_robot_contr ]] && { printf '%s\n' "$pid"; break; }
    done)
    if [[ -z $board_pid ]]; then
        sudo -n systemctl stop "$service" 2>/dev/null || true
    else
        parent=$(ps -o ppid= -p "$board_pid" | tr -d ' ')
        if ! ps -o args= -p "$parent" 2>/dev/null | grep -Fq 'ros2 launch bringup bringup.launch.py'; then
            sudo -n systemctl stop "$service" 2>/dev/null || true
        else
            restore_service=0
            if (( ! vision )); then restore_service=1; fi
            sudo -n systemctl stop "$service"
            release_board_serial || exit 1
        fi
    fi
else
  sudo -n killall -9 ascamera_node web_video_server 2>/dev/null || true
  release_board_serial || true
fi

if (( vision )); then
    # start_node can be inactive while the MentorPi container still owns the camera (usbfs).
    sudo -n docker stop MentorPi >/dev/null 2>&1 || true
    sudo -n killall -9 ascamera_node web_video_server 2>/dev/null || true
    sleep 1
    if ! lsusb -t 2>/dev/null | grep -q 'Driver=uvcvideo'; then
        for usb in /sys/bus/usb/devices/*-*-*; do
            [[ -f "$usb/idVendor" ]] || continue
            [[ "$(cat "$usb/idVendor")" == 3482 ]] || continue
            sudo -n sh -c "echo 0 > '$usb/authorized'; sleep 1; echo 1 > '$usb/authorized'" || true
            sleep 2
            break
        done
    fi
    if [[ ! -e $video_device ]]; then
        for _ in {1..40}; do
            for sysdev in /sys/class/video4linux/video*; do
                [[ -e $sysdev ]] || continue
                driver=$(basename "$(readlink -f "$sysdev/device/driver" 2>/dev/null || echo "")" 2>/dev/null || true)
                if [[ $driver == uvcvideo ]]; then
                    video_device="/dev/$(basename "$sysdev")"
                    break 2
                fi
            done
            sleep 0.15
        done
    fi
    if [[ ! -e $video_device ]]; then
        printf 'No V4L2 capture device (expected uvcvideo). Run scripts/pi-disable-ros-autostart.sh and replug the camera if needed.\n' >&2
        exit 1
    fi
    printf 'Using camera %s\n' "$video_device"
fi

runtime_args=(--serial /dev/rrc --telemetry "$laptop_ip:5600")
if (( vision )); then
    runtime_args+=(--camera "$video_device" --preview-dest "$laptop_ip:5601")
fi
printf 'Launching %s/mobile-robot %s\n' "$dir" "${runtime_args[*]}" >&2
"$dir/mobile-robot" "${runtime_args[@]}" </dev/null >>"$dir/run.log" 2>&1 &
runtime_pid=$!
wait "$runtime_pid"
REMOTE
remote_pid=$!

printf 'Waiting for telemetry on UDP 5600 from %s...\n' "$rover_ip"
ready=0
for i in {1..120}; do
    if ! kill -0 "$remote_pid" 2>/dev/null; then
        wait "$remote_pid" || true
        printf 'Rover runtime exited before becoming ready.\n' >&2
        ssh "${ssh_opts[@]}" "$host" "test -f '$remote_dir/run.log' && tail -40 '$remote_dir/run.log' || printf 'No run.log at %s\n' '$remote_dir'" >&2 || true
        exit 1
    fi
    if (( i % 8 == 0 )); then
        printf '  still waiting (%ds)...\n' $((i / 4))
    fi
    if python3 - "$rover_ip" <<'PY'
import socket, sys
rover = sys.argv[1]
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("0.0.0.0", 5600))
s.settimeout(0.25)
try:
    _data, addr = s.recvfrom(65536)
except OSError:
    sys.exit(1)
sys.exit(0 if addr[0] == rover else 1)
PY
    then
        ready=1
        break
    fi
    sleep 0.25
done
if (( ! ready )); then
    printf 'No telemetry from %s on UDP 5600. Check firewall and Pi log: %s/run.log\n' "$rover_ip" "$remote_dir" >&2
    ssh "${ssh_opts[@]}" "$host" "tail -40 '$remote_dir/run.log' 2>/dev/null || true" >&2 || true
    exit 1
fi

printf 'Viewer connected to %s. Press S to start and E to enable controls.\n' "$rover_ip"
"$repo/zig-out/bin/rover-viewer" "$rover_ip:8080" "${vision_args[@]}"
