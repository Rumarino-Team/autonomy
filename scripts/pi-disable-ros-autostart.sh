#!/usr/bin/env bash
# Stop MentorPi ROS/docker autostart so V4L2 (uvcvideo) can own the head camera.
set -euo pipefail

usage() {
    printf 'Usage: %s [--enable] [SSH_HOST]\n' "${0##*/}" >&2
    printf 'Default host: pi-eth. --enable re-enables start_node.service on boot.\n' >&2
}

enable=0
host=pi-eth
for arg in "$@"; do
    case "$arg" in
        --help | -h) usage; exit 0 ;;
        --enable) enable=1 ;;
        *) host=$arg ;;
    esac
done

ssh_opts=(-4 -o BatchMode=yes -o ConnectTimeout=8 -o StrictHostKeyChecking=yes)
if [[ $host == pi-eth ]]; then
    ssh_opts+=(-o HostName=raspberrypi.local)
fi

remote() {
    ssh "${ssh_opts[@]}" "$host" "$@"
}

if (( enable )); then
    printf 'Enabling start_node.service on %s (ROS will autostart on boot).\n' "$host"
    remote 'sudo -n systemctl unmask start_node.service 2>/dev/null || true; sudo -n systemctl enable start_node.service; sudo -n systemctl start start_node.service'
    remote 'systemctl is-enabled start_node.service; systemctl is-active start_node.service || true'
    exit 0
fi

printf 'Disabling start_node.service on %s (ROS will not autostart on boot).\n' "$host"
remote 'sudo -n systemctl stop start_node.service 2>/dev/null || true'
remote 'sudo -n docker stop MentorPi >/dev/null 2>&1 || true'
remote 'sudo -n killall -9 ascamera_node web_video_server 2>/dev/null || true'
ssh "${ssh_opts[@]}" "$host" 'bash -s' <<'EOS'
for usb in /sys/bus/usb/devices/*-*-*; do
    [[ -f "$usb/idVendor" ]] || continue
    [[ "$(cat "$usb/idVendor")" == 3482 ]] || continue
    sudo -n sh -c "echo 0 > \"$usb/authorized\"; sleep 1; echo 1 > \"$usb/authorized\"" 2>/dev/null || true
    break
done
EOS
remote 'sudo -n systemctl disable start_node.service'
remote 'systemctl is-enabled start_node.service || true'
printf 'Done. Use %s --enable %s to restore ROS autostart.\n' "${0##*/}" "$host"