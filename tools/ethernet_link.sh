#!/usr/bin/env bash
# Pick the wired profile on enp58s0 manually (NetworkManager won't auto-switch
# if all profiles have autoconnect=no; jetson-static had autoconnect=yes).
set -euo pipefail

iface="${ETHERNET_IFACE:-enp58s0}"
jetson_ip="${JETSON_IP:-192.168.50.2}"
laptop_ip="${DESK_LINK_IP:-192.168.50.1}"

have_laptop_ip() {
  ip -4 -o addr show dev "$iface" 2>/dev/null | grep -qF "${laptop_ip}/"
}

wait_for_ping() {
  local host="$1"
  local tries="${2:-8}"
  local i
  for ((i = 1; i <= tries; i++)); do
    if ping -c 1 -W 1 "$host" >/dev/null 2>&1; then
      return 0
    fi
    sleep 0.5
  done
  return 1
}

usage() {
  cat <<EOF
Usage: $(basename "$0") jetson | pi | down | status

  jetson   Activate jetson-2 (192.168.50.1/24, Proteus/Jetson deploy scripts)
  pi       Activate pi-shared (laptop shared link for MentorPi rover-viewer)
  down     Disconnect wired link (leave other interfaces alone)
  status   Show active profile and autoconnect flags for enp58s0 profiles

Environment:
  ETHERNET_IFACE   Interface (default: enp58s0)
EOF
}

status() {
  nmcli -f NAME,DEVICE,STATE,AUTOCONNECT,IP4.ADDRESS device show "$iface" 2>/dev/null || true
  echo
  nmcli -f NAME,DEVICE,STATE,AUTOCONNECT,IP4.ADDRESS connection show \
    jetson-2 jetson-static pi-shared pi-ethernet 2>/dev/null || true
}

case "${1:-}" in
  -h | --help) usage; exit 0 ;;
  status | '') status; exit 0 ;;
  jetson)
  # pi-shared (10.42.0.1) otherwise wins the same NIC during long SSH builds.
  nmcli connection modify pi-shared connection.autoconnect-priority -1000 2>/dev/null || true
  nmcli connection modify jetson-2 connection.autoconnect-priority 1000 2>/dev/null || true
  nmcli device disconnect "$iface" 2>/dev/null || true
  nmcli connection down pi-shared 2>/dev/null || true
  nmcli connection up jetson-2 ifname "$iface"
  sleep 0.3
  if ! have_laptop_ip; then
    echo "Expected ${laptop_ip} on ${iface}; active profile may not be jetson-2." >&2
    nmcli -f GENERAL.STATE,IP4.ADDRESS device show "$iface" >&2 || true
    exit 1
  fi
  if ! wait_for_ping "$jetson_ip"; then
    echo "Cable may be unplugged or ${jetson_ip} is down (laptop has ${laptop_ip})." >&2
    exit 1
  fi
  echo "Jetson link ready: laptop ${laptop_ip}, ${jetson_ip} reachable on ${iface}"
  ;;
  pi)
  nmcli device disconnect "$iface" 2>/dev/null || true
  nmcli connection up pi-shared ifname "$iface"
  sleep 0.3
  if ip -4 -o addr show dev "$iface" 2>/dev/null | grep -q '192\.168\.50\.'; then
    echo "pi-shared is active; use jetson when deploying to the Jetson (192.168.50.x)." >&2
  fi
  ;;
  down)
    nmcli device disconnect "$iface" 2>/dev/null || true
  ;;
  *)
    echo "unknown command: $1" >&2
    usage >&2
    exit 1
  ;;
esac