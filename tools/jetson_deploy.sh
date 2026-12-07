#!/usr/bin/env bash
# Cross-build the Zig runtime on the laptop, push it to a Jetson, and build the
# ZED plugin natively on the board (ZED/CUDA are aarch64-only).
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
# Keep this block synchronized with MissionConfig.jetson_viewer_laptop.
# The link is intentionally static Ethernet; do not substitute Tailscale IPs.
jetson_ip="${JETSON_IP:-${JETSON_VIDEO_HOST:-192.168.50.2}}"
laptop_ip="${DESK_LINK_IP:-192.168.50.1}"
telemetry_port="${PROTEUS_TELEMETRY_PORT:-5600}"
rtp_video_port="${JETSON_RTP_VIDEO_PORT:-5612}"
native_video_port="${JETSON_NATIVE_VIDEO_PORT:-5610}"
control_port="${JETSON_CONTROL_PORT:-8080}"

# SSH/rsync target. Direct-IP connections must use the Jetson account.
jetson_ssh_user="${JETSON_SSH_USER:-rumarino}"
ssh_host="${JETSON_SSH_HOST:-${JETSON_HOST:-${jetson_ssh_user}@${jetson_ip}}}"
remote_dir="${JETSON_REMOTE_DIR:-~/autonomy}"
remote_zig="${JETSON_ZIG:-\$HOME/zig-aarch64-linux-0.17.1/zig}"
run_mission="${JETSON_RUN_MISSION:-0}"
watch_viewer="${JETSON_WATCH_VIEWER:-0}"
build_viewer="${JETSON_BUILD_VIEWER:-0}"
viewer_backend="${JETSON_VIEWER_BACKEND:-zed}"
mission_name="${JETSON_MISSION_NAME:-teleop}"
arduino_port="${JETSON_ARDUINO_PORT:-/dev/ttyACM0}"
mission_pid_file="${JETSON_MISSION_PID_FILE:-.autonomy-mission.pid}"
no_video=0

reject_tailscale_addr() {
  local value="$1"
  if [[ "$value" =~ (^100\.(64|100|101|102|103|127)\.) ]] || [[ "$value" =~ \.ts\.net ]]; then
    echo "Refusing Tailscale-style address '${value}'. Use DESK_LINK_IP or PROTEUS_TELEMETRY_ADDR on 192.168.50.x only." >&2
    exit 1
  fi
}

reject_non_static_ssh_host() {
  local value="$1"
  if [[ "$value" =~ 100\.(64|100|101|102|103|127)\. ]] || [[ "$value" =~ \.ts\.net ]]; then
    echo "Refusing Tailscale SSH host '${value}'. Connect through the static Ethernet address 192.168.50.2." >&2
    exit 1
  fi
}

ensure_jetson_link() {
  local local_iface="${JETSON_ETHERNET_IFACE:-enp58s0}"
  if ip -4 -o addr show dev "$local_iface" 2>/dev/null | grep -q '192\.168\.50\.'; then
    return 0
  fi
  echo "==> restoring Jetson Ethernet link (laptop was not on 192.168.50.x)" >&2
  "$root/tools/ethernet_link.sh" jetson
}

reject_static_ip() {
  local value="$1"
  if [[ "$value" != 192.168.50.* ]]; then
    echo "Refusing non-static Ethernet address '${value}'. Use a 192.168.50.x address." >&2
    exit 1
  fi
}

if [[ -n "${PROTEUS_TELEMETRY_ADDR:-}" ]]; then
  telemetry_addr="$PROTEUS_TELEMETRY_ADDR"
else
  telemetry_addr="${laptop_ip}:${telemetry_port}"
fi
if [[ -z "${PROTEUS_TELEMETRY_ADDR:-}" && -z "$(ip -4 -o addr show scope global | awk '/192\.168\.50\./')" ]]; then
  echo "No 192.168.50.x on this host; using ${telemetry_addr} (set DESK_LINK_IP if wrong)" >&2
fi
reject_tailscale_addr "${telemetry_addr%%:*}"
reject_non_static_ssh_host "$ssh_host"
reject_static_ip "${telemetry_addr%%:*}"
reject_static_ip "$jetson_ip"
zed_rtp="${JETSON_ZED_RTP:-1}"
# Default off: only push cross-built binaries (fast). Use --sync-plugin for .so rebuild files.
sync_sources="${JETSON_SYNC_SOURCES:-0}"
remote_plugin="${JETSON_BUILD_PLUGIN:-0}"
zig_target="${JETSON_ZIG_TARGET:-aarch64-linux-gnu}"
ssh_opts=( -o ConnectTimeout=10 -o ServerAliveInterval=15 )
rsync_ssh="ssh ${ssh_opts[*]}"

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

  Cross-compiles src_3 for the Jetson, rsyncs it, optionally syncs sources,
  and runs a native proteus-hwd build over SSH.

Environment:
  JETSON_IP               Jetson static Ethernet IP (default: 192.168.50.2)
  DESK_LINK_IP            laptop static Ethernet IP (default: 192.168.50.1)
  JETSON_SSH_HOST         SSH/rsync host (default: JETSON_SSH_USER@JETSON_IP)
  JETSON_HOST             alias-compatible SSH host override
  JETSON_SSH_USER         SSH user for direct-IP connections (default: rumarino)
  JETSON_REMOTE_DIR        Path on Jetson (default: ~/autonomy)
  PROTEUS_TELEMETRY_ADDR   laptop static IP:5600 (192.168.50.x only)
  PROTEUS_TELEMETRY_PORT   telemetry port (default: 5600)
  JETSON_RTP_VIDEO_PORT    RTP video port (default: 5612)
  JETSON_NATIVE_VIDEO_PORT native ZED video port (default: 5610)
  JETSON_CONTROL_PORT      control port (default: 8080)
  JETSON_ZIG_TARGET        zig -Dtarget=... (default: aarch64-linux-gnu)
  JETSON_ZED_RTP           1 builds -Dzed-rtp on Jetson (default: 1)
  JETSON_SYNC_SOURCES      1 sync proteus_hwd + build.zig only (default: 0)
  JETSON_BUILD_PLUGIN      1 native libauv_proteus_hwd.so on Jetson (default: 0)
  JETSON_ZIG               zig on Jetson (default: ~/zig-aarch64-linux-0.17.1/zig)
  JETSON_RUN_MISSION       1 launch mission after deploy (default: 0)
  JETSON_WATCH_VIEWER      1 launch laptop viewer with mission (default: 0)
  JETSON_VIEWER_BACKEND    zed (default) or gstreamer
  JETSON_MISSION_NAME      mission name (default: teleop)
  JETSON_ARDUINO_PORT      Jetson serial device (default: /dev/ttyACM0)

Options:
  -h, --help       Show this help
  --runtime-only   Only cross-build and rsync src_3 (default behavior)
  --sync-plugin    Rsync proteus_hwd + build files and rebuild .so on Jetson
  --run            Launch the Jetson mission after deploy; Ctrl-C stops it
  --watch          Sync/build plugin, launch Jetson mission and native ZED viewer
                   on the laptop; Ctrl-C stops both
  --build-viewer   Cross-build/plugin steps above, then build zig-out/bin/viewer
                   on this laptop (no launch; pairs with tools/jetson_build.sh)
  --no-video       Disable Jetson video streaming and build the viewer without
                   a camera/video backend; can be combined with --run or --watch
  --viewer-backend BACKEND
                   zed (default) or gstreamer; applies to --watch
  --no-sync        Skip source rsync even with --sync-plugin

Examples:
  $(basename "$0")
  PROTEUS_TELEMETRY_ADDR=192.168.50.1:5600 JETSON_HOST=jetson-2 $(basename "$0")
EOF
}

runtime_only=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    -h | --help) usage; exit 0 ;;
    --runtime-only) runtime_only=1; remote_plugin=0; sync_sources=0 ;;
    --sync-plugin) remote_plugin=1; sync_sources=1 ;;
    --run) run_mission=1 ;;
    --watch)
      run_mission=1
      watch_viewer=1
      remote_plugin=1
      sync_sources=1
      ;;
    --build-viewer) build_viewer=1 ;;
    --no-video) no_video=1 ;;
    --viewer-backend)
      shift
      [[ $# -gt 0 ]] || { echo "--viewer-backend requires zed or gstreamer" >&2; exit 1; }
      viewer_backend="$1"
      ;;
    --no-sync) sync_sources=0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 1 ;;
  esac
  shift
done

cd "$root"

build_laptop_viewer() {
  echo "==> building laptop viewer (native)"
  local viewer_build_flags=(
    viewer
    -Dviewer-profile=proteus_hwd
    -Dstartup-mission="${mission_name}"
    -Dproteus-telemetry-addr="${telemetry_addr}"
    -Dteleop-host="$jetson_ip"
  )
  if [[ "$no_video" != 1 ]]; then
    if [[ "$viewer_backend" == "zed" ]]; then
      viewer_build_flags+=(-Dviewer-zed)
    else
      viewer_build_flags+=(-Dviewer-gstreamer)
    fi
  fi
  zig build "${viewer_build_flags[@]}"
  echo "    laptop: ${root}/zig-out/bin/viewer"
}

case "$viewer_backend" in
  zed|gstreamer) ;;
  *) echo "Unsupported viewer backend '${viewer_backend}'; use zed or gstreamer." >&2; exit 1 ;;
esac
if ! ssh "${ssh_opts[@]}" -o BatchMode=yes "$ssh_host" true 2>/dev/null; then
  echo "Cannot SSH to ${ssh_host}." >&2
  local_iface="${JETSON_ETHERNET_IFACE:-enp58s0}"
  if ip -4 link show "$local_iface" 2>/dev/null | grep -q 'NO-CARRIER'; then
    echo "${local_iface} has no cable link. Plug in the static Ethernet cable." >&2
  elif ! ip -4 -o addr show dev "$local_iface" 2>/dev/null | grep -q '192\.168\.50\.'; then
    echo "${local_iface} is not on 192.168.50.x (pi-shared is often 10.42.0.1). Run:" >&2
    echo "  ./tools/ethernet_link.sh jetson" >&2
  elif ! ping -c 1 -W 2 "${jetson_ip}" >/dev/null 2>&1; then
    echo "Laptop has 192.168.50.x but ${jetson_ip} does not answer ping." >&2
  fi
  exit 1
fi

echo "==> cross-build src_3 (-Dtarget=${zig_target}, proteus_hwd)"
zig build install \
  -Dtarget="${zig_target}" \
  -Dhardware-profile=proteus_hwd \
  -Dstartup-mission="${mission_name}" \
  -Dproteus-serial-port="${arduino_port}" \
  -Dproteus-telemetry-addr="${telemetry_addr}"

remote="${ssh_host}:${remote_dir}"
echo "==> rsync src_3 -> ${remote}/zig-out/bin/"
ssh "${ssh_opts[@]}" "$ssh_host" "mkdir -p ${remote_dir}/zig-out/bin ${remote_dir}/zig-out/lib"
rsync -avz -e "$rsync_ssh" "$root/zig-out/bin/src_3" "${remote}/zig-out/bin/"

if [[ "$sync_sources" == 1 && "$remote_plugin" == 1 ]]; then
  echo "==> rsync minimal plugin inputs (no src/, tools/, arduino sketches)"
  rsync -avz -e "$rsync_ssh" "$root/build.zig" "$root/build.zig.zon" "${remote}/"
  rsync -avz -e "$rsync_ssh" "$root/include/" "${remote}/include/"
  rsync -avz -e "$rsync_ssh" "$root/auvs/proteus_hwd/" "${remote}/auvs/proteus_hwd/"
fi

if [[ "$remote_plugin" == 1 ]]; then
  rtp_flag=()
  if [[ ( "$zed_rtp" == 1 && "$watch_viewer" == 0 ) || "$viewer_backend" == "gstreamer" ]]; then
    rtp_flag=(-Dzed-rtp)
  fi
  ensure_jetson_link
  echo "==> native proteus-hwd on ${ssh_host}"
  ssh "${ssh_opts[@]}" "$ssh_host" "cd ${remote_dir} && ${remote_zig} build proteus-hwd -Dzed ${rtp_flag[*]} -Dproteus-telemetry-addr=${telemetry_addr}"
  echo "==> pull libauv_proteus_hwd.so (optional local copy)"
  rsync -avz -e "$rsync_ssh" "${remote}/zig-out/lib/libauv_proteus_hwd.so" "$root/zig-out/lib/" 2>/dev/null || true
fi

if [[ "$build_viewer" == 1 && "$watch_viewer" != 1 ]]; then
  build_laptop_viewer
fi

if [[ "$run_mission" == 1 ]]; then
  video_host="${telemetry_addr%:*}"
  video_dest="${video_host}:${rtp_video_port}"
  zed_stream_port=5610
  if [[ "$no_video" == 1 ]]; then
    video_dest=""
    zed_stream_port=0
  fi
  if [[ "$watch_viewer" == 1 && "$viewer_backend" == "zed" ]]; then
    video_dest=""
  fi
  mission_ssh_pid=""
  viewer_pid=""
  cleanup_mission() {
    trap - INT TERM EXIT
    if [[ -n "$viewer_pid" ]]; then
      kill -TERM "$viewer_pid" 2>/dev/null || true
      wait "$viewer_pid" 2>/dev/null || true
    fi
    if [[ -n "$mission_ssh_pid" ]]; then
      kill -TERM "$mission_ssh_pid" 2>/dev/null || true
    fi
    echo
    echo "==> stopping mission started by deploy script"
    ssh "${ssh_opts[@]}" "$ssh_host" \
      "cd ${remote_dir} &&
       if [ -r '${mission_pid_file}' ]; then
         pid=\$(cat '${mission_pid_file}');
         kill -TERM \"\$pid\" 2>/dev/null || true;
         for i in 1 2 3 4 5 6 7 8 9 10; do
           kill -0 \"\$pid\" 2>/dev/null || break;
           sleep 0.2;
         done;
         kill -KILL \"\$pid\" 2>/dev/null || true;
         rm -f '${mission_pid_file}';
       fi" >/dev/null 2>&1 || true
  }
  trap cleanup_mission INT TERM EXIT

  echo "==> launching ${mission_name} on ${ssh_host}"
  echo "    telemetry -> ${telemetry_addr}"
  echo "    video -> ${video_dest}"
  echo "    control -> ${jetson_ip}:${control_port}"
  echo "    Ctrl-C stops only the mission launched by this script"
  mission_command="cd ${remote_dir} &&
    if pgrep -x src_3 >/dev/null 2>&1; then
      echo 'stopping stale src_3...' >&2;
      pkill -x src_3 2>/dev/null || true;
      for i in 1 2 3 4 5 6 7 8 9 10; do
        pgrep -x src_3 >/dev/null 2>&1 || break;
        sleep 0.3;
      done;
      pgrep -x src_3 >/dev/null 2>&1 && { echo 'src_3 still running' >&2; exit 1; };
    fi;
    echo \$\$ > '${mission_pid_file}';
     exec env AUV_ZED_STREAM_PORT='${zed_stream_port}'"
  if [[ -n "$video_dest" ]]; then
    mission_command+=" AUV_VIDEO_RTP_DEST='${video_dest}'"
  fi
  mission_command+=" ./zig-out/bin/src_3"
  if [[ "$watch_viewer" == 1 ]]; then
    build_laptop_viewer

    echo "==> starting Jetson mission"
    ssh -tt "${ssh_opts[@]}" "$ssh_host" "$mission_command" &
    mission_ssh_pid=$!
    mission_ready=0
    for _ in {1..20}; do
      if ssh "${ssh_opts[@]}" "$ssh_host" "cd ${remote_dir} && test -s '${mission_pid_file}'" 2>/dev/null; then
        mission_ready=1
        break
      fi
      if ! kill -0 "$mission_ssh_pid" 2>/dev/null; then
        break
      fi
      sleep 0.25
    done
    if [[ "$mission_ready" != 1 ]]; then
      wait "$mission_ssh_pid" 2>/dev/null || true
      echo "Jetson mission did not start." >&2
      exit 1
    fi

    echo "==> starting laptop viewer"
    viewer_args=(--teleop-host "$jetson_ip")
    if [[ "$mission_name" == "mission_control" ]]; then
      viewer_args+=(--mission-control)
    fi
    if [[ "$no_video" != 1 ]]; then
      if [[ "$viewer_backend" == "zed" ]]; then
        viewer_source="${jetson_ip}:${native_video_port}"
      else
        viewer_source="rtp://${video_host}:${rtp_video_port}"
      fi
      viewer_args+=(--video "$viewer_source")
    fi
    ./zig-out/bin/viewer "${viewer_args[@]}" &
    viewer_pid=$!
    wait "$viewer_pid"
  else
    ssh -tt "${ssh_opts[@]}" "$ssh_host" "$mission_command"
  fi
fi

echo "==> done"
echo "    Jetson: ${remote_dir}/zig-out/bin/src_3"
if [[ "$remote_plugin" == 1 ]]; then
  echo "    Jetson: ${remote_dir}/zig-out/lib/libauv_proteus_hwd.so"
fi
