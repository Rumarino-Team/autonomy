#!/usr/bin/env bash
# Build everything for Proteus + Jetson: native viewer on the laptop, aarch64 src_3
# cross-compiled here, pushed to the Jetson, and libauv_proteus_hwd.so built on the board.
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

  1. zig build viewer on this laptop (ground station)
  2. zig build install -Dtarget=aarch64-linux-gnu for the Jetson
  3. rsync src_3 to the Jetson
  4. rsync plugin inputs and zig build proteus-hwd on the Jetson (ZED/CUDA)

  Does not start the mission unless you pass --launch.

Environment: same as tools/jetson_deploy.sh (JETSON_IP, DESK_LINK_IP, PROTEUS_TELEMETRY_ADDR, ...).

Options:
  -h, --help           Show this help
  --launch, --watch    After building, start src_3 on the Jetson and the viewer here
  --no-viewer          Skip the laptop viewer build (runtime + Jetson plugin only)
  --no-video           Build viewer without a video backend; no RTP on the vehicle
  --viewer-backend B   zed or gstreamer (default: gstreamer)
  --runtime-only       Only cross-build and rsync src_3 (no plugin, no viewer)

Examples:
  $(basename "$0")
  $(basename "$0") --launch --viewer-backend gstreamer
  DESK_LINK_IP=192.168.50.1 JETSON_IP=192.168.50.2 $(basename "$0")
EOF
}

launch=0
no_viewer=0
no_video=0
runtime_only=0
viewer_backend="${JETSON_VIEWER_BACKEND:-gstreamer}"
extra=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h | --help) usage; exit 0 ;;
    --launch | --watch) launch=1 ;;
    --no-viewer) no_viewer=1 ;;
    --no-video) no_video=1 ;;
    --runtime-only) runtime_only=1 ;;
    --viewer-backend)
      shift
      [[ $# -gt 0 ]] || { echo "--viewer-backend requires zed or gstreamer" >&2; exit 1; }
      viewer_backend="$1"
      ;;
    --no-sync | --run | --sync-plugin | --build-viewer) extra+=("$1") ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 1 ;;
  esac
  shift
done

if [[ "$runtime_only" == 1 ]]; then
  exec "$root/tools/jetson_deploy.sh" --runtime-only "${extra[@]}"
fi

deploy_args=(--sync-plugin)
if [[ "$no_viewer" != 1 ]]; then
  deploy_args+=(--build-viewer)
fi
if [[ "$no_video" == 1 ]]; then
  deploy_args+=(--no-video)
fi
if [[ "$launch" == 1 ]]; then
  deploy_args+=(--watch)
fi

export JETSON_VIEWER_BACKEND="$viewer_backend"
if [[ "$runtime_only" != 1 ]]; then
  "$root/tools/ethernet_link.sh" jetson
fi
exec "$root/tools/jetson_deploy.sh" "${deploy_args[@]}" "${extra[@]}"