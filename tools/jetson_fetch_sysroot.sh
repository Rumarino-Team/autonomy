#!/usr/bin/env bash
# Pull a minimal Jetson root tree for aarch64 cross-linking of libauv_proteus_hwd.so
# from the laptop (optional; jetson_deploy.sh is usually simpler).
set -euo pipefail

host="${JETSON_HOST:-jetson-2}"
dest="${1:-$HOME/jetson-sysroot}"

mkdir -p "$dest/usr/local" "$dest/usr/lib"
echo "Fetching sysroot from ${host} into ${dest}"

rsync -avz "${host}:/usr/local/zed/" "${dest}/usr/local/zed/"
rsync -avz "${host}:/usr/local/cuda/" "${dest}/usr/local/cuda/"
rsync -avz "${host}:/usr/lib/aarch64-linux-gnu/" "${dest}/usr/lib/aarch64-linux-gnu/"

echo "Build on laptop:"
echo "  zig build install -Dtarget=aarch64-linux-gnu -Dzed -Djetson-sysroot=${dest} -Dproteus-telemetry-addr=..."
