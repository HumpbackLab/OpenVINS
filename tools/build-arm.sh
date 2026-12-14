#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
out=$(realpath -m "${1:-$root/build/arm}")
if (( $# )); then shift; fi
prefix=$(realpath -m "${ARMHF_PREFIX:-$root/deps/armhf}")
for lib in boost_thread ceres opencv_video; do
    if [[ ! -f "$prefix/lib/lib$lib.a" ]]; then
        echo "Missing $prefix/lib/lib$lib.a. Run tools/build-deps.sh or set ARMHF_PREFIX." >&2
        exit 1
    fi
done
cross=${CROSS_COMPILE:-arm-linux-gnueabihf-}
cmake -S "$root/benchmarks/openvins_replay" -B "$out" \
    -DCMAKE_INSTALL_PREFIX="$out/stage" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR=arm \
    -DCMAKE_CXX_COMPILER="${cross}g++" \
    '-DCMAKE_CXX_FLAGS=-mcpu=cortex-a7 -mfpu=neon-vfpv4 -mfloat-abi=hard' \
    -DREQUIRE_CROSS_BUILD=ON -DREPLAY_LINK_STATIC=ON \
    -DCMAKE_PREFIX_PATH="$prefix" -DOPENVINS_OPENCV_ROOT="$prefix" \
    -DBoost_ROOT="$prefix" -DCeres_DIR="$prefix/lib/cmake/Ceres" "$@"
cmake --build "$out" --parallel "${JOBS:-4}"
cmake --install "$out" --strip
