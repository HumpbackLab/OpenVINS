#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
out=${1:-$root/build/tests}
mkdir -p "$out"
cxx=( "${CXX:-g++}" -std=c++17 -Wall -Wextra -O2 )
read -ra eigen <<< "$(pkg-config --cflags eigen3)"
read -ra opencv <<< "$(pkg-config --cflags --libs opencv4)"
for test in gyro-ransac msckf-policy; do
    "${cxx[@]}" "${eigen[@]}" "$root/nano/tests/$test.cpp" -o "$out/$test"
    "$out/$test"
done
"${cxx[@]}" -pthread "$root/nano/tests/ive-pyramid.cpp" "$root/nano/ive-frontend.cpp" \
    "${opencv[@]}" -o "$out/ive-pyramid"
"$out/ive-pyramid"
"${cxx[@]}" "$root/benchmarks/openvins_replay/test_imu_feed.cpp" -o "$out/imu-feed"
"$out/imu-feed"
echo 'PASS gyro-ransac msckf-policy ive-pyramid imu-feed'
