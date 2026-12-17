#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(cd -- "$here/.." && pwd)
tidesense=$(realpath "${1:-${TIDESENSE_SDK:?Pass the TideSense checkout as argument 1 or set TIDESENSE_SDK}}")
out=$(realpath -m "${2:-$root/build/nano/ros2}")
reference="$tidesense/install/native-dds"
sources="$reference/ws/src"
work=$(realpath -m "${OPENVINS_ROS2_BUILD_DIR:-$out/../ros2-armv7-build}")
prefix="${OPENVINS_ROS2_ARMV7_PREFIX:-$work/install}"
if [[ -z ${OPENVINS_ROS2_ARMV7_PREFIX:-} ]]; then
    if [[ ! -f "$reference/venv/bin/activate" || ! -x "$reference/venv/bin/python3" || ! -d "$sources/cyclonedds" ]]; then
        echo "Prepare the pinned DDS sources with $tidesense/scripts/schurvins/native_dds/build.sh first" >&2
        exit 1
    fi
    source "$tidesense/scripts/ros2-setup.sh"
    tidesense_source_ros2
    source "$reference/venv/bin/activate"
    if ! command -v colcon >/dev/null; then
        echo "colcon is required in the Nano ROS 2 build environment" >&2
        exit 1
    fi
    mkdir -p "$work"
    (
        cd "$work"
        export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CMAKE_BUILD_PARALLEL_LEVEL=${JOBS:-6}
        colcon --log-base "$work/log" build --merge-install --executor sequential \
            --base-paths "$sources" --build-base "$work/build" --install-base "$prefix" \
            --packages-up-to rclc geometry_msgs std_msgs rmw_cyclonedds_cpp \
            --cmake-args -Ulibyaml_vendor_DIR -Uyaml_DIR -DCMAKE_TOOLCHAIN_FILE="$here/ros2-armv7.cmake" \
            -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON -DBUILD_TESTING=OFF \
            -DPYTHON_EXECUTABLE="$reference/venv/bin/python3" -DPython3_EXECUTABLE="$reference/venv/bin/python3" \
            -DRMW_IMPLEMENTATION=rmw_cyclonedds_cpp -DRMW_IMPLEMENTATION_DISABLE_RUNTIME_SELECTION=ON \
            -DRCL_LOGGING_IMPLEMENTATION=rcl_logging_noop -DTRACETOOLS_DISABLED=ON -DTRACETOOLS_STATUS_CHECKING_TOOL=OFF \
            -DBUILD_IDLC=OFF -DBUILD_DDSPERF=OFF -DBUILD_EXAMPLES=OFF \
            -DENABLE_SECURITY=OFF -DENABLE_SSL=OFF -DENABLE_SHM=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON
    )
fi
set -u
prefix=$(realpath "$prefix")
bridge="$tidesense/scripts/schurvins"
test -f "$bridge/ros_bridge_native.cpp"
test -f "$prefix/lib/librmw_cyclonedds_cpp.so"
mkdir -p "$out/lib"
includes=(-I"$prefix/include" -I"$bridge")
for directory in "$prefix/include/"*; do
    if [[ -d "$directory/${directory##*/}" ]]; then
        includes+=(-I"$directory")
    fi
done
arm-linux-gnueabihf-g++ -std=c++17 -O2 -mcpu=cortex-a7 -mfpu=neon-vfpv4 -mfloat-abi=hard \
    "${includes[@]}" "$here/ros2-publisher.cpp" "$bridge/ros_bridge_native.cpp" \
    -L"$prefix/lib" -Wl,-rpath-link,"$prefix/lib" \
    -lrclc -lrcl -lgeometry_msgs__rosidl_typesupport_c -lgeometry_msgs__rosidl_generator_c \
    -lstd_msgs__rosidl_typesupport_c -lrosidl_runtime_c -lrcutils -pthread -o "$out/pose-publisher"
install -m 0755 "$here/run-ros2-publisher.sh" "$out/run-publisher.sh"

python3 - "$prefix" "$out" "$sources" <<'PY'
from pathlib import Path
import re
import shutil
import subprocess
import sys

prefix, out, sources = map(Path, sys.argv[1:])
lib = out / "lib"
cross = "arm-linux-gnueabihf-"
copied = set()

def copy_library(name):
    target = lib / name
    if name not in copied:
        source = prefix / "lib" / name
        if not source.is_file():
            source = Path(subprocess.check_output(
                [cross + "g++", "-print-file-name=" + name], text=True).strip())
        if not source.is_file():
            raise SystemExit(f"Missing ARMv7 ROS 2 runtime library {name}")
        shutil.copy2(source.resolve(), target)
        copied.add(name)
    return target

# ROSIDL chooses the introspection type support at runtime through dlopen.
pending = [out / "pose-publisher", copy_library("ld-linux-armhf.so.3")]
for typesupport in (prefix / "lib").glob("*__rosidl_typesupport_introspection_*.so"):
    pending.append(copy_library(typesupport.name))
pending.append(copy_library("librmw_cyclonedds_cpp.so"))
seen = set()
while pending:
    binary = pending.pop()
    if binary in seen:
        continue
    seen.add(binary)
    header = subprocess.check_output([cross + "readelf", "-hW", binary], text=True)
    if not re.search(r"Machine:\s+ARM\b", header):
        raise SystemExit(f"Expected ARMv7 ELF: {binary}")
    info = subprocess.check_output([cross + "readelf", "-dW", binary], text=True)
    for name in re.findall(r"Shared library: \[(.*?)\]", info):
        pending.append(copy_library(name))
subprocess.run([cross + "strip", "--strip-unneeded", *sorted(seen)], check=True)

resources = prefix / "share/ament_index"
if resources.is_dir():
    index = out / "share/ament_index"
    shutil.copytree(resources, index, dirs_exist_ok=True)
    # The deployed prefix is self-contained. Keep the markers, but do not
    # advertise host build directories or host ROS underlays on the Nano.
    for marker in (index / "resource_index/parent_prefix_path").glob("*"):
        if marker.is_file():
            marker.write_bytes(b"")
for source in sources.rglob("*"):
    if source.is_file() and source.name.lower().startswith(("license", "copying", "notice")):
        target = out / "licenses" / source.relative_to(sources)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)
PY
printf 'Built ARMv7 ROS 2 publisher at %s\n' "$out"
