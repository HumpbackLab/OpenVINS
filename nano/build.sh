#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Keep the estimator (glibc armhf) and camera/IVE (vendor musl) toolchains separate.
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(cd "$here/.." && pwd)
: "${TIDESENSE_SDK:?Source scripts/nano/env.sh in the TideSense workspace first}"
sdk=$(realpath "${CV610_SDK_DIR:-$TIDESENSE_SDK/Hi3516CV610}")
cam=$(realpath "${TIDE_CAM_DIR:-$TIDESENSE_SDK/tide_cam}")
out=$(realpath -m "${1:-$root/build/nano}")
cross=${CV610_CROSS:-arm-v01c02-linux-musleabi-}
libs=$sdk/soc/libs/musl
runtime=(ss_mpi_ive ot_osal ot_base ot_sys ot_vb ot_vca ot_pm ot_irq securec)
npu=${OPENVINS_NPU:-OFF}
precision=${OPENVINS_PRECISION:-fp32}
case "$precision" in
    fp32) use_fp32=ON; name=openvins_mono_fp32 ;;
    fp64) use_fp32=OFF; name=openvins_mono ;;
    *) echo 'OPENVINS_PRECISION must be fp32 or fp64' >&2; exit 2 ;;
esac
case "$npu" in ON|OFF) ;; *) echo 'OPENVINS_NPU must be ON or OFF' >&2; exit 2 ;; esac
for path in "$cam/recording/cv610/live-imu.h" "$cam/src/cv610/camera_isp.c" \
            "$sdk/output/mpp/ko/ot_mipi_rx.ko" "$libs/libss_mpi_ive.so"; do
    if [[ ! -f "$path" ]]; then
        echo "Missing $path. Check TIDE_CAM_DIR and build MPP modules for the Nano kernel." >&2
        exit 1
    fi
done
arm=${OPENVINS_ARM_BUILD:-$out/arm-$precision}
prefix=${ARMHF_PREFIX:-$root/deps/armhf}
"$root/tools/build-arm.sh" "$arm" -DOPENVINS_FP32_BACKEND="$use_fp32" \
    -DOPENVINS_LIVE=ON -DOPENVINS_NPU="$npu" -DTIDE_CAM_DIR="$cam" \
    -DOPENVINS_ZLIB_INCLUDE="${OPENVINS_ZLIB_INCLUDE:-$prefix/include}"

mkdir -p "$out/bundle/bin" "$out/bundle/share/"{full120,half120} "$out/ive/lib" "$out/ive/ko"
install -m 0755 "$arm/stage/bin/${name}_live" "$out/bundle/bin/"
# The replay frontend selects CPU or IVE at runtime via OPENVINS_IVE_HELPER.
for suffix in '' _ive; do
    install -m 0755 "$arm/stage/bin/openvins_replay_benchmark" "$out/bundle/bin/$name$suffix"
done
cp "$arm/stage/share/openvins/euroc_mav/"*.yaml "$out/bundle/share/full120/"
sed -i -E \
    -e 's/^num_pts: [0-9]+/num_pts: 120/' \
    -e 's/^histogram_method: "HISTOGRAM"/histogram_method: "NONE"/' \
    "$out/bundle/share/full120/estimator_config.yaml"
cp "$out/bundle/share/full120/"*.yaml "$out/bundle/share/half120/"
sed -i -E \
    -e 's/^init_max_disparity: [0-9.]+/init_max_disparity: 5.0/' \
    -e 's/^downsample_cameras: false/downsample_cameras: true/' \
    "$out/bundle/share/half120/estimator_config.yaml"
install -m 0755 "$here/run-board.sh" "$out/bundle/run-board.sh"
install -d "$out/bundle/config"
install -m 0644 "$root/config/tidesense_nano/"{estimator_config.yaml,kalibr_imu_chain.yaml,kalibr_imucam_chain.yaml} \
    "$out/bundle/config/"

cmake -S "$here/live-camera" -B "$out/camera-build" \
    -DCMAKE_TOOLCHAIN_FILE="$cam/cmake/cv610-musl.cmake" \
    -DTIDE_CAM_DIR="$cam" -DTIDE_CAM_SDK_ROOT="$sdk" -DTIDE_CAM_BACKEND=CV610 -DTIDE_CAM_BUILD_EXAMPLES=OFF \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$out/bundle/live"
cmake --build "$out/camera-build" -j"${JOBS:-4}"
cmake --install "$out/camera-build"

"${cross}gcc" -Os -std=c11 -Wall -Wextra -Werror \
    -isystem "$sdk/soc/include" -isystem "$sdk/soc/config/gcc" \
    -isystem "$sdk/examples/mpp/common/sdk_init" \
    "$here/ive-lk-worker.c" "$here/ive-lk-service.c" -Wl,-rpath-link,"$libs" -L"$libs" -Wl,--start-group \
    "$libs/libss_mpi.a" "$libs/libss_mpi_sysmem.a" "${runtime[@]/#/-l}" \
    -Wl,--end-group -lstdc++ -pthread -lm -o "$out/ive/ive-lk-worker"
"${cross}strip" "$out/ive/ive-lk-worker"

if [[ "$npu" == ON ]]; then
    mkdir -p "$out/npu/lib"
    install -m 0755 "$arm/stage/bin/${name}_npu" "$out/bundle/bin/"
    npu_runtime=(libsvp_acl.so libsvp_aicpu.so libprotobuf-c.so.1)
    "${cross}gcc" -O3 -std=c11 -Wall -Wextra -Werror \
        -isystem "$sdk/soc/include" -isystem "$sdk/soc/config/gcc" \
        -isystem "$sdk/examples/mpp/common/sdk_init" \
        "$here/npu-gaussian-worker.c" -Wl,-rpath-link,"$libs" -L"$libs" -Wl,--start-group \
        "$libs/libss_mpi.a" "$libs/libss_mpi_sysmem.a" \
        -lsvp_acl -lprotobuf-c -lot_osal -lot_base -lot_vb -lot_vca -lot_sys -lot_pm -lot_irq -lsecurec \
        -Wl,--end-group -lstdc++ -pthread -lm -o "$out/npu/npu-gaussian-worker"
    "${cross}strip" "$out/npu/npu-gaussian-worker"
    install -m 0644 "$here/gaussian-u8.om" "$out/npu/"
    for lib in "${npu_runtime[@]}"; do
        install -m 0644 "$libs/$lib" "$out/npu/lib/"
    done
fi
modules=(sys_config ot_osal ot_mmz ot_base ot_user_irq ot_user_proc ot_sys ot_user_irq_mmap)
for lib in "${runtime[@]}"; do
    install -m 0644 "$libs/lib$lib.so" "$out/ive/lib/"
done
for module in "${modules[@]}"; do
    install -m 0644 "$sdk/output/mpp/ko/$module.ko" "$out/ive/ko/"
done
sed -e 's|^cd .*lib/tidesense-nano/modules"$|cd "$(dirname "$0")/ko"|' \
    -e '/^load ot_mipi_rx$/d' "$cam/src/cv610/load-mpp" > "$out/ive/load-mpp.sh"
