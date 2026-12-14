#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Based on fpga_vio/tools/build_armhf_static_deps.sh at 8fecb19d88e5.
set -euo pipefail

checkout() {
    local dir=$1 url=$2 rev=$3
    if [[ ! -d "$dir" ]]; then
          git init -q "$dir.tmp"
          git -C "$dir.tmp" fetch --depth=1 "$url" "$rev"
          git -C "$dir.tmp" checkout -q --detach FETCH_HEAD
          mv -T "$dir.tmp" "$dir"
    fi
    if [[ $(git -C "$dir" rev-parse HEAD) != "$rev" ]]; then
          echo "Use $rev for $dir, or set DEPS_WORK to a fresh directory" >&2
          exit 1
    fi
}

readonly PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
readonly TOOLS_DIR=$(realpath -m "${DEPS_WORK:-${PROJECT_ROOT}/deps/src}")
readonly PREFIX=$(realpath -m "${ARMHF_PREFIX:-${PROJECT_ROOT}/deps/armhf}")
readonly CROSS_COMPILE="${CROSS_COMPILE:-arm-linux-gnueabihf-}"
readonly CC="${CROSS_COMPILE}gcc"
readonly CXX="${CROSS_COMPILE}g++"
readonly NPROC="${JOBS:-4}"
readonly CPU_FLAGS="${A7_CPU_FLAGS:--mcpu=cortex-a7 -mfpu=neon-vfpv4 -mfloat-abi=hard}"
readonly BOOST_ADDR_MODEL="${BOOST_ADDR_MODEL:-32}"
readonly SYS_PROCESSOR="${SYS_PROCESSOR:-arm}"

command -v "${CXX}" >/dev/null 2>&1 || {
    echo "error: cross compiler not found: ${CXX}" >&2
    exit 1
}

mkdir -p "${TOOLS_DIR}" "${PREFIX}/lib" "${PREFIX}/include"

need() { [[ -n "${FORCE:-}" ]] || [[ ! -e "$1" ]]; }

# ---------------------------------------------------------------------------
# Boost 1.74 (filesystem system thread date_time atomic, link=static)
# ---------------------------------------------------------------------------
BOOST_SRC="${TOOLS_DIR}/boost_1_74_0"
if need "${PREFIX}/lib/cmake/Boost-1.74.0/BoostConfig.cmake" || need "${PREFIX}/lib/libboost_thread.a"; then
    if [[ ! -x "$BOOST_SRC/bootstrap.sh" ]]; then
        archive="$TOOLS_DIR/boost_1_74_0.tar.bz2"
        checksum=83bfc1507731a0906e387fc28b7ef5417d591429e51e788417fe9ff025e116b1
        if [[ ! -f "$archive" ]]; then
            curl -fSL --retry 3 https://archives.boost.io/release/1.74.0/source/boost_1_74_0.tar.bz2 -o "$archive.part"
            printf '%s  %s\n' "$checksum" "$archive.part" | sha256sum --check
            mv "$archive.part" "$archive"
        fi
        printf '%s  %s\n' "$checksum" "$archive" | sha256sum --check
        tar -xjf "$archive" -C "$TOOLS_DIR"
    fi
    echo "==> Building Boost (static, armhf)"
    if [[ ! -x "${BOOST_SRC}/b2" ]]; then
        (cd "${BOOST_SRC}" && ./bootstrap.sh --with-toolset=gcc)
    fi
    cat > "${TOOLS_DIR}/user-config.jam" <<EOF
using gcc : arm : ${CXX} : <compileflags>${CPU_FLAGS} ;
EOF
    (cd "${BOOST_SRC}" && ./b2 --user-config="${TOOLS_DIR}/user-config.jam" toolset=gcc-arm \
        target-os=linux architecture=arm address-model="${BOOST_ADDR_MODEL}" \
        binary-format=elf abi=aapcs variant=release link=static runtime-link=static \
        --prefix="${PREFIX}" --with-filesystem --with-system --with-thread \
        --with-date_time --with-atomic -j "${NPROC}" install)
else
    echo "==> Boost already installed"
fi

# ---------------------------------------------------------------------------
# Ceres Solver 1.14 (eigen + miniglog only, no suitesparse/lapack/gflags)
# ---------------------------------------------------------------------------
CERES_SRC="${TOOLS_DIR}/ceres-solver-1.14"
CERES_BUILD="${CERES_BUILD_DIR:-${TOOLS_DIR}/ceres-a7-build}"
if need "${PREFIX}/lib/cmake/Ceres/CeresConfig.cmake" || need "${PREFIX}/lib/libceres.a"; then
    checkout "$CERES_SRC" https://github.com/ceres-solver/ceres-solver.git facb199f3eda902360f9e1d5271372b7e54febe1
    echo "==> Building Ceres 1.14 (static, armhf)"
    cmake -S "${CERES_SRC}" -B "${CERES_BUILD}" \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR="${SYS_PROCESSOR}" \
        "-DCMAKE_C_COMPILER=${CC}" "-DCMAKE_CXX_COMPILER=${CXX}" \
        "-DCMAKE_C_FLAGS=${CPU_FLAGS}" "-DCMAKE_CXX_FLAGS=${CPU_FLAGS}" \
        "-DCMAKE_INSTALL_PREFIX=${PREFIX}" \
        -DCMAKE_INSTALL_LIBDIR=lib \
        -DMINIGLOG=ON -DGFLAGS=OFF -DSUITESPARSE=OFF -DLAPACK=OFF \
        -DCERES_USE_OPENMP=ON -DCERES_USE_TBB=OFF -DCERES_USE_CXX_THREADS=OFF \
        -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF
    cmake --build "${CERES_BUILD}" --parallel "${NPROC}"
    cmake --install "${CERES_BUILD}"
else
    echo "==> Ceres already installed"
fi

# ---------------------------------------------------------------------------
# OpenCV 4.5.4 (static; core imgproc imgcodecs calib3d features2d video;
# no external codecs so the static link has no 3rdparty dependencies)
# ---------------------------------------------------------------------------
OPENCV_SRC="${TOOLS_DIR}/opencv-4.5.4"
OPENCV_BUILD="${OPENCV_BUILD_DIR:-${TOOLS_DIR}/opencv-a7-static-build}"
if need "${PREFIX}/lib/cmake/opencv4/OpenCVConfig.cmake" || need "${PREFIX}/include/zlib.h" ||
   need "${PREFIX}/lib/libopencv_video.a"; then
    checkout "$OPENCV_SRC" https://github.com/opencv/opencv.git 4223495e6cd67011f86b8ecd9be1fa105018f3b1
    echo "==> Building OpenCV 4.5.4 (static, armhf, minimal modules)"
    cmake -S "${OPENCV_SRC}" -B "${OPENCV_BUILD}" \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR="${SYS_PROCESSOR}" \
        "-DCMAKE_C_COMPILER=${CC}" "-DCMAKE_CXX_COMPILER=${CXX}" \
        "-DCMAKE_C_FLAGS=${CPU_FLAGS} -O3" "-DCMAKE_CXX_FLAGS=${CPU_FLAGS} -O3" \
        "-DCMAKE_INSTALL_PREFIX=${PREFIX}" \
        -DBUILD_SHARED_LIBS=OFF \
        -DBUILD_LIST=core,imgproc,imgcodecs,calib3d,features2d,video,highgui \
        -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF \
        -DBUILD_opencv_apps=OFF -DBUILD_opencv_java=OFF \
        -DBUILD_opencv_python2=OFF -DBUILD_opencv_python3=OFF \
        -DBUILD_opencv_js=OFF \
        -DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF -DWITH_V4L=OFF \
        -DWITH_OPENCL=OFF -DWITH_OPENCL_SVM=OFF \
        -DWITH_GTK=OFF -DWITH_QT=OFF -DWITH_VTK=OFF \
        -DWITH_OPENMP=OFF -DWITH_TBB=OFF -DWITH_IPP=OFF -DWITH_ITT=OFF \
        -DWITH_ADE=OFF -DWITH_PROTOBUF=OFF -DBUILD_PROTOBUF=OFF \
        -DWITH_QUIRC=OFF \
        -DWITH_PNG=OFF -DWITH_JPEG=OFF -DWITH_TIFF=OFF -DWITH_WEBP=OFF \
        -DWITH_OPENJPEG=OFF -DWITH_JASPER=OFF -DWITH_ZLIB=OFF \
        -DBUILD_PNG=OFF -DBUILD_JPEG=OFF -DBUILD_TIFF=OFF -DBUILD_WEBP=OFF \
        -DBUILD_OPENJPEG=OFF -DBUILD_JASPER=OFF \
        -DWITH_EIGEN=ON -DWITH_CAROTENE=OFF \
        -DCPU_BASELINE=NEON -DCPU_DISPATCH= \
        -DENABLE_PRECOMPILED_HEADERS=OFF
    cmake --build "${OPENCV_BUILD}" --parallel "${NPROC}"
    cmake --install "${OPENCV_BUILD}"
    install -m 0644 "$OPENCV_SRC"/3rdparty/zlib/{zlib.h,zconf.h} "$PREFIX/include/"
else
    echo "==> OpenCV already installed"
fi

echo
echo "ARM static dependency prefix ready: ${PREFIX}"
echo "  Boost : ${PREFIX}/lib/libboost_filesystem.a"
echo "  Ceres : ${PREFIX}/lib/libceres.a"
echo "  OpenCV: ${PREFIX}/lib/cmake/opencv4/OpenCVConfig.cmake"
