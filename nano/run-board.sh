#!/bin/sh
set -eu

cd "$(dirname "$0")"
mode=${1:-ive}
if [ "$mode" = record ]; then
    [ "$#" -eq 4 ] || { echo "Usage: $0 record OUTPUT_DIR SECONDS RECORDING_ID" >&2; exit 2; }
    export TIDE_CAM_CV610_PREFIX="$PWD/live"
    exec bin/openvins_mono_fp32_live --record "$2" "$3" "$4" "$PWD/live/bin/openvins-camera-worker"
fi
precision=${OPENVINS_BACKEND:-fp32}
name=${2:-$mode-$precision}
samples=${3:-0}
dataset=${4:-dataset}
config=${OPENVINS_CONFIG_DIR:-share/full120}

case "$name" in
    ''|*[!a-zA-Z0-9_-]*) echo "Invalid result name" >&2; exit 2 ;;
esac
unset OPENVINS_MIXED_COVARIANCE
case "$precision" in
    fp32|mixed)
        runner=bin/openvins_mono_fp32
        export OPENVINS_FP32_PACKED_MA=${OPENVINS_FP32_PACKED_MA:-1}
        export OPENVINS_COMPRESS=${OPENVINS_COMPRESS:-householder}
        if [ "$precision" = mixed ]; then
            export OPENVINS_MIXED_COVARIANCE=1
        fi
        ;;
    fp64) runner=bin/openvins_mono ;;
    *) echo "OPENVINS_BACKEND must be fp32, mixed or fp64" >&2; exit 2 ;;
esac
unset OPENVINS_IVE_HELPER OPENVINS_GAUSSIAN_WORKER OPENVINS_GAUSSIAN_MODEL OPENVINS_GAUSSIAN_LOG
case "$mode" in
    cpu) ;;
    ive)
        runner=${runner}_ive
        export OPENVINS_TRACKER=lk
        export LD_LIBRARY_PATH="$PWD/ive/lib"
        export OPENVINS_IVE_HELPER="$PWD/ive/ive-lk-worker"
        export OPENVINS_IVE_LOG="$PWD/results/$name-ive.log"
        ;;
    npu)
        runner=${runner}_npu
        export OPENVINS_TRACKER=orb
        export LD_LIBRARY_PATH="$PWD/npu/lib:$PWD/ive/lib"
        export OPENVINS_GAUSSIAN_WORKER="$PWD/npu/npu-gaussian-worker"
        export OPENVINS_GAUSSIAN_MODEL="$PWD/npu/gaussian-u8.om"
        export OPENVINS_GAUSSIAN_LOG="$PWD/results/$name-npu.log"
        test -x "$OPENVINS_GAUSSIAN_WORKER"
        test -r "$OPENVINS_GAUSSIAN_MODEL"
        ;;
    live)
        if [ "$#" -gt 3 ]; then
            echo "Usage: $0 live [result-name] [frames]" >&2
            exit 2
        fi
        config=${OPENVINS_CONFIG_DIR:-config}
        if [ -z "${OPENVINS_CAMERA_CONFIG:-}" ] && [ -f "$config/camera.conf" ]; then
            export OPENVINS_CAMERA_CONFIG="$config/camera.conf"
        fi
        runner=${runner}_live
        test -x live/bin/openvins-camera-worker
        ;;
    *) echo "Usage: $0 ive|cpu|npu [result-name] [samples] [dataset-path] or $0 live [result-name] [frames]" >&2; exit 2 ;;
esac
test -x "$runner"
test -f "$config/estimator_config.yaml"

mkdir -p results
case "${OPENVINS_ROS2:-0}" in
    0) ;;
    1)
        export OPENVINS_ROS2_PUBLISHER="$PWD/ros2/run-publisher.sh"
        if [ ! -x "$OPENVINS_ROS2_PUBLISHER" ]; then
            echo "Build and deploy the ros2/ directory with build-ros2.sh" >&2
            exit 2
        fi
        export OPENVINS_ROS2_LOG="$PWD/results/$name-ros2.log"
        : > "$OPENVINS_ROS2_LOG"
        ;;
    *) echo "OPENVINS_ROS2 must be 0 or 1" >&2; exit 2 ;;
esac
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
if [ "$mode" = live ]; then
    export TIDE_CAM_CV610_PREFIX="$PWD/live"
    exec "$runner" "$config" "$samples" "results/$name-poses.csv" "$PWD/live/bin/openvins-camera-worker" \
        2>"results/$name-live.log"
fi
unset OPENVINS_STATIONARY_LOG
case "${OPENVINS_REPLAY_ZUPT:-0}" in
    0) ;;
    1) export OPENVINS_STATIONARY_LOG="$PWD/results/$name-zupt.csv" ;;
    *) echo "OPENVINS_REPLAY_ZUPT must be 0 or 1" >&2; exit 2 ;;
esac
case "$mode" in
    ive) sh ive/load-mpp.sh; : > "$OPENVINS_IVE_LOG" ;;
    npu) sh ive/load-mpp.sh; : > "$OPENVINS_GAUSSIAN_LOG" ;;
esac
export OPENVINS_DETAIL_CSV="results/$name-detail.csv"
"$runner" --dataset "$dataset" --config-dir "$config" --profile mono --native-init \
    --samples "$samples" --warmup 5 --max-slam 0 --opencv-threads 1 \
    --trajectory "results/$name-poses.csv" --stage-timing "results/$name-stages.csv" --json \
    >"results/$name.json" 2>"results/$name.log"
cat "results/$name.json"
