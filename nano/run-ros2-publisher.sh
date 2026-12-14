#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
here=$(cd "$(dirname "$0")" && pwd)
if [ -n "${OPENVINS_ROS2_LOG:-}" ]; then
    exec >>"$OPENVINS_ROS2_LOG" 2>&1
fi
export LD_LIBRARY_PATH="$here/lib"
export AMENT_PREFIX_PATH="$here"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp SCHUR_ROS=1
# Use the waitset receive thread so shutdown does not depend on a UDP self-wakeup.
if [ -z "${CYCLONEDDS_URI:-}" ]; then
    export CYCLONEDDS_URI='<CycloneDDS><Domain><Internal><MultipleReceiveThreads>false</MultipleReceiveThreads></Internal></Domain></CycloneDDS>'
fi
exec "$here/lib/ld-linux-armhf.so.3" "$here/pose-publisher"
