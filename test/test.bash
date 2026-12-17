#!/bin/bash
# SPDX-FileCopyrightText: 2026 Kazutoshi Murata
# SPDX-License-Identifier: BSD-3-Clause

set -e

dir=~
[ "$1" != "" ] && dir="$1"

cd "$dir/ros2_ws"
source /opt/ros/jazzy/setup.bash
colcon build --packages-select cmd_vel_guard
source install/setup.bash

export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

LOG_FILE=/tmp/cmd_vel_guard.log
ros2 launch cmd_vel_guard cmd_vel_guard.launch.py > "$LOG_FILE" 2>&1 &
LAUNCH_PID=$!

cleanup() {
    kill "$LAUNCH_PID" 2>/dev/null || true
    wait "$LAUNCH_PID" 2>/dev/null || true
}
trap cleanup EXIT

sleep 1

if ! python3 "$dir/ros2_ws/src/cmd_vel_guard/test/check_guard.py"; then
    echo "=== Node log ==="
    cat "$LOG_FILE"
    exit 1
fi

cleanup
trap - EXIT

# Check fallback behavior when a non-positive parameter is given
PARAM_LOG=/tmp/cmd_vel_guard_param.log
timeout 2 ros2 run cmd_vel_guard cmd_vel_guard --ros-args -p max_linear_vel:=-1.0 > "$PARAM_LOG" 2>&1 || true
cat "$PARAM_LOG"
grep -q "must be positive; using default" "$PARAM_LOG"

echo "OK"
