#!/usr/bin/env bash
# Simulator-only launch prefix. Keep launch's PID and both pipe writers.
set -euo pipefail
bridge=$1/lib/ros_gz_bridge/parameter_bridge
shift
if [[ ${1##*/} != ros2 || $2 != run || $3 != ros_gz_bridge || $4 != parameter_bridge ]]; then
    echo "Unexpected command for K4 bridge prefix" >&2
    exit 2
fi
shift 4
for topic in "$@"; do
    if [[ $topic == '/model/robot_4/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose' ]]; then
        exec "$bridge" "$@"
    fi
done
echo "Missing K4 pose bridge topic" >&2
exit 2
