#!/usr/bin/env bash
set -euo pipefail
mkdir -p probe-output
export LIBGL_ALWAYS_SOFTWARE=1
export ROS_DOMAIN_ID=83
export GZ_PARTITION=m11_headless_probe
unset DISPLAY
gz sim -s -r --headless-rendering -v 4 experiments/m11/probe.sdf >probe-output/gazebo.log 2>&1 &
GZ_PID=$!
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' '/probe/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' '/probe/image@sensor_msgs/msg/Image[gz.msgs.Image' '/probe/imu@sensor_msgs/msg/Imu[gz.msgs.IMU' >probe-output/bridge.log 2>&1 &
BRIDGE_PID=$!
trap 'kill "$GZ_PID" "$BRIDGE_PID" 2>/dev/null || true; wait "$GZ_PID" "$BRIDGE_PID" 2>/dev/null || true; cp -r "$HOME/.gz/rendering" probe-output/rendering 2>/dev/null || true' EXIT
python3 experiments/m11/probe.py
