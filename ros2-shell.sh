#!/usr/bin/env bash
set -e

WS="$HOME/DRISHTI/ros2_ws"

sudo docker run --rm -it \
    --platform linux/arm64 \
    --network host \
    --ipc host \
    --user "$(id -u):$(id -g)" \
    -e HOME=/tmp \
    -e ROS_DOMAIN_ID=42 \
    -v "$WS:/workspaces/drishti_ros2" \
    -w /workspaces/drishti_ros2 \
    ros:lyrical-ros-base \
    bash -lc 'source /opt/ros/lyrical/setup.bash; exec bash'
