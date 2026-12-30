#!/bin/bash
set -e

# Source ROS2 environment
source /opt/vulcanexus/jazzy/setup.bash
source ./install/setup.bash

# `docker stop` sends SIGTERM, which `ros2 run` does not forward to the node.
# Translate it to SIGINT sent to the whole process group (ros2 run + node), so the
# node can close the BLE connection before exiting.
# `set -m` is required: without job control, background jobs ignore SIGINT and get no own process group.
set -m
ros2 run braccio_ros braccio_ros /app/braccio_ros/braccio_ros.json &
pid=$!

trap 'kill -INT -- -"$pid" 2>/dev/null' TERM INT

# The first wait is interrupted by the trap; the second waits for the real exit.
wait "$pid" || true
wait "$pid" 2>/dev/null || true
