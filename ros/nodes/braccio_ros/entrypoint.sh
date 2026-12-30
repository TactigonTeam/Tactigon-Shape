#!/bin/bash
set -e

# Source ROS2 environment
source /opt/vulcanexus/jazzy/setup.bash
source ./install/setup.bash

exec ros2 run braccio_ros braccio_ros /app/braccio_ros/braccio_ros.json
