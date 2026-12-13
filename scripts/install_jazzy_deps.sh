#!/usr/bin/env bash
set -euo pipefail

if [[ $EUID == 0 ]]; then
    apt=(apt-get)
else
    apt=(sudo apt-get)
fi
"${apt[@]}" update
"${apt[@]}" install -y --no-install-recommends \
    build-essential cmake git libyaml-cpp-dev nlohmann-json3-dev \
    python3-colcon-common-extensions python3-venv \
    ros-jazzy-launch-testing-ament-cmake ros-jazzy-rosbag2-cpp \
    ros-jazzy-rosbag2-py ros-jazzy-rosbag2-storage-sqlite3
