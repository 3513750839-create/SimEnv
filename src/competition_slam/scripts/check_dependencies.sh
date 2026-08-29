#!/usr/bin/env bash
set -u -o pipefail

missing=0

require_command() {
  local name="$1"
  if command -v "$name" >/dev/null 2>&1; then
    printf '[OK] command: %s (%s)\n' "$name" "$(command -v "$name")"
  else
    printf '[MISSING] command: %s\n' "$name" >&2
    missing=1
  fi
}

require_file() {
  local name="$1"
  local path="$2"
  if [ -f "$path" ]; then
    printf '[OK] file: %s (%s)\n' "$name" "$path"
  else
    printf '[MISSING] file: %s (%s)\n' "$name" "$path" >&2
    missing=1
  fi
}

require_ros_package() {
  local name="$1"
  if rospack find "$name" >/dev/null 2>&1; then
    printf '[OK] ROS package: %s (%s)\n' "$name" "$(rospack find "$name")"
  else
    printf '[MISSING] ROS package: %s\n' "$name" >&2
    missing=1
  fi
}

if [ -f /opt/ros/noetic/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
else
  printf '[MISSING] ROS Noetic setup: /opt/ros/noetic/setup.bash\n' >&2
  missing=1
fi

if command -v rosversion >/dev/null 2>&1 && [ "$(rosversion -d)" = "noetic" ]; then
  printf '[OK] ROS distribution: noetic\n'
else
  printf '[MISSING] ROS distribution: noetic\n' >&2
  missing=1
fi

require_command cmake
require_command make
require_file "Livox SDK" /usr/local/lib/liblivox_sdk_static.a
require_ros_package pointcloud_to_laserscan

if [ "$missing" -ne 0 ]; then
  printf 'SLAM dependencies are incomplete. Install the listed requirements before building.\n' >&2
  exit 1
fi

printf 'SLAM dependency check passed.\n'
