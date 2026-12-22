#!/usr/bin/env bash
set -euo pipefail
printf 'ROS_DISTRO=%s\nROS_DOMAIN_ID=%s\nRMW=%s\nDISCOVERY=%s\n' "${ROS_DISTRO:-unset}" "${ROS_DOMAIN_ID:-default}" "${RMW_IMPLEMENTATION:-default}" "${ROS_AUTOMATIC_DISCOVERY_RANGE:-default}"
if [ "${ROS_DISTRO:-}" != "jazzy" ]; then
  echo "FAIL: source ROS 2 Jazzy first" >&2
  exit 1
fi
python3 --version
for pkg in rc_interfaces rc_control rc_vision rc_navigation rc_bringup; do
  ros2 pkg prefix "$pkg"
done
echo "Environment check only. No motion or sensor commands issued."
