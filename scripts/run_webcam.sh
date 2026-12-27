#!/usr/bin/env bash
# Optional reference adapter: TEAM CAMERA PC only. Never on main PC.
set -eo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$ROOT"
[[ ! -e "$ROOT/src/rc_vision/COLCON_IGNORE" ]] || { echo "Reference adapter disabled in main checkout; use the team webcam workspace." >&2; exit 1; }
[[ -z ${ROS_DISTRO:-} && -z ${AMENT_PREFIX_PATH:-} && -z ${COLCON_PREFIX_PATH:-} ]] || { echo 'Use a fresh shell with only the vision venv'; exit 1; }
: "${CAMERA_ID:?Set calibrated camera ID}" "${CALIBRATION_FILE:?Set approved JSON absolute path}" "${CALIBRATION_SHA256:?Set independently approved SHA256}"
[[ $CALIBRATION_FILE == /* ]] || { echo 'Absolute calibration path required'; exit 1; }
[[ -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]] || { echo 'Desktop session required'; exit 1; }
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/local_setup.bash"
source "$ROOT/scripts/real_robot_env.sh"
python3 "$ROOT/scripts/webcam_pc_preflight.py"
[[ $# == 0 ]] || { echo "No extra arguments; set approved environment variables"; exit 2; }
exec ros2 launch rc_vision webcam.launch.py camera_id:="$CAMERA_ID" calibration_file:="$CALIBRATION_FILE" approved_calibration_sha256:="$CALIBRATION_SHA256"
