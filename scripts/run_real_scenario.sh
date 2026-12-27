#!/usr/bin/env bash
# Actual ROS 2 Launch; no stage prompts. Explicit motion authorization required.
set -eo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$ROOT"
if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    echo 'Usage: bash scripts/run_real_scenario.sh authorize_motion:=true [webcam_source:=local|external] [rviz:=true|false] [require_start_event:=true]'
    exit 0
fi
[[ -z ${ROS_DISTRO:-} && -z ${AMENT_PREFIX_PATH:-} && -z ${COLCON_PREFIX_PATH:-} ]] ||
    { echo 'Use a fresh shell; activate only the agreed vision venv.' >&2; exit 1; }
authorized=false
webcam_source=local
for arg in "$@"; do
    case "$arg" in
        authorize_motion:=true) authorized=true ;;
        rviz:=true|rviz:=false|require_start_event:=true) ;;
        webcam_source:=local|webcam_source:=external) webcam_source="${arg#*=}" ;;
        *) echo "Unsupported argument: $arg" >&2; exit 2 ;;
    esac
done
[[ $authorized == true ]] || { echo 'After on-site checks, pass authorize_motion:=true; no launch started.' >&2; exit 1; }
[[ -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]] || { echo 'Desktop session required for original OpenCV windows.' >&2; exit 1; }
# No read prompts: use previously approved calibration variables from the local shell.
if [[ $webcam_source == local ]]; then
    : "${CAMERA_ID:?Set approved webcam device number}" "${CALIBRATION_FILE:?Set approved JSON path}" "${CALIBRATION_SHA256:?Set independently approved SHA256}"
    export CAMERA_ID CALIBRATION_FILE CALIBRATION_SHA256
    [[ $CALIBRATION_FILE == /* ]] || { echo 'Absolute calibration path required.' >&2; exit 1; }
fi
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/local_setup.bash"
source "$ROOT/scripts/real_robot_env.sh"
exec ros2 launch rc_bringup system.launch.py "$@"
