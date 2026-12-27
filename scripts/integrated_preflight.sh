#!/usr/bin/env bash
# Optional read-only diagnostic; does not alter mission.sh, config or runtime.
set -eo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
mode=${1:-main}
[[ $# -le 1 && ( $mode == main || $mode == real || $mode == graph ) ]] || {
    echo "Usage: bash scripts/integrated_preflight.sh main|real|graph" >&2; exit 2;
}
fail() { echo "FAIL: $*" >&2; exit 1; }
[[ -z ${ROS_DISTRO:-} && -z ${AMENT_PREFIX_PATH:-} && -z ${COLCON_PREFIX_PATH:-} ]] ||
    fail "Use a fresh shell without ROS overlays; activate only the agreed vision venv."
[[ -r /opt/ros/jazzy/setup.bash ]] || fail "ROS 2 Jazzy not installed."
[[ -r "$ROOT/install/local_setup.bash" ]] || fail "Workspace not built. Follow INTEGRATION.md."
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/local_setup.bash"
if [[ $mode != main ]]; then
    source "$ROOT/scripts/real_robot_env.sh" || fail "Real profile rejected; use a new shell."
fi
if [[ $mode == graph ]]; then
    # Discovery queries only; no publish, action calls, launch, or parameter writes.
    # Not a readiness gate: sensor publishers may be absent while docked.
    echo "=== Nodes ==="; timeout 15 ros2 node list
    echo "=== Topics and types ==="; timeout 15 ros2 topic list -t
    echo "=== Actions and types ==="; timeout 15 ros2 action list -t
    for name in /rc_vision/rc_car_point /rc_event/started /rc_vision/dummy_point /robot2/scan /robot2/odom \
        /robot2/oakd/rgb/image_raw/compressed /robot2/oakd/stereo/image_raw \
        /robot2/oakd/rgb/camera_info /robot2/tf /robot2/tf_static \
        /robot2/cmd_vel_nav /robot2/cmd_vel_smoothed /robot2/collision_monitor_state \
        /robot2/cmd_vel /robot2/cmd_vel_unstamped; do
        echo "=== $name ==="
        timeout 10 ros2 topic info "$name" -v || echo "UNAVAILABLE: inspect stage, network and node settings."
    done
    echo "Graph snapshot only; not a sensor freshness, motion-authority or safety test."
    exit 0
fi
for pkg in rc_bringup rc_mini_v3 rc_navigation turtlebot4_navigation turtlebot4_viz; do
    share=$(ros2 pkg prefix --share "$pkg") || fail "Missing package: $pkg"
    [[ $(realpath "$share") == "$ROOT/install/"* ]] || fail "Wrong overlay: $pkg ($share)"
    echo "PASS: local package $pkg"
done
# Verify the Python environment actually selected by the ROS console scripts, not only PATH.
python3 "$ROOT/scripts/integrated_runtime_check.py" main

if [[ $mode == real ]]; then
    python3 -m rc_mini_v3.remote_webcam_graph
fi
