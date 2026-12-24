#!/usr/bin/env bash
# Source only in a dedicated USER PC shell after sourcing Jazzy and this workspace.
# No package installation, remote SSH, ROS launch, daemon changes or motion.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo "Use: source scripts/real_robot_env.sh (in a dedicated Bash shell)" >&2
    exit 1
fi

_rokey_real_env() {
    local discovery_setup="${ROKEY_DISCOVERY_SETUP:-/etc/turtlebot4_discovery/setup.bash}"
    local share expected_share root ip
    root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)" || return 1
    if [[ "${ROS_DISTRO:-}" != jazzy ]] || ! command -v ros2 >/dev/null; then
        echo "FAIL: source /opt/ros/jazzy/setup.bash and this workspace first." >&2
        return 1
    fi
    if [[ "${AMENT_PREFIX_PATH:-}:${COLCON_PREFIX_PATH:-}:${PYTHONPATH:-}:${CMAKE_PREFIX_PATH:-}" == *tb4_sim_ws* ]]; then
        echo "FAIL: Gazebo overlay detected. Use a new dedicated shell." >&2
        return 1
    fi
    if [[ ! -r "$discovery_setup" ]]; then
        echo "FAIL: configure TurtleBot4 Discovery Server on this PC first: $discovery_setup" >&2
        return 1
    fi
    share="$(ros2 pkg prefix --share rc_navigation)" || return 1
    if [[ ! -d "$root/install" ]] || [[ "$(realpath "$share")" != "$(realpath "$root/install")/"* ]]; then
        # With --symlink-install the share directory is expected in install/;
        # allow neither a different checkout nor an external map by default.
        echo "FAIL: rc_navigation must resolve to this workspace's install/ (rebuild/source it)." >&2
        return 1
    fi
    expected_share="$share/maps"
    if [[ ! -r "$expected_share/robot2_map_v2.yaml" || ! -r "$expected_share/robot2_map_v2.pgm" || ! -r "$expected_share/robot2_map_v2.sha256" ]]; then
        echo "FAIL: default map files not installed; rebuild rc_navigation." >&2
        return 1
    fi
    if ! (cd "$expected_share" && sha256sum --check --status robot2_map_v2.sha256); then
        echo "FAIL: default map checksum mismatch; use the approved original robot2_map_v2." >&2
        return 1
    fi

    # Remove conflicting simulator/multicast/custom DDS profiles in this shell only.
    unset ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS
    unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
    unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
    # The machine-specific official setup holds the actual address. Never commit it.
    source "$discovery_setup" || return 1
    # The PDF's deployed profile: Domain 2, Fast DDS, one server in slot 2, UDP 11811.
    if [[ "${ROS_DOMAIN_ID:-}" != 2 || "${RMW_IMPLEMENTATION:-}" != rmw_fastrtps_cpp || ! "${ROS_DISCOVERY_SERVER:-}" =~ ^\;\;([^\;:]+):11811\;?$ ]]; then
        echo "FAIL: expected Domain 2 / Fast DDS / Discovery Server ID 2 port 11811." >&2
        echo "Check the local discovery configuration with the robot owner; discard this shell on failure." >&2
        return 1
    fi
    ip="${BASH_REMATCH[1]}"
    # The installed setup may source ROS again. Keep the local project overlay first.
    source "$root/install/local_setup.bash" || return 1
    if [[ "$(ros2 pkg prefix --share rc_navigation)" != "$share" ]]; then
        echo "FAIL: project overlay changed after discovery setup." >&2
        return 1
    fi
    export ROBOT_IP="$ip" ROBOT_NS=/robot2
    export MAP_ID=robot2_map_v2 MAP_PATH="$expected_share/robot2_map_v2.yaml"
    export USE_SIM_TIME=false  # Reference only: each ROS node/launch must set the parameter.
    printf 'ROBOT_NS=%s\nROS_DOMAIN_ID=%s\nMAP_ID=%s\nMAP_PATH=%s\nUSE_SIM_TIME=%s\n' \
        "$ROBOT_NS" "$ROS_DOMAIN_ID" "$MAP_ID" "$MAP_PATH" "$USE_SIM_TIME"
    echo "Profile loaded; no node or motion started. Inspect live sensors before integration."
}

_rokey_real_env
_rokey_real_result=$?
unset -f _rokey_real_env
if [[ "$_rokey_real_result" != 0 ]]; then
    unset _rokey_real_result
    echo "Discard this shell; do not launch real robot nodes after a failed setup." >&2
    return 1
fi
unset _rokey_real_result
return 0
