#!/usr/bin/env bash
set -eo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
mode=${1:-}; stage=${2:-}
[[ $mode == real || $mode == sim ]] || { echo 'Usage: mission.sh real|sim check|localization|rviz|webcam|follower|dummy|nav2|start|fake|start-event'; exit 2; }
[[ -z ${ROS_DISTRO:-} && -z ${AMENT_PREFIX_PATH:-} ]] || { echo 'Use a fresh shell without ROS overlays'; exit 2; }
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/local_setup.bash"
if [[ $mode == real ]]; then
 source "$ROOT/scripts/real_robot_env.sh"
 [[ ${ROS_DOMAIN_ID:-} == 2 ]] || exit 2
else
 unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
 export ROS_DOMAIN_ID=50 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=day3_sim RMW_IMPLEMENTATION=rmw_fastrtps_cpp
fi
for pkg in rc_mini_v3 rc_vision rc_interfaces turtlebot4_navigation; do
 share=$(ros2 pkg prefix --share "$pkg")
 [[ $(realpath "$share") == "$ROOT/install/"* ]] || { echo "Wrong overlay: $pkg $share"; exit 2; }
done
vision="$ROOT/src/rc_vision/config/webcam_params.yaml"
config="$ROOT/src/rc_mini_v3/config"
case "$mode:$stage" in
 *:check) python3 -c 'import rclpy, cv_bridge, cv2, numpy, ultralytics; from geometry_msgs.msg import PointStamped; from std_msgs.msg import String; from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Navigator'; echo 'Imports OK; no motion started';;
 real:localization) exec ros2 launch turtlebot4_navigation localization.launch.py namespace:=/robot2 map:="$MAP_PATH";;
 real:rviz) exec ros2 launch turtlebot4_viz view_navigation.launch.py namespace:=/robot2;;
 real:dummy) exec ros2 run rc_mini_v3 dummy_costmap --ros-args -r __ns:=/robot2;;
 real:nav2) echo 'Start only after follower [3/4]'; read -r -p 'Confirm [3/4] (YES): ' ok; [[ $ok == YES ]] || exit 2; exec ros2 launch turtlebot4_navigation nav2.launch.py namespace:=/robot2;;
 real:webcam) : "${CAMERA_ID:?Set approved camera number}" "${CALIBRATION_FILE:?Set approved JSON path}" "${CALIBRATION_SHA256:?Set independently approved SHA256}"; [[ $CAMERA_ID =~ ^[0-9]+$ && $CALIBRATION_SHA256 =~ ^[a-fA-F0-9]{64}$ && -f $CALIBRATION_FILE ]] || exit 2; [[ $(sha256sum "$CALIBRATION_FILE" | cut -d' ' -f1) == "${CALIBRATION_SHA256,,}" ]] || exit 2; exec ros2 run rc_vision webcam_yolo_node --ros-args --params-file "$vision" -p camera_id:="$CAMERA_ID" -p calibration_file:="$CALIBRATION_FILE" -p approved_calibration_sha256:="$CALIBRATION_SHA256";;
 real:follower) python3 "$ROOT/scripts/integrated_runtime_check.py" external; python3 -m rc_vision.webcam_graph external; read -r -p 'Robot docked, area clear, calibration approved, no other controller? (YES): ' ok; [[ $ok == YES ]] || exit 2; exec ros2 run rc_mini_v3 rc_follower --ros-args -r __ns:=/robot2 -r /tf:=/robot2/tf -r /tf_static:=/robot2/tf_static --params-file "$config/rc_follower.yaml" -p model_path:="$ROOT/models/best.pt" -p manual_real:=true -p require_start_event:=true -p wait_enter_before_go:=false;;
 sim:start) exec ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py world:=warehouse localization:=true nav2:=true rviz:=true;;
 sim:follower) exec ros2 run rc_mini_v3 rc_follower --ros-args --params-file "$config/rc_follower.yaml" --params-file "$config/rc_follower_sim.yaml" -p model_path:="$ROOT/models/best.pt";;
 sim:fake) shift 2; [[ $# == 2 ]] || { echo 'Supply x y; Ctrl+C stops observations (lost)'; exit 2; }; if [[ $1 == lost && $2 == lost ]]; then echo 'Stop the existing fake publisher (Ctrl+C); silence is target loss.'; exit 0; fi; [[ $1 =~ ^-?[0-9]+(\.[0-9]+)?$ && $2 =~ ^-?[0-9]+(\.[0-9]+)?$ ]] || exit 2; msg="{header: {frame_id: map}, point: {x: $1, y: $2, z: 0.0}}"; exec ros2 topic pub -r 5 /rc_vision/rc_car_point geometry_msgs/msg/PointStamped "$msg";;
 sim:start-event) exec ros2 topic pub --once --qos-reliability reliable --qos-durability transient_local /rc_event/started std_msgs/msg/String '{data: start}';;
 *) echo 'Invalid stage'; exit 2;;
esac
