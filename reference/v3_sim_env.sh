# 가상 실험 전용 터미널 설정. 사용법: source ~/turtlebot4_ws/sim_env.sh
# 이 터미널에만 적용되며 실제 로봇(도메인 2, discovery server)과 분리됩니다.
source /opt/ros/jazzy/setup.bash
source "$HOME/turtlebot4_ws/install/setup.bash"
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=50
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=day3_sim
alias sim-start='ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py world:=warehouse localization:=true nav2:=true rviz:=true'
PS1="[SIM] ${PS1#\[SIM\] }"
echo "[SIM] 가상 실험 모드: ROS_DOMAIN_ID=$ROS_DOMAIN_ID (실제 로봇과 분리됨)"
