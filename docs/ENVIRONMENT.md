# 개발 환경 / 재현 규약

| 항목 | 기준 |
|---|---|
| OS, ROS, Python | Ubuntu 24.04, ROS 2 Jazzy, Python 3.12 |
| 시뮬레이션 | Gazebo Harmonic (별도 설치; 현재 real/sim Launch 비활성) |
| PC간 DDS | ROS_DOMAIN_ID/RMW/namespace 팀 합의; 실제 TurtleBot4 설정 확인 |
| fake/contract | ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, 별도 DOMAIN ID 권장 |
| 모델 및 보정 | 파일 경로/버전/checksum을 HANDOFF에 적고 실제 raw 영상/키/가중치 커밋 금지 |

개인 노트북의 기존 ROS 환경을 보존한다. 다른 프로젝트 / GPU PC용 DDS profile을 강제하지 않는다.
```bash
source /opt/ros/jazzy/setup.bash
# 필요할 때만 source ~/tb4_sim_ws/install/setup.bash
# workspace root에서
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/local_setup.bash
ros2 pkg prefix rc_interfaces
```
팀 전체가 같은 인터페이스 기준 SHA인지 확인한다. 이전 build/install에 남은 IDL과 혼합하지 않는다.
패키지 선택 빌드 시 --packages-up-to rc_control rc_vision rc_navigation rc_bringup으로 종속성 포함.
장비 의존성 optional turtlebot4_beep은 Create3 메시지 패키지가 필요. ROS 정식 설치에서 rosdep/apt 우선.
requirements.txt는 확정 Vision deps가 아직 없음을 표시한다. 각 담당자는 사용한 버전을 문서/의존성에 반영.
venv와 rclpy 호환을 확인하고 Ubuntu 시스템 Python을 덮어쓰지 않는다.

실제 센서 토픽/TF, domain, RMW, stamped 명령 설정, OAK-D depth 및 camera_info 확인:
```bash
ros2 topic list -t
ros2 topic info /cmd_vel -v
ros2 action list -t
ros2 run tf2_ros tf2_echo map base_link
```
위 명령은 로봇 환경의 실제 namespace에 맞춰 조정한다.
실물 연결 전 별도 현장 위험성 평가, 안전 정지/물리 E-stop 및 작업자 감독 확인.
