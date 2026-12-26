# 개발 환경 / 재현 규약

> **레거시 2단계 접근용 계약 문서 (보존).** kim_integrated_ws의 실제 V3 실행에는 [통합 실행 가이드](../INTEGRATION.md)와 [V3 실기 구조](V3_RUNTIME.md)를 우선한다.


| 항목 | 기준 |
|---|---|
| OS, ROS, Python | Ubuntu 24.04, ROS 2 Jazzy, Python 3.12 |
| 시뮬레이션 | Gazebo Harmonic (별도 설치; 현재 real/sim Launch 비활성) |
| PC ↔ TurtleBot4 DDS | 실물 프로필: Domain 2 / Fast DDS / Discovery Server ID 2, UDP 11811 / /robot2 (장비 확인 필요) |
| 기본 지도 | robot2_map_v2 (rc_navigation/maps, 원본 YAML/PGM); 실물 프로필 MAP_PATH |
| fake/contract | ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, 별도 DOMAIN ID 권장 |
| 모델 및 보정 | 파일 경로/버전/checksum을 HANDOFF에 적는다. 기존 외부 웹캠 가중치만 보존하고 추가 가중치·raw 영상·키는 승인 전 커밋 금지 |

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
팀 전체가 같은 인터페이스 기준 SHA인지 확인한다. 이전 build/install에 남은 IDL/vision_params.yaml과 혼합하지 않는다. 새 작업공간에서 재빌드한다.
비전 설정은 `rc_vision/config/webcam_params.yaml` 및 `oakd_params.yaml`으로 분리했다. package share 상대경로인 `model_weights`는 실제 담당자 코드가 `get_package_share_directory('rc_vision')` 기준으로 해석해야 한다. 초기 CPU 설정은 휴대성 기준이며 GPU 전환은 실제 시험 후 설정한다.
패키지 선택 빌드 시 --packages-up-to rc_control rc_vision rc_navigation rc_bringup으로 종속성 포함.
장비 의존성 optional turtlebot4_beep은 Create3 메시지 패키지가 필요. ROS 정식 설치에서 rosdep/apt 우선.
requirements.txt는 선택적 Vision deps를 안내한다. USB YOLO는 OpenCV GUI, NumPy, PyTorch, Ultralytics가 필요하며 실제 버전 호환성은 팀에서 검증한다. [웹캠 지도 교정](WEBCAM_MAP.md).
venv와 rclpy 호환을 확인하고 Ubuntu 시스템 Python을 덮어쓰지 않는다.

## 실행 위치와 사전 확인
USER PC: YOLO·좌표 변환·관제·SLAM Toolbox(지도 생성 시) 또는 Map Server/AMCL(운용 시)·Nav2·RViz.
TurtleBot4: 기존 Raspberry Pi 센서/로봇 bringup, OAK-D RGB/Depth/CameraInfo, LiDAR, odometry/TF, Create3 구동.
실물 연결은 [팀 공통 환경 프로필](REAL_ROBOT_ENV.md)에 따라 별도 터미널에서 설정한다. 실제 주소와 하드웨어 토픽/TF는 현장 확인이 필요하다. 개인 /etc 설정·가상환경·alias는 커밋하지 않는다.
PC에서 원격 scan/odom/TF/카메라 데이터 수신 및 timestamp 정합을 확인한다.
map→odom TF 작성자를 중복 실행하지 않으며, 최신 로봇 Jazzy와 PC 배포판 일치 확인.
기본 지도 파일과 MAP_PATH는 제공한다. 실제 Map Server/AMCL/Nav2 launch 및 안전 기능은 담당자 구현/검증 전까지 비활성.
RGB-D 대역폭과 CPU/RAM, 카메라 모델 처리 시간을 측정해 필요한 영상만 처리/전송한다.

실제 센서 토픽/TF, domain, RMW, stamped 명령 설정, OAK-D depth 및 camera_info 확인:
```bash
ros2 topic list -t
ros2 topic info /cmd_vel -v
# 실제로 확인한 센서 토픽의 주기/대역폭: ros2 topic hz <topic>, ros2 topic bw <topic>
ros2 action list -t
ros2 run tf2_ros tf2_echo map base_link
```
위 명령은 로봇 환경의 실제 namespace에 맞춰 조정한다.
실물 연결 전 별도 현장 위험성 평가, 안전 정지/물리 E-stop 및 작업자 감독 확인.

공식 참고: [TurtleBot4 software overview](https://turtlebot.github.io/turtlebot4-user-manual/software/overview.html), [Navigation](https://turtlebot.github.io/turtlebot4-user-manual/tutorials/navigation.html).
