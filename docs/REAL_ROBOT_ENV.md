# TurtleBot4 실물 연결 — 팀 공통 환경 프로필

> 공식 실물 연결 프로필은 그대로 사용한다. 이 브랜치의 V3 실행 절차는 [INTEGRATION.md](../INTEGRATION.md), 실제 인터페이스는 [V3_RUNTIME.md](V3_RUNTIME.md)를 우선한다.


개인 연결 가이드의 실물 환경 설정을 통합용으로 선별했다. 이 프로필은 **연결 준비와 조회만** 지원한다.
이 프로필을 source하는 것만으로는 어떤 주행 노드도 시작되지 않는다. 실제 센서 및 Nav2 동작은 각 현장 시험에서 확인한다.

## 적용한 기준과 제외한 설정

| 항목 | 공통 프로필 | 범위 / 주의 |
|---|---|---|
| OS / ROS / Python | Ubuntu 24.04 / ROS 2 Jazzy / Python 3.12 | 기존 팀 기준 |
| RMW | rmw_fastrtps_cpp | 로봇과 일치 확인 |
| ROS_DOMAIN_ID | 2 | 개인 가이드에 명시된 장비 프로필 |
| Discovery Server | ID 2, port 11811 (UDP), `;;<robot-ip>:11811;` | 실제 주소는 PC별 /etc 설정에서 로드 |
| 하드웨어 namespace | /robot2 | 실제 topic/action/TF를 조회해 확인하는 프로필 값; 프로젝트 /rc_car/* 유지 |
| 시간 | use_sim_time=false | 각 노드의 ROS parameter/launch에 명시 |
| 기본 지도 | robot2_map_v2 | rc_navigation package share/maps, 원본 YAML/PGM/checksum |
| 배치 | USER PC: 비전·관제·Localization/Nav2/RViz; 로봇: 센서·구동 | SSH는 관리·점검용, ROS 2 DDS는 실제 통신 |
| 개인 PC / 보안 | 개인 IP, SSH 정보, venv, ~/rokey_ws, ~/turtlebot4_ws, ~/.bashrc, alias | 저장소에 하드코딩하지 않음; 개인 필요 시만 사용 |
| 주행 | rc_mini_v3 + 원본 TurtleBot4 Nav2 | 초기 pose와 자동 dock/undock은 원본 V3 순서; 현장 안전 확인 필수 |

## 1. PC별 Discovery 설정 (공통 스크립트가 설치하지 않음)

로봇과 동일 네트워크에서 이미 설치된 공식 TurtleBot4 Discovery 설정을 확인한다.
`/etc/turtlebot4_discovery/setup.bash`에 Domain 2, rmw_fastrtps_cpp,
Server ID 2, UDP 11811, 실제 로봇 주소가 설정되어 있어야 한다.
앞의 세미콜론 2개는 Server ID 2의 슬롯이므로 유지한다.
설정 파일이 없거나 다른 장비 프로필이면 담당자와 확인하여 공식 설치 절차를 적용한다.
구성 스크립트의 원격 다운로드/설치 및 로봇 SSH 접속은 자동 수행하지 않는다.
개별 IP/주소는 팀 내에서 전달하되 Git에 커밋하지 않는다.

## 2. PC에서 빌드 및 연결 프로필 활성화

ROS 2 Jazzy가 설치된 새 전용 터미널에서 실행한다. Gazebo 및 다른 프로젝트 overlay를 source하지 않는다.
필요한 TurtleBot4 PC 패키지는 사전에 설치하거나 해당하는 검증된 underlay를 먼저 source한다.
개인 비전 venv는 필요한 경우에만 활성화하고 rclpy/Python 버전 호환성을 확인한다.

```bash
# 통합 저장소 root에서
source /opt/ros/jazzy/setup.bash
source ~/venvs/rokey_venv/bin/activate
colcon build --packages-up-to rc_vision rc_navigation rc_mini_v3 turtlebot4_viz
source install/local_setup.bash
source scripts/real_robot_env.sh
```

스크립트는 현재 셸만 설정하고, 이미 설치된 Discovery 파일을 읽으며,
기본 지도 무결성 및 현재 rc_navigation package share를 확인한다.
실패 시 이 전용 셸을 폐기하고 원인을 해결한 후 다시 시작한다.
실제 ROS node/daemon/로봇 서비스를 시작하거나 종료하지 않는다.
다른 셸로 돌아가려면 해당 전용 터미널만 닫는다.
격리 좌표/시뮬 검증에는 별도 깨끗한 셸 사용: ROS_DISCOVERY_SERVER/ROS_SUPER_CLIENT를
unset하고 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 및 별도 Domain ID(예: 91)를 사용한다.

## 3. 읽기 전용 연결 진단

```bash
echo "$ROS_DOMAIN_ID"
echo "$ROS_DISCOVERY_SERVER"
echo "$ROBOT_NS"
echo "$MAP_PATH"
ping -c 3 "$ROBOT_IP"
ros2 node list
ros2 topic list -t
ros2 action list -t
timeout 15 ros2 topic hz "${ROBOT_NS}/scan"
timeout 10 ros2 topic hz "${ROBOT_NS}/odom"
ros2 topic info "${ROBOT_NS}/scan" -v
ros2 topic info "${ROBOT_NS}/odom" -v
ros2 action info "${ROBOT_NS}/navigate_to_pose"
```

가이드에 나온 scan/odom/Action 이름은 실기 확인 후보이다. 미발견 시 실제 장비 names,
offered QoS, topic type 및 TF를 조회한 후 remap을 결정한다.
ROS CLI daemon이 이전 Domain/RMW 환경을 기억하면 다른 팀원의 실행 중인 노드에 영향이 없도록
자기 PC의 해당 daemon만 재시작한다(자동 실행하지 않음). 연결 확인과 센서 확인은 이동 명령이 아니다.

- `/robot2`는 하드웨어 namespace이며 TF frame ID와 동일하다는 보장이 없다.
- 관제 좌표는 `/rc_vision/rc_car_point` PointStamped, frame_id=map, 단위 m, 시간 동기화된 양수 stamp. 출발은 `/rc_event/started` String (RELIABLE/TRANSIENT_LOCAL). TargetMap은 선택 진단 출력.
- 논리 Action /navigate_to_pose와 실제 /robot2/navigate_to_pose의 remap은 담당자와 확인한다.
- 원본 Nav2 velocity_smoother/collision_monitor 경로의 실제 토픽·타입·제어권을 조회한다. 별도 속도 경로를 우회하여 발행하지 않는다.
- SSH는 필요한 관리 작업용으로만 접근하며 관제의 이동/센서 통신은 ROS 2로 처리한다.

## 4. 기본 지도 및 Localization/Nav2 인계

```bash
echo "$MAP_ID"    # robot2_map_v2
echo "$MAP_PATH"  # installed rc_navigation/share/rc_navigation/maps/robot2_map_v2.yaml
(cd "$(dirname "$MAP_PATH")" && sha256sum -c robot2_map_v2.sha256)
```

실제 Map Server/AMCL/Nav2 launch 실행 시:
- 기본 지도는 `MAP_PATH`를 전달하고 Map Server의 `yaml_filename`이 이 YAML과 일치하는지 확인한다.
  TurtleBot4 localization launch가 별도 map 인자를 제공하는 경우 `map:="$MAP_PATH"` 형태로 명시하되,
  해당 설치 버전의 launch 인자 및 remap을 먼저 확인한다.
- `use_sim_time:=false`를 각 실제 launch/node에 전달한다. USE_SIM_TIME 셸 변수만으로 ROS 파라미터가 변경되지 않는다.
- Map Server/AMCL 또는 SLAM이 생성하는 map→odom TF는 한 곳에서만 발행한다.
- AMCL 초기 위치는 RViz에서 실제 위치/방향을 확인하여 입력한다. 지도의 origin은 로봇 초기 pose가 아니다.
- RViz의 map/scan overlay, map→odom→base_link TF, lifecycle 및 NavigateToPose 서버를 확인한다.
  이미 팀원이 실행 중인 localization/Nav2를 중복 기동하지 않는다.
- 외부 웹캠의 map_id 및 기준점은 이 동일한 원본 지도와 정합한다. 위치 유효 SHA 승인 및 독립 검증은 별도 수행한다.

실제 Nav2 및 목표 전송은 V3 실행 과정에서 진행되며 프로필 자체는 이를 수행하지 않는다.
모션은 단일 안전 경로, 실제 정지 확인, 로봇 측 watchdog, 물리 E-stop 및 현장 책임자 승인 후 별도 통합한다.
