# Mini_Project_A2 — TurtleBot4 RC Car 2단계 접근

ROKEY 협동4 미니 프로젝트 · 통합 기준 브랜치 `Mini_Project` · 통합 기준 v0.4 · ROS 계약 v0.3 유지

외부 웹카메라로 RC Car의 전역 위치를 인식하고 1차 자율주행으로 접근합니다.
로봇이 정지하면 OAK-D RGB-D로 재인식하여 보정된 2차 접근 자세를 계산하고,
Nav2를 재사용해 정밀 접근한 뒤 최종 거리와 방향을 확인합니다.
**현재 외부 웹캠:** 팀원이 개발한 YOLO와 4점 Homography를 사용해 픽셀에서 SLAM 지도(`map`) XY로 직접 변환합니다. 지도/교정 파일·독립 검증 승인 전에는 탐지 알림만 유효합니다. [웹캠 지도 교정 및 실행 안내](docs/WEBCAM_MAP.md)

Phase 1은 정지 RC Car의 2단계 접근입니다. Phase 2의 이동 객체 Tracking & Approach는 Phase 1 통합 이후 별도 계약 검토를 거쳐 추가합니다.

> **목적:** 완성된 로봇 제어 코드가 아니라 팀원별 단위 기능을 기존 알고리즘 그대로 연결하기 위한 공통 통합 기준입니다.
> 현재 제공 범위는 IDL/통신 계약, 순수 FSM·기하/검증 함수, 격리된 fake 시나리오, fail-closed ROS 어댑터 및 설정 양식입니다.
> 외부 웹캠의 실제 추론·지도 교정 코드와 모델은 포함하지만 장비 정확도 검증은 남아 있습니다. Costmap 검증·
> Nav2 Action client·속도 안전 경로는 팀 구현 및 검증 대상입니다.
> real/sim 실행은 아직 비활성화되며 fake/contract 모드는 로봇 속도를 발행하지 않습니다.

## 1. 시스템 아키텍처
![PC-centered system architecture](docs/images/system_architecture.svg)

| 실행 위치 | 역할 |
|---|---|
| USER PC | 외부 웹캠 / OAK-D 비전 추론, 관제, 지도 생성, AMCL, Nav2, 접근 자세 계산, 안전 명령 경로, RViz |
| TurtleBot4 Raspberry Pi | OAK-D·LiDAR·Odometry·TF 제공, ROS 2 통신, Create 3 명령 전달 |
| OAK-D Pro | RGB 및 Depth 원천 센서. 초기 YOLO 추론은 PC; 카메라 내부 가속은 추후 검토 |
| Create 3 | 실제 구동 및 자체 안전 기능 |

ROS 2 Jazzy / Wi-Fi / DDS. 로봇 namespace, 토픽 이름, 영상 전송 방식 및
속도 메시지 타입은 실물 환경에서 조사하고 명시적으로 설정합니다.
지도 생성 단계에는 SLAM Toolbox를, 운용 단계에는 저장된 지도 + AMCL + Nav2를 사용합니다.
실물 연결 프로필은 Domain 2 / Fast DDS / Discovery Server ID 2(UDP 11811) / /robot2이며 기본 지도는 [robot2_map_v2](src/rc_navigation/maps/README.md)입니다. 실제 주소는 PC별 설정을 사용합니다. [실물 연결 가이드](docs/REAL_ROBOT_ENV.md).

## 2. Phase 1 기능 시나리오
![Two-stage mission flow](docs/images/mission_flow.svg)

0. 준비 단계: 센서·지도·TF·도킹 상태 확인 및 Detection Alert 표시. 명시적 START 승인 후 이동 가능한 미션을 시작합니다(현장 연동 예정).
1. 외부 웹카메라 인식 및 pixel-to-map 교정 → 목표 객체 좌표 검증.
2. 안전한 1차 접근 자세 계산 → Nav2 Action → 이동 결과 확인 및 실제 정지.
3. 정지 후 OAK-D 재인식 요청 → RGB-D/TF로 상대 위치 측정 및 지도 좌표 변환.
4. 안전한 2차 접근 자세 계산 → Nav2 Action → 이동 결과 확인 및 실제 정지.
5. 새 OAK-D 관측으로 거리·방향 검증 → DONE 또는 실패 정지.

이미 승인된 최종 허용 범위 안이면 2차 이동만 생략하고 새 관측으로 최종 검증합니다.
객체 상실·TF/교정 실패·경로 없음·이동 실패·통신/안전 이상은 정지 및 오류 보고합니다.
Phase 1에서는 작업 중 이동 목표를 계속 갱신하거나 실시간 추종하지 않습니다. Detection Alert, System Monitor, Dock/Undock의 연동 범위와 Phase 2 계획은 [개발 단계 및 요구사항](docs/ROADMAP.md)을 참조합니다.

## 3. 패키지와 ROS 2 통신
![Package structure](docs/images/package_structure.svg)

![ROS 2 communication design](docs/images/ros_communication.svg)

- Topic: 전역 관측 `/rc_car/global_goal`, 관제 상태/허가, Nav2 속도 후보.
- Service: `/rc_car/vision/observe_local` (정지 후 ACQUIRE/VERIFY),
  `/rc_car/navigation/compute_approach` (GLOBAL/PRECISE), 작업자 start/stop/reset.
- Action: 표준 `/navigate_to_pose`를 **순차적으로 최대 두 번** 이용.
- 관제만 Action Goal/Cancel/Result를 관리. 비전은 속도를 발행하지 않습니다.
- 실제 속도는 단일 안전 출력 경로만 사용하며, 독립적인 로봇 측 timeout/안전 상태 검증 전 활성화하지 않습니다.
- 상세 타입, frame, stamp, QoS, 오류 및 상태: [인터페이스](docs/INTERFACES.md) / [JSON 계약](docs/contracts.json).

## 4. 기능별 독립 개발 (필수)
![Modular development workflow](docs/images/module_workflow.svg)

**통짜 코드 대신 기능 모듈과 ROS 어댑터를 분리합니다.**

| 담당 | 작업 시작점 | 독립 검증 |
|---|---|---|
| 외부 비전 | [webcam_yolo_node.py](src/rc_vision/rc_vision/webcam_yolo_node.py), [webcam_map_contract.py](src/rc_vision/rc_vision/webcam_map_contract.py), [coordinate_transform.py](src/rc_vision/rc_vision/coordinate_transform.py) | 객체 검출, map 교정 오차, 유효/무효 관측 |
| 로봇 비전 | [oakd_node.py](src/rc_vision/rc_vision/oakd_node.py), [coordinate_transform.py](src/rc_vision/rc_vision/coordinate_transform.py) | RGB-D 정합, TF, 1회 재인식·최종 검증 |
| 자율주행 | [navigation_node.py](src/rc_navigation/rc_navigation/navigation_node.py), [approach_goal.py](src/rc_navigation/rc_navigation/approach_goal.py), config/, maps/ | GLOBAL/PRECISE 안전 목표, 지도·AMCL·Nav2 |
| 관제 및 안전 | [states.py](src/rc_control/rc_control/states.py), [contracts.py](src/rc_control/rc_control/contracts.py), [mission_fsm_node.py](src/rc_control/rc_control/mission_fsm_node.py), [velocity_mux_node.py](src/rc_control/rc_control/velocity_mux_node.py) | 상태 전이, 정지 확인, 단일 허가, 오류 |
| System Monitor (개발 예정) | `MissionStatus`, `TargetMap`, 작업자 Trigger 계약 | 상태·탐지 여부·오류 표시, 읽기/제어 경계 |
| 통합 | `rc_interfaces`, `rc_bringup`, docs/tests | 공통 IDL/계약, launch/remap, 재현 및 시험 증거 |

### 외부 웹캠 모델 및 설정
- [외부 웹캠 설정](src/rc_vision/config/webcam_params.yaml): 실제 USB YOLO 지도 좌표 어댑터(`rc_vision_node`)와 격리 ROS 이미지 템플릿(`webcam_template`) 설정. 직접 pixel-to-map 교정, 기준점, 장치/해상도, 승인 파일 SHA256을 지정합니다. 실물 실행·교정은 [웹캠 지도 교정 안내](docs/WEBCAM_MAP.md) 참조.
- [OAK-D 설정](src/rc_vision/config/oakd_params.yaml): 별도 RGB/Depth/CameraInfo 및 미확정 모델 설정.
- [가중치 관리](src/rc_vision/weights/README.md): 기존 외부 웹캠 모델 `weights/webcam/yolo8n_best.pt`만 설치. OAK-D에서 자동 재사용하지 않습니다. 팀원 검출 노드는 별도로 실행하며, 새 교정 JSON 및 실제 지도 정합·독립 오차 검증은 현장 인계 대상입니다.

각 담당자는 핵심 알고리즘을 순수 함수/클래스로 두고 ROS 노드에서 입출력 변환만 수행합니다.
모델/교정/지도/설정은 별도로 관리하고 타 파트 구현을 직접 import하지 않습니다.
공통 계약 변경은 담당자 검토 PR로 진행하며, 기능별로 단위 시험 → 격리 ROS 시험 → 통합 시험을 진행합니다.

## 5. 실행 및 검증 (ROS 2 Jazzy)
```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to rc_control rc_vision rc_navigation rc_bringup
source install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

이전 v0.2 IDL 사용 환경 또는 폐기된 웹캠/비전 설정·행렬 설치본이 있는 환경은 기존 build/install/log를 혼합하지 말고 새 작업공간에서 재빌드합니다.
경고음 패키지 `turtlebot4_beep`는 별도 선택 기능이며 core 모드에서는 실행하지 않습니다.

### 실물 연결 준비 (조회·설정 전용)

새 전용 터미널에서 Jazzy와 이 작업공간을 빌드/source한 뒤:

```bash
source scripts/real_robot_env.sh
echo "$MAP_PATH"
ros2 topic list -t
```

[실물 연결 가이드](docs/REAL_ROBOT_ENV.md)를 확인하세요. 실제 Nav2/관제 기동 및 운동은 활성화하지 않습니다.
Fake/contract는 Discovery Server 설정이 없는 별도 LOCALHOST 환경에서 실행합니다.

### Fake: 상태 전이만 시연
```bash
ros2 launch rc_bringup system.launch.py mode:=fake scenario:=normal
```
다른 터미널(동일 환경/overlay):
```bash
ros2 service call /rc_car/fake/start std_srvs/srv/Trigger '{}'
ros2 topic echo /rc_car/fake/status
ros2 service call /rc_car/fake/stop std_srvs/srv/Trigger '{}'
ros2 service call /rc_car/fake/reset std_srvs/srv/Trigger '{}'
```

Fake 시나리오: `normal`, `already_in_range`, `local_failure`, `global_nav_failure`,
`precise_nav_failure`, `verification_failure`, `local_timeout`, `stop_timeout`.
Fake의 모든 관측/이동/정지 성공은 **합성 이벤트**이며 제어 허가와 실제 움직임은 없습니다.

### Contract: 독립 fail-closed 어댑터
```bash
ros2 launch rc_bringup system.launch.py mode:=contract
```
webcam, OAK-D, 접근점 템플릿만 격리 실행합니다. 두 카메라별 YAML은 설치된 package share에서 읽으며 이미지 입력은 fake 테스트 토픽,
로컬 인식 및 접근점 서비스는 실패 응답만 반환합니다. Fake FSM과 별도의 시험입니다.

### 정적·단위·ROS 통신 시험
```bash
python3 scripts/check_interfaces.py
python3 -m unittest discover -s tests -v
python3 -m compileall -q src tests
# ROS Jazzy 전용:
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 tests/ros_contract_smoke.py
```
실물/시뮬레이션은 별도 통합·안전 검증 이후 활성화합니다.

## 6. 문서
- [시나리오](docs/SCENARIO.md) · [아키텍처](docs/ARCHITECTURE.md) · [인터페이스](docs/INTERFACES.md)
- [개발 가이드](docs/DEVELOPMENT.md) · [환경](docs/ENVIRONMENT.md) · [검증 계획](docs/TEST_PLAN.md)
- [AI 작업 규칙](AGENTS.md) · [팀 규약](CONTRIBUTING.md) · [통합 가이드](docs/INTEGRATION_GUIDE.md) · [인계 양식](docs/HANDOFF_TEMPLATE.md)
- [개발 단계 및 강의 요구사항 매핑](docs/ROADMAP.md) · [변경 이력](docs/CHANGELOG.md)

- [마이그레이션 매핑 및 검증 기록](docs/MIGRATION_V03.md)
