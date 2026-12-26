# Mini_Project_A2 — TurtleBot4 RC Car 접근·추종

ROKEY 협동4 · 통합 브랜치 `Mini_Project` · ROS 계약 v0.5 draft

외부 웹캠의 Global 좌표로 1차 접근한 뒤 OAK-D RGB-D를 우선 사용하는 Nav2 목표 갱신형 추종으로 전환합니다. 기존 2차 고정 정밀 접근/최종 VERIFY는 현재 미션에서 제외합니다. 추종은 직접 속도 명령이 아닙니다.

팀원 V3의 기능을 비전·관제·주행으로 분리했습니다. 기존 웹캠 모델/교정 승인, robot2_map_v2 및 실물 환경 프로필은 유지합니다. [V3 통합 인계 및 시험](docs/FOLLOW_INTEGRATION.md).

> 구현 범위: 웹캠 지도 어댑터, OAK-D 연속 관측 어댑터, 순수 추종 정책, ROS 격리 preview 접근 후보 계산 및 상태. 실제 Nav2 Action/Spin 실행, 안전 gate, 물리 정지/도킹 연동은 미검증·비활성입니다. real/sim launch 금지 유지.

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

## 2. 기능 시나리오
![Mission flow](docs/images/mission_flow.svg)

1. 명시적 START 및 외부 웹캠의 유효한 map 좌표 대기.
2. Nav2 1차 접근 완료 및 실제 정지 확인(현장 연동 필요).
3. OAK-D 우선, 웹캠 fallback으로 추종. 가까우면 HOLD, 멀어지면 재개.
4. 둘 다 상실하면 기존 Goal 취소/정지 확인 → 마지막 관측 위치 부근 → Spin 재탐색 → 실패 시 대기.
5. 재검출 시 추종 재개. STOP/오류는 허가 철회와 정지, 도킹은 별도 승인.

## 3. 패키지와 ROS 2 통신
![Package structure](docs/images/package_structure.svg)
![ROS communication](docs/images/ros_communication.svg)

- Webcam: `/rc_car/global_goal`; OAK-D: `/rc_car/vision/oakd_target_map` (동일 TargetMap IDL).
- 관제: START/STOP/RESET, source 선택, 상태, 목표 갱신 및 탐색 판단.
- 주행: ComputeApproach GLOBAL/FOLLOW, 목표 후보 검증, Nav2 NavigateToPose/Spin (실제 Action 연결 예정).
- NAV/STOP만 사용하며 최종 속도는 단일 안전 경로. [인터페이스](docs/INTERFACES.md) / [JSON 계약](docs/contracts.json).

## 4. 기능별 독립 개발 (필수)
![Modular development workflow](docs/images/module_workflow.svg)

**통짜 코드 대신 기능 모듈과 ROS 어댑터를 분리합니다.**

| 담당 | 작업 시작점 | 독립 검증 |
|---|---|---|
| 외부 비전 | [webcam_yolo_node.py](src/rc_vision/rc_vision/webcam_yolo_node.py), [webcam_map_contract.py](src/rc_vision/rc_vision/webcam_map_contract.py), [coordinate_transform.py](src/rc_vision/rc_vision/coordinate_transform.py) | 객체 검출, map 교정 오차, 유효/무효 관측 |
| 로봇 비전 | [oakd_tracking_node.py](src/rc_vision/rc_vision/oakd_tracking_node.py), [coordinate_transform.py](src/rc_vision/rc_vision/coordinate_transform.py) | RGB-D 연속 관측, TF, 무효/상실 |
| 자율주행 | [navigation_node.py](src/rc_navigation/rc_navigation/navigation_node.py), [approach_goal.py](src/rc_navigation/rc_navigation/approach_goal.py), config/, maps/ | GLOBAL/FOLLOW 안전 목표, 지도·AMCL·Nav2 |
| 관제 및 안전 | [follow_policy.py](src/rc_control/rc_control/follow_policy.py), [states.py](src/rc_control/rc_control/states.py), [contracts.py](src/rc_control/rc_control/contracts.py), [mission_fsm_node.py](src/rc_control/rc_control/mission_fsm_node.py), [velocity_mux_node.py](src/rc_control/rc_control/velocity_mux_node.py) | 상태 전이, 정지 확인, 단일 허가, 오류 |
| System Monitor (개발 예정) | `MissionStatus`, `TargetMap`, 작업자 Trigger 계약 | 상태·탐지 여부·오류 표시, 읽기/제어 경계 |
| 통합 | `rc_interfaces`, `rc_bringup`, docs/tests | 공통 IDL/계약, launch/remap, 재현 및 시험 증거 |

### 외부 웹캠 모델 및 설정
- [외부 웹캠 설정](src/rc_vision/config/webcam_params.yaml): 실제 USB YOLO 지도 좌표 어댑터(`rc_vision_node`)와 격리 ROS 이미지 템플릿(`webcam_template`) 설정. 직접 pixel-to-map 교정, 기준점, 장치/해상도, 승인 파일 SHA256을 지정합니다. 실물 실행·교정은 [웹캠 지도 교정 안내](docs/WEBCAM_MAP.md) 참조.
- [OAK-D 추종 설정](src/rc_vision/config/oakd_tracking.yaml): 별도 RGB/Depth/CameraInfo 및 모델 경로·정합 승인. 기존 oakd_params.yaml은 legacy smoke 전용.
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

Fake 시나리오: `normal`, `search_exhausted`, `global_nav_failure`, `follow_failure`, `stop_timeout`.
Fake의 모든 관측/이동/정지 성공은 **합성 이벤트**이며 제어 허가와 실제 움직임은 없습니다.

### Follow preview: 실제 추종 정책 및 후보 시험 (무동작)

```bash
ros2 launch rc_bringup system.launch.py mode:=follow_preview
```

합성 관측/pose/feedback으로 추종 정책과 후보점을 연결합니다. [입력 및 시험 방법](docs/FOLLOW_INTEGRATION.md).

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
