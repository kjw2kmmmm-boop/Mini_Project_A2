# Mini_Project_A2: TurtleBot4 RC Car Detection & Tracking

ROKEY 협동4 미니 프로젝트. 외부 웹캠 탐지 -> Nav2 접근 및 장애물 회피 ->
OAK-D 재탐지 -> 추종 -> 목표 거리 정지.

**AI 팀 통합 표준 v0.2 초안**: 통신 계약, ROS fail-closed 템플릿, 격리 Fake FSM 및 검사.
실제 비전/교정/Nav2 client/추종/속도 gate는 팀 기능 구현 및 검증 필요.
실물과 sim 모드 실행은 의도적으로 비활성. Fake는 속도나 실제 장비 명령을 발행하지 않는다.

## 1. 프로젝트 시나리오
![Mission flowchart](./docs/flowchart.png)

외부 카메라로 RC Car의 map 좌표를 관측하고 안전한 접근 목표까지 이동한 뒤, OAK-D 관측으로 전환하여 추종한다. 목표 거리에 도달하거나 관측/통신에 문제가 발생하면 정지한다.

## 2. 패키지 및 ROS 2 통신 구조

### 패키지 구성
![Package structure](./docs/images/package_structure.svg)

첨부 구조도는 **기능 책임 및 공통 인터페이스 계층**을 나타낸다. 화살표는 실제 Topic의 발행·구독 방향을 의미하지 않는다. `rc_interfaces`는 Message뿐 아니라 Service 및 Action 타입도 정의한다.

### ROS 2 통신 구조도 (목표 계약)
![ROS 2 communication architecture](./docs/images/ros_communication.svg)

- Topic: 비전 관측, 관제 상태/허가, Nav2 및 추종 속도 후보.
- Service: 접근 자세 계산과 작업자 start/stop/reset 요청.
- Action: 관제의 Nav2 이동 요청과 추종 요청. 관제가 Goal/Cancel/Result 수명주기를 관리한다.
- 비전은 관측만 제공한다. 실제 로봇 속도는 제어권 검증과 최종 안전감시를 거치는 **단일 출력 경로**만 허용한다.
- 그림은 [인터페이스 v0.2 초안](docs/INTERFACES.md) 기준의 설계 목표다. 현재 템플릿은 `/rc_car/fake/*`에 격리되어 있고 실제 velocity gate, Action client, real/sim 통합은 미구현이다.

## 3. 기능별 단위 모듈 개발 (필수)

![Modular development workflow](./docs/images/module_workflow.svg)

**통짜 프로그램으로 작성하지 않는다.** 기존에 구현·검증한 알고리즘을 최대한 보존하여 담당 패키지 내부의 순수 함수/클래스와 ROS 노드 어댑터로 분리한다. 다른 파트의 구현을 직접 import하거나 각 파트가 독립적으로 `/cmd_vel`을 발행하지 않는다. 공통 계약으로 연결하고 최종 실행 조합은 통합 담당자가 `rc_bringup`에서 관리한다.

| 담당 기능 | 현재 작업 시작점 | 독립 검증 기준 |
|---|---|---|
| 외부 웹캠 비전 | [webcam_node.py](src/rc_vision/rc_vision/webcam_node.py), [detector.py](src/rc_vision/rc_vision/detector.py), [coordinate_transform.py](src/rc_vision/rc_vision/coordinate_transform.py) | 영상 검출 → pixel-to-map 교정 → TargetMap |
| 자체 OAK-D 비전 | [oakd_node.py](src/rc_vision/rc_vision/oakd_node.py), [coordinate_transform.py](src/rc_vision/rc_vision/coordinate_transform.py) | RGB/Depth/TF → 방향·거리 → TargetRelative |
| 자율주행 | [navigation_node.py](src/rc_navigation/rc_navigation/navigation_node.py), [approach_goal.py](src/rc_navigation/rc_navigation/approach_goal.py), `config/`, `maps/` | 안전한 접근 자세, 실패 반환, Nav2 장애물 회피 |
| RC Car 추종 | [follower_node.py](src/rc_navigation/rc_navigation/follower_node.py) | 방향·거리 제어, 상실/취소/정지, 전용 속도 후보 |
| 통합/관제 | [states.py](src/rc_control/rc_control/states.py), [contracts.py](src/rc_control/rc_control/contracts.py), [mission_fsm_node.py](src/rc_control/rc_control/mission_fsm_node.py), [velocity_mux_node.py](src/rc_control/rc_control/velocity_mux_node.py), `rc_interfaces`, `rc_bringup` | FSM, 제어권, 단일 출력, 안전한 전환/정지 |

> 외부 비전과 자체 비전은 현재 같은 `rc_vision` 패키지, 자율주행과 추종은 같은 `rc_navigation` 패키지를 사용한다. 별도 실행 노드와 파일 단위로 책임 범위를 분리한다. 공유 helper 변경 시 상대 담당자와 협의한다. 아직 연결되지 않은 알고리즘은 구현 대상이지 완료 기능이 아니다.

**팀원별 작업 순서**

1. 자신의 기능만 별도 브랜치에서 개발하고 기존 알고리즘의 입력/출력, 의존성, 설정을 기록한다.
2. 모델 추론·좌표 변환·경로/제어 계산 등 핵심 함수를 ROS와 분리하여 샘플 입력과 오류/경계값으로 단독 테스트한다.
3. 담당 ROS 노드가 공통 Topic/Service/Action 타입으로 변환하도록 어댑터를 적용한다. 동일 기능의 기존 노드와 신규 노드를 동시에 연결하지 않는다.
4. 실제 센서나 다른 기능 없이 mock 입력/응답 및 LOCALHOST 격리 namespace에서 노드 입출력을 점검한다.
5. 계약 검사, 단위 테스트, ROS 통신 시험을 수행하고 각 테스트의 PASS/FAIL/SKIP을 남긴다. 실물 안전 시험과 구분한다.
6. [기능 전달 양식](docs/HANDOFF_TEMPLATE.md)과 함께 해당 기능만 PR로 제출한다. 공통 규약과 보호 경로 변경은 별도 승인 필요.

현재 개별 노드의 실행 명령 및 세부 구현 범위는 [담당자별 개발 가이드](docs/DEVELOPMENT.md)를 확인한다.

## AI를 이용한 기능 통합
1. 팀원별 [기능 전달 양식](docs/HANDOFF_TEMPLATE.md)을 작성하고 소스 ref/SHA 확정.
2. [AGENTS.md](AGENTS.md), [통합 가이드](docs/INTEGRATION_GUIDE.md),
   [인터페이스](docs/INTERFACES.md), [개발 가이드](docs/DEVELOPMENT.md) 순서로 확인.
3. 합의된 기준 ref/SHA에서 `integrate/<part>-<sha>` 생성; 기존 알고리즘 보존 및 ROS 어댑터 적용.
4. 정적 검사/단독 테스트/실제 ROS 통신 시험 후 변경·미검증 자료를 PR로 검토한다.
5. 통합 담당자가 승인하기 전 공통 계약 변경 및 main 병합 금지.

## Repository Structure
```text
Mini_Project_A2/                 # ROS 2 workspace root
├── AGENTS.md                    # AI 작업 규칙
├── README.md
├── CONTRIBUTING.md
├── docs/                        # 계약, 시나리오, 개발/통합/인계
├── .github/                     # PR 및 CI
├── scripts/                     # 정적/환경 검사
├── tests/                       # offline, ROS smoke
└── src/
    ├── rc_interfaces/           # msg/srv/action
    ├── rc_control/              # FSM, gate scaffold
    ├── rc_vision/               # webcam and OAK-D
    ├── rc_navigation/           # approach planner and following
    ├── rc_bringup/               # launch and config
    └── turtlebot4_beep/          # optional existing audio
```

## Quick Start (Ubuntu 24.04 / ROS 2 Jazzy)
```bash
source /opt/ros/jazzy/setup.bash
# Optional installed simulator underlay:
# source ~/tb4_sim_ws/install/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/local_setup.bash
```
Optional beep requires existing Create3/TurtleBot4 deps; core-only build:
```bash
colcon build --symlink-install --packages-up-to rc_control rc_vision rc_navigation rc_bringup
source install/local_setup.bash
```

## Isolated fake run (no motion)
Terminal A:
```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch rc_bringup system.launch.py mode:=fake scenario:=normal
```
Terminal B (same environment and sourced workspace):
```bash
ros2 service call /rc_car/fake/start std_srvs/srv/Trigger '{}'
ros2 topic echo /rc_car/fake/status
```
Use another terminal to STOP/reset:
```bash
ros2 service call /rc_car/fake/stop std_srvs/srv/Trigger '{}'
ros2 service call /rc_car/fake/reset std_srvs/srv/Trigger '{}'
```
Scenarios: normal, target_loss, nav_failure, persistent_loss.
Fake publishes motion_allowed=false, control_mode=STOP and requested_mode for diagnosis only.
mode:=sim and mode:=real intentionally fail until approved and implemented.

## 검증
```bash
python3 scripts/check_interfaces.py
python3 -m unittest discover -s tests -v
python3 -m compileall -q src
# In sourced ROS Jazzy only:
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 tests/ros_contract_smoke.py
```
Fake and ROS smoke never drive hardware. Real functionality and safety testing require separate evidence.
Template executable guides are in DEVELOPMENT.md; they remain isolated and invalid/reject by default.

## Documents
- [AI Rules](AGENTS.md)
- [Scenario](docs/SCENARIO.md)
- [Architecture](docs/ARCHITECTURE.md)
- [Interfaces](docs/INTERFACES.md) / [Machine-readable contract](docs/contracts.json)
- [Development](docs/DEVELOPMENT.md)
- [Integration Guide](docs/INTEGRATION_GUIDE.md)
- [Handoff Template](docs/HANDOFF_TEMPLATE.md)
- [Environment](docs/ENVIRONMENT.md)
- [Test plan](docs/TEST_PLAN.md)
- [Contribution rules](CONTRIBUTING.md)
- [Contract change history](docs/CHANGELOG.md)
