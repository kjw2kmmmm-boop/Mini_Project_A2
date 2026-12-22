# Mini_Project_A2: TurtleBot4 RC Car Detection & Tracking

![Mission Flowchart](./docs/flowchart.png)

ROKEY 협동4 미니 프로젝트. 외부 웹캠 탐지 -> Nav2 접근 및 장애물 회피 ->
OAK-D 재탐지 -> 추종 -> 목표 거리 정지.

**AI 팀 통합 표준 v0.2 초안**: 통신 계약, ROS fail-closed 템플릿, 격리 Fake FSM 및 검사.
실제 비전/교정/Nav2 client/추종/속도 gate는 팀 기능 구현 및 검증 필요.
실물과 sim 모드 실행은 의도적으로 비활성. Fake는 속도나 실제 장비 명령을 발행하지 않는다.

## AI를 이용한 기능 통합
1. 팀원별 [기능 전달 양식](docs/HANDOFF_TEMPLATE.md)을 작성하고 소스 ref/SHA 확정.
2. [AGENTS.md](AGENTS.md), [통합 가이드](docs/INTEGRATION_GUIDE.md),
   [인터페이스](docs/INTERFACES.md), [개발 가이드](docs/DEVELOPMENT.md) 순서로 확인.
3. 합의된 기준 ref/SHA에서 integrate/<part>-<sha> 생성; 기존 알고리즘 보존 및 ROS 어댑터 적용.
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
