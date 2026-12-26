# Mini_Project_A2 — TurtleBot4 RC Car 추종

ROKEY 협동4 · 통합 실행 기준 `kim_integrated_ws` · ROS 2 Jazzy / Ubuntu 24.04

팀원별 웹캠, RC Follower V3, TurtleBot4 워크스페이스를 하나로 통합한 브랜치입니다.
외부 웹캠의 지도 좌표로 1차 접근하고, OAK-D가 가까운 RC Car를 검출하면 Nav2 목표를 갱신하여 추종합니다. 기존 팀원 알고리즘과 실행 설정을 유지합니다.

> **먼저 읽기:** [통합 실행 가이드](INTEGRATION.md). 이 브랜치의 V3 실기 실행과
> 기존 `Mini_Project`의 2단계 접근용 fake/contract 시스템은 서로 다른 실행 경로입니다.
> 기존 IDL, FSM, 안전 허가 템플릿과 관련 문서는 보존하되 V3 실기에는 기동하지 않습니다.
> 팀의 전체 시나리오 성공 보고와 별개로, 새 PC의 빌드·교정·실물 안전은 재확인해야 합니다.

## 1. 실제 V3 시스템 구조

![V3 실기 시스템 아키텍처](docs/images/v3_system_architecture.svg)

| 위치 | 기능 |
|---|---|
| USER PC (GPU 권장) | USB 웹캠 YOLO / map 변환, V3 OAK-D RGB-D 추론 및 추종 판단, AMCL, Nav2, RViz |
| TurtleBot4 /robot2 | OAK-D RGB-D, LiDAR, odom, TF, 도킹 및 Create 3 구동 |
| ROS 2 | Domain 2, Fast DDS, Discovery Server ID 2/UDP 11811, 저장 지도 robot2_map_v2 |

![V3 실제 ROS 2 통신](docs/images/v3_ros_communication.svg)

실기 V3의 관제 기능은 `rc_mini_v3`의 `rc_follower` 노드가 수행합니다.
외부 USB 웹캠은 `/rc_car/global_goal` (`rc_interfaces/msg/TargetMap`)로 지도 위치를 보내고,
OAK-D 결과는 follower 내부에서 계산합니다. Follower는 TurtleBot4Navigator를 통해 Nav2 액션을 사용하며 직접 속도를 발행하지 않습니다.
원본 TurtleBot4 Nav2의 velocity_smoother/collision_monitor는 유지됩니다. 기존 `rc_control` FSM/velocity mux는 이 실행 경로에 연결되어 있지 않으므로,
독립 정지 수단·실제 속도 경로·watchdog 확인을 생략할 수 없습니다.

## 2. 시나리오

![V3 실행 흐름](docs/images/v3_mission_flow.svg)

- 도크에서 웹캠의 승인된 유효 map 좌표를 기다리고, 수신 후 undock.
- AMCL 초기 위치와 Nav2 준비를 확인하고 작업자 Enter 후 1차 접근.
- OAK-D 2 m 이내 유효 관측을 우선하여 Nav2 목표 갱신, 상실 시 웹캠으로 복귀.
- 근접 정지 및 재추종(기본 1.0 m / 1.3 m), 두 관측이 2초 동안 유효하지 않으면 마지막 관측점 부근에서 회전 탐색.
- 찾으면 다시 추종하고, 찾지 못하면 정지 대기. 정상 종료는 원본 복귀/도킹 절차를 사용.
  Ctrl+C는 비상정지가 아닙니다.

구체적인 통신, 구성, 파라미터와 알려진 한계는 [V3 실기 구조 및 인터페이스](docs/V3_RUNTIME.md) 참조.

## 3. 패키지 구조

| 경로 | 역할 |
|---|---|
| [src/rc_vision](src/rc_vision) | 외부 웹캠, SLAM map 직접 교정, TargetMap 발행 |
| [src/rc_mini_v3](src/rc_mini_v3) | 원본 V3 follower, RGB-D 처리, 목표 갱신 및 회전 탐색 |
| [src/rc_interfaces](src/rc_interfaces) | 공유 ROS 메시지/서비스/액션 (중복 제거한 원본 IDL) |
| [src/rc_navigation](src/rc_navigation) | 기본 지도 및 기존 계약 템플릿 |
| [src/dependencies](src/dependencies) | TurtleBot4 core/desktop/simulator, Create3 simulator 원본 패키지 |
| [src/rc_control](src/rc_control), [src/rc_bringup](src/rc_bringup) | 기존 fake/contract 통합 기반 (실기 V3에서는 미기동) |
| [src/turtlebot4_beep](src/turtlebot4_beep) | 선택적 부가 기능, 기본 V3 미기동 |
| [models](models) | OAK-D용 모델 (웹캠 모델 경로는 rc_vision 내부) |
| [reference](reference) | 원본 참고 코드, COLCON_IGNORE로 빌드 제외 |

환경 의존성은 실제 성공 환경을 기준으로 유지하고, 타 팀원 코드 직접 수정은 피합니다.
기능 변경은 담당 파트의 독립 검증 후 별도 PR에서 진행합니다.

## 4. 빌드 및 실행

기존 성공한 PC 환경이 있으면 그대로 재사용하세요. 새 PC 또는 별도 체크아웃은
[통합 실행 가이드](INTEGRATION.md)의 빌드 순서(팀 원본과 동일, non-symlink)를 따릅니다.
ROS/다른 overlay가 미리 source되지 않은 별도 터미널에서 같은 venv를 활성화한 후:

```bash
cd ~/ROKEY/Mini_Project_A2   # 본인의 kim_integrated_ws 체크아웃 위치
source ~/venvs/rokey_venv/bin/activate
bash scripts/integrated_preflight.sh local
```

추가 환경 점검은 ROS 파일 경로, console script Python, 실제 import, 설치 코드 및 모델/지도 일치성을 검사합니다. 기존 실행은 그대로 `scripts/mission.sh`를 사용합니다.

| 순서 | 명령 (독립 터미널, 같은 venv) |
|---|---|
| 0. 읽기 전용 | `bash scripts/mission.sh real check` / `bash scripts/integrated_preflight.sh graph` |
| 1. 위치 추정 | `bash scripts/mission.sh real localization` |
| 2. RViz | `bash scripts/mission.sh real rviz` |
| 3. 웹캠 | 승인된 환경변수 설정 후 `bash scripts/mission.sh real webcam` |
| 4. Follower | 모든 현장 안전 조건 충족 후 `bash scripts/mission.sh real follower` |
| 5. Nav2 | follower 로그 [3/4] 후 `bash scripts/mission.sh real nav2` |

3~5 실행 전 [승인 교정 및 정지/도킹 주의사항](INTEGRATION.md)을 확인합니다.
실기 단계 실행은 팀의 현장 책임자 승인, 제어권, 물리 정지 수단 및 안전 확인이 필요합니다.
별도 Gazebo 실행은 Domain 50의 `scripts/mission.sh sim ...`를 사용합니다.

## 5. 수정 전후 검증

```bash
python3 scripts/check_integrated_baseline.py
python3 scripts/check_interfaces.py
python3 -m unittest discover -s tests -v
PYTHONPATH="$PWD/src/rc_mini_v3${PYTHONPATH:+:$PYTHONPATH}" python3 -m pytest src/rc_mini_v3/test -q
```

- [실기 시험 및 인계 기록](docs/V3_TEST_RECORD.md): 성공한 환경/교정/설정/시험 결과를 재현하기 위한 양식.
- `SOURCE_MANIFEST.csv`, `VALIDATION.txt`: 최초 세 WS 통합 시점의 이력입니다. 현재의 실기 성공을 증명하지 않습니다.
- 새 진단 및 문서 개선은 원본 소스/모델/설정/실행 스크립트를 변경하지 않습니다.

## 6. 기존 2단계 접근 계약 (보존)

[기존 시나리오](docs/SCENARIO.md) · [아키텍처](docs/ARCHITECTURE.md) ·
[인터페이스](docs/INTERFACES.md) · [JSON 계약](docs/contracts.json) ·
[기존 시험 계획](docs/TEST_PLAN.md) · [기존 개발 규칙](AGENTS.md) · [Git 규약](CONTRIBUTING.md)

이 문서의 2단계 접근, ObserveLocal/ComputeApproach, MotionPermit 및 fake START/STOP은 V3 실기에 적용된 기능이 아닙니다.
실기/시뮬레이터와 기존 fake/contract 테스트는 별도 환경에서 실행하세요.
