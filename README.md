# Mini_Project_A2 — TurtleBot4 RC Car 추종

ROKEY 협동4 · 통합 실행 기준 `kim_integrated_ws` · ROS 2 Jazzy / Ubuntu 24.04

팀원별 웹캠, RC Follower V3, TurtleBot4 워크스페이스를 하나로 통합한 브랜치입니다.
외부 웹캠의 지도 좌표로 1차 접근하고, OAK-D가 가까운 RC Car를 검출하면 Nav2 목표를 갱신하여 추종합니다. ryu 추종/장애물 회피 개선을 통합하되 기존 자동 실행 및 준비 상태 검증을 유지합니다. [ryu 통합 변경/재시험](docs/RYU_INTEGRATION.md).

> **먼저 읽기:** [통합 실행 가이드](INTEGRATION.md). 실기 V3 전용 통합 구조입니다.
> 이전 팀의 실제 구동 경로를 유지하며, 새로운 PC의 빌드·교정 및 실물 안전은 재확인해야 합니다.

## 1. 실제 V3 시스템 구조

![V3 실기 시스템 아키텍처](docs/images/V3_System_Architecture.png)

| 위치 | 기능 |
|---|---|
| USER PC (GPU 권장) | V3 OAK-D RGB-D 추론 및 추종 판단, AMCL, Nav2, RViz; local 선택 시 USB 웹캠도 실행 |
| 팀원 PC (external 선택) | USB 웹캠 YOLO / map 변환, PointStamped 및 ROI 출발 이벤트 전송 |
| TurtleBot4 /robot2 | OAK-D RGB-D, LiDAR, odom, TF, 도킹 및 Create 3 구동 |
| ROS 2 | Domain 2, Fast DDS, Discovery Server ID 2/UDP 11811, 저장 지도 robot2_map_v2 |

![V3 실제 ROS 2 통신](docs/images/V3_ROS_Communication.png)

> 위 기존 구조도는 이전 통합 버전의 기록이며, 현재 출발/좌표 토픽은 아래 본문과 [인터페이스](docs/INTERFACES.md)가 우선합니다.

실기 V3의 관제 기능은 `rc_mini_v3`의 `rc_follower` 노드가 수행합니다.
외부 USB 웹캠은 `/rc_vision/rc_car_point` (`geometry_msgs/msg/PointStamped`)로 지도 위치를 보내고, 팀 ROI 노드는 `/rc_event/started` (String)로 출발 신호를 보냅니다.
OAK-D 결과는 follower 내부에서 계산합니다. Follower는 TurtleBot4Navigator를 통해 Nav2 액션을 사용하며 직접 속도를 발행하지 않습니다.
원본 TurtleBot4 Nav2의 velocity_smoother/collision_monitor는 유지됩니다. 독립적인 프로젝트 안전 게이트를 추가한 구조는 아니므로,
독립 정지 수단·실제 속도 경로·watchdog 확인을 생략할 수 없습니다.

## 2. 시나리오

![V3 실행 흐름](docs/images/V3_Unified_Flow.png)

- 도크에서 신선한 유효 map 좌표와 ROI 출발 신호를 모두 기다리고, 준비 조건 충족 후 undock.
- AMCL 초기 위치와 Nav2 준비를 확인하면 Enter 없이 1차 접근 후보 검증 및 이동.
- OAK-D 2 m 이내 유효 관측을 우선하여 Nav2 목표 갱신, 상실 시 웹캠으로 복귀.
- 근접 정지 및 재추종(기본 0.9 m / 0.9 m), 두 관측이 1.2초 동안 유효하지 않으면 마지막 관측점 부근에서 회전 탐색.
- 찾으면 다시 추종하고, 찾지 못하면 정지 대기. 정상 종료는 원본 복귀/도킹 절차를 사용.
  Ctrl+C는 비상정지가 아닙니다.

구체적인 통신, 구성, 파라미터와 알려진 한계는 [V3 실기 구조 및 인터페이스](docs/V3_RUNTIME.md) 참조.

## 3. 패키지 구조

| 경로 | 역할 |
|---|---|
| [src/rc_bringup](src/rc_bringup) | V3 실기 ROS 2 Launch 통합 실행 |
| [src/rc_vision](src/rc_vision) | 외부 웹캠, SLAM map 직접 교정, PointStamped 발행 (TargetMap 진단 유지) |
| [src/rc_mini_v3](src/rc_mini_v3) | 원본 V3 follower, RGB-D 처리, 목표 갱신 및 회전 탐색 |
| [src/rc_interfaces](src/rc_interfaces) | 공유 ROS 메시지/서비스/액션 (중복 제거한 원본 IDL) |
| [src/rc_navigation](src/rc_navigation) | 기본 지도 설치 및 공급 |
| [src/dependencies](src/dependencies) | TurtleBot4 core/desktop/simulator, Create3 simulator 원본 패키지 |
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

추가 환경 점검은 ROS 파일 경로, console script Python, 실제 import, 설치 코드 및 모델/지도 일치성을 검사합니다.

### 방법 A — ROS 2 Launch 간편 실행

새 터미널에서 같은 venv를 활성화하고 실행한다.

```bash
bash scripts/run_real_scenario.sh authorize_motion:=true
```

공식 실기 환경을 로드한 후 `ros2 launch rc_bringup system.launch.py authorize_motion:=true`를 실행한다.
이미 환경/교정을 설정한 셸에서는 Launch 명령을 직접 실행할 수 있다.
`rviz:=false` 옵션으로 별도 RViz를 사용할 수 있다. tmux/zenity 설치 불필요. 승인된 교정 환경변수 및 현장 확인이 선행되어야 한다.

자동 Launch는 dummy_costmap도 실행합니다. ROI 이벤트는 실기에서 필수입니다. 팀 ROI 발행자를 먼저 실행하며, 통합 웹캠 어댑터는 ROI 이벤트를 자체 생성하지 않습니다.
기존 순서를 유지하며 도크·유효 웹캠 좌표, undock 결과, Nav2·AMCL·TF·센서·속도 경로 준비 상태를 자동 확인한다.
정상 복귀·도킹은 `/robot2/rc_follower/finish` 서비스로 요청한다. Launch Ctrl+C는 비상정지가 아니다.
[간편 실행, 자동 실패 조건 진단 및 종료 방법](docs/QUICK_RUN.md).

### 웹캠 실행 위치 선택

- `webcam_source:=local` (기본): 위 기존 방식과 동일.
- `webcam_source:=external`: 팀원 PC에서 기존 WS의 웹캠 토픽 발행 또는 선택적으로 `bash scripts/run_webcam.sh` 실행 후 관제 PC에서 `bash scripts/run_real_scenario.sh webcam_source:=external authorize_motion:=true`.
- 최신 팀 NPY → 승인 JSON 교정 변환, 팀원 PC 최소 빌드, 외부 토픽 검증: [웹캠 분산 실행](docs/DISTRIBUTED_WEBCAM.md).

### 방법 B — 기존 터미널별 실행

터미널별 실행도 팀의 PointStamped + ROI 출발 이벤트 방식으로 통일했습니다. 외부 웹캠에서는 관제 PC의 웹캠 실행을 생략합니다.

| 순서 | 명령 (독립 터미널, 같은 venv) |
|---|---|
| 0. 읽기 전용 | `bash scripts/mission.sh real check` / `bash scripts/integrated_preflight.sh graph` |
| 1. 위치 추정 | `bash scripts/mission.sh real localization` |
| 2. RViz | `bash scripts/mission.sh real rviz` |
| 3. 웹캠 | 승인된 환경변수 설정 후 `bash scripts/mission.sh real webcam` |
| 3-1. 더미 | `bash scripts/mission.sh real dummy` |
| 4. Follower | 모든 현장 안전 조건 충족 후 `bash scripts/mission.sh real follower` |
| 5. Nav2 | follower 로그 [3/4] 후 `bash scripts/mission.sh real nav2` (YES 확인 후 자동 준비 검사; follower Enter 없음) |

팀원 ROI 노드의 출발 이벤트는 새 시험에서 발생하도록 관리합니다. 이전 latched start는 String에서 구별하지 못합니다.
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
- 모델, 지도, 기존 실행 흐름은 보존하고 ryu 추종 및 Nav2 설정을 반영합니다. Launch 모드 자동 준비 상태 확인 및 종료 경로를 추가했습니다. [정리 범위/검증](docs/V3_CLEANUP.md).
