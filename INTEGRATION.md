# 통합 실행 가이드 (ROS 2 Jazzy)

이 브랜치의 실제 V3 실행 절차이다. [README](README.md) 및 [V3 실기 구조](docs/V3_RUNTIME.md)를 함께 참조한다. 실기 V3에 필요한 패키지와 기존 Gazebo 의존성만 활성 빌드 대상으로 유지한다. 기존 모델, 지도 및 준비 절차를 유지하고 ryu의 추종 알고리즘과 Nav2 설정을 반영했다. [통합 상세](docs/RYU_INTEGRATION.md). Launch 전용 자동 준비 상태 및 종료 분기를 추가했다. 실기 성공 당시 실행 명령 및 승인 캘리브레이션은 제공되지 않아 동일한 실기 동작을 보증하지 않는다.

## 빌드 (Ubuntu 24.04, GPU PC 권장)
새 터미널에서 기존 ROS overlay를 자동 source하는 설정을 피한다. 기존 rokey_venv는 Python 3.12 및 ROS cv_bridge와 호환되어야 한다. ROS Jazzy, colcon, rosdep, Gazebo Harmonic 의존성 필요.

```bash
cd ~/ROKEY/Mini_Project_A2  # 실제 feat/v3-following-enhancement 체크아웃 위치로 변경
source /opt/ros/jazzy/setup.bash
source ~/venvs/rokey_venv/bin/activate
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
colcon build --packages-up-to rc_bringup turtlebot4_gz_bringup
```
실기만 필요하면 `colcon build --packages-up-to rc_bringup`으로 빌드한다. 메인 PC의 rc_vision은 COLCON_IGNORE로 제외되며 rc_interfaces는 실행 의존성이 아니다. 정리 버전으로 전환한 최초 빌드는 이전 install에 삭제된 패키지가 남지 않도록 새 checkout/worktree에서 수행한다. --symlink-install 미사용(원본 V3 지침). 빌드 로그에서 실패 여부 확인. 기존 apt 패키지와 소스 overlay 중복 경고는 버전/ABI 확인 후 처리한다. venv의 ultralytics, numpy, cv2, torch를 확인하고 생성된 console script의 shebang이 해당 환경을 사용하는지 확인한다. 임의로 시스템 Python을 변경하지 않는다.

## 추가 읽기 전용 실행 환경 점검

성공한 PC의 기존 venv를 유지한다. ROS/overlay를 source하지 않은 별도 터미널에서 venv만 활성화한 뒤:

```bash
bash scripts/integrated_preflight.sh main
```

기존 Python import 오류와 잘못된 console script interpreter, 다른 WS의 package prefix,
설치 코드/모델/지도 불일치를 확인한다. 실패하면 설정을 임의로 변경하지 말고 원인을 해결한다.
새 PC의 경우 동일 venv로 non-symlink 빌드하고 console script Python을 재확인한다.

팀원 웹캠 PC를 먼저 실행한 뒤 `bash scripts/integrated_preflight.sh real`로 메인 실행 환경과 외부 RC 좌표·ROI 이벤트·더미 좌표 발행자 타입/QoS/중복 여부를 점검한다.
`graph`는 읽기 전용 토픽/액션 현황 조회이다. 도크에서 미발견 센서가 있을 수 있다.
메인 PC에 USB 카메라, 교정 파일 및 웹캠 모델 설치가 필요하지 않다. 교정 및 승인 관리는 팀원 PC가 담당한다.
[실기 시험기록 양식](docs/V3_TEST_RECORD.md)에 확인값을 기록한다.

## 간편 실기 실행 (선택)

`bash scripts/run_real_scenario.sh authorize_motion:=true`는 실기 프로필을 로드하고 실제 ROS 2 Launch를 실행한다. 단계별 입력 없이 자동 준비 조건으로 [3/4] 순서를 유지한다. 현장 안전 확인 및 교정 설정 후 명시적 실행을 요청한다. [간편 실행 가이드](docs/QUICK_RUN.md).

## 실기 실행 (기존 터미널별 방식)
각 단계는 독립된 새 터미널에서, ROS overlay를 미리 source하지 않고 실행한다. venv는 활성화한다. `scripts/mission.sh`가 ROS 및 통합 overlay와 기존 공식 discovery 설정을 불러온다. 실패 시 진행하지 않는다. 기존 /robot2 onboard 서비스는 유지하고 다른 PC의 Nav2, localization, webcam, follower 중복 실행을 금지한다.

```bash
cd ~/ROKEY/Mini_Project_A2  # 실제 feat/v3-following-enhancement 체크아웃 위치로 변경
bash scripts/mission.sh real check
```
각 터미널에서 같은 디렉터리로 이동 후 아래 순서로 실행한다. 팀원 PC의 기존 웹캠 및 ROI 노드를 먼저 실행하고 이전 start 상태를 초기화한다. 같은 map과 시간 동기, 실제 좌표 및 교정은 팀원이 검증한다.

1. `bash scripts/mission.sh real localization`
2. `bash scripts/mission.sh real rviz`
3. `bash scripts/mission.sh real dummy` (더미 PointStamped → Nav2 장애물 변환). 메인 PC의 웹캠 단계는 없다. 별도 터미널에서 `bash scripts/integrated_preflight.sh real`로 세 발행자를 확인한다.
4. **Follower 실행 자체가 이동 가능하다. 실기는 도크 밖에서 자동 dock하지 않고 준비 조건을 기다린다.** 로봇을 도크에 둔 상태에서 현장 책임자 승인, 주변 안전, 독립 물리 정지 수단, watchdog, 제어권 확인 후 `bash scripts/mission.sh real follower`. YES는 현장 실행 승인이다. 신선한 유효 RC카 좌표와 팀 ROI start 이벤트 및 도크/AMCL/map/undock 준비 조건이 충족되면 undock한다.
5. follower 로그 [3/4] 이후 `bash scripts/mission.sh real nav2`. YES 확인 후 vendor Nav2가 autostart=true로 실행된다. Follower는 read-only Lifecycle/manager, AMCL/TF, scan/odom/RGB-D, 신선한 RC 점, ROI 이벤트, 속도 경로를 확인하고 Enter 없이 1차 접근 검증을 시작한다. 자동 Launch 전용 STARTUP 요청은 보내지 않는다. 실제 초기 자세가 다르면 실행을 중단하고 현장 검증값으로 YAML을 조정한다.
6. 종료: follower Ctrl+C는 원본 복귀/도킹 동작을 요청한다(목표 전송 이후에만). Nav2와 localization을 먼저 끄지 않는다. 다시 Ctrl+C는 취소 요청이다. 비상 시 물리 정지 수단 사용. 종료 및 정지 확인 후 다른 터미널 종료.

## Gazebo
실기와 분리된 새 터미널에서 `bash scripts/mission.sh sim start`, 별도 터미널에서 `bash scripts/mission.sh sim follower`, 별도 터미널에서 `bash scripts/mission.sh sim fake 2.0 1.0` (RViz에서 빈 좌표 확인 후 변경). 별도 터미널 `bash scripts/mission.sh sim start-event`로 출발 신호를 보낸다(가상에서만). fake publisher를 Ctrl+C로 중단하면 좌표 상실을 시험한다. 도메인 50 localhost 전용, namespace 없음. 원본 warehouse에는 RC카가 없어 OAK-D 실제 검출은 검증할 수 없다.

## 보존 및 검증
- SOURCE_MANIFEST.csv와 VALIDATION.txt는 최초 통합 시점의 원본 기록이다. 문서/진단 개선은 별도 커밋이다. `python3 scripts/check_integrated_baseline.py`는 manifest에 기록된 src/models/reference의 원본 자산을 확인한다.
- 메인 실기 프로젝트 패키지(rc_bringup, rc_mini_v3, rc_navigation)와 vendor 의존성 유지. rc_vision은 팀원용 참고 소스로만 보존하고, rc_interfaces IDL도 호환을 위해 보존한다.
- TurtleBot4 core/desktop/simulator/Create3 소스 유지. 실습, 탐색, 튜토리얼은 reference에 보존하고 COLCON_IGNORE 처리. 원본 지도 중복은 reference에 보존. 기존 build/install/log/.git 제외.
- 두 YOLO 모델, 지도 원본은 유지. ryu 실기 추종/Nav2 설정은 현장 재검증 필요. 기존 미사용 패키지 및 템플릿 제외. V3는 별도 프로젝트 안전 허가 구조를 사용하지 않으므로 현장 검증 필요.
- ROS 빌드, 센서, DDS, Nav2, Gazebo 및 실기 동작은 이 환경에서 미검증. 기존 V3 종료/도킹 로직의 성공 여부도 실기 확인 필요.
