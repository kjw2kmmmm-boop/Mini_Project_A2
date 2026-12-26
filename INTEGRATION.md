# 통합 실행 가이드 (ROS 2 Jazzy)

원본 README 및 docs는 기존 contract/fake 시스템 문서이며 실기 V3 실행에는 아래 가이드를 우선한다. 기존 알고리즘, 설정, 모델, 지도는 수정하지 않았다. 실기 성공 당시 실행 명령 및 승인 캘리브레이션은 제공되지 않아 동일한 실기 동작을 보증하지 않는다.

## 빌드 (Ubuntu 24.04, GPU PC 권장)
새 터미널에서 기존 ROS overlay를 자동 source하는 설정을 피한다. 기존 rokey_venv는 Python 3.12 및 ROS cv_bridge와 호환되어야 한다. ROS Jazzy, colcon, rosdep, Gazebo Harmonic 의존성 필요.

```bash
cd ~/mini_project_integrated_ws
source /opt/ros/jazzy/setup.bash
source ~/venvs/rokey_venv/bin/activate
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
colcon build --packages-up-to rc_bringup rc_mini_v3 turtlebot4_beep turtlebot4_viz turtlebot4_gz_bringup
```
실기만 필요하면 마지막 turtlebot4_gz_bringup을 제외할 수 있다. --symlink-install 미사용(원본 V3 지침). 빌드 로그에서 실패 여부 확인. 기존 apt 패키지와 소스 overlay 중복 경고는 버전/ABI 확인 후 처리한다. venv의 ultralytics, numpy, cv2, torch를 확인하고 생성된 console script의 shebang이 해당 환경을 사용하는지 확인한다. 임의로 시스템 Python을 변경하지 않는다.

## 실기 실행
각 단계는 독립된 새 터미널에서, ROS overlay를 미리 source하지 않고 실행한다. venv는 활성화한다. `scripts/mission.sh`가 ROS 및 통합 overlay와 기존 공식 discovery 설정을 불러온다. 실패 시 진행하지 않는다. 기존 /robot2 onboard 서비스는 유지하고 다른 PC의 Nav2, localization, FSM, follower 중복 실행을 금지한다.

```bash
cd ~/mini_project_integrated_ws
bash scripts/mission.sh real check
```
각 터미널에서 같은 디렉터리로 이동 후 아래 순서로 실행한다.

1. `bash scripts/mission.sh real localization`
2. `bash scripts/mission.sh real rviz`
3. 웹캠: 팀원이 승인한 실제 카메라 번호, JSON 절대경로, 승인 SHA256을 환경변수 CAMERA_ID, CALIBRATION_FILE, CALIBRATION_SHA256에 설정한 뒤 `bash scripts/mission.sh real webcam`. 원본 노드의 approved=true 및 position_valid=true 확인. 파일 해시 일치만으로 물리 정확도가 증명되지는 않는다. 승인 파일이 없으면 docs/WEBCAM_MAP.md에 따라 현장 보정/독립 검증 후 승인한다. 원본 설정의 4점 좌표는 변경하지 않는다.
4. 로봇을 도크에 둔 상태에서 주변 안전 및 정지 수단 확보 후 `bash scripts/mission.sh real follower`. YES 확인 후 시작하며 유효한 웹캠 좌표를 받으면 undock한다.
5. follower 로그 [3/4] 이후 `bash scripts/mission.sh real nav2`. YES 확인. RViz에서 undock 직후 초기 위치와 방향 확인 후 follower 터미널 Enter. 실제 위치가 다르면 원본 YAML의 초기 위치를 현장 검증값으로 조정하고 기록한다.
6. 종료: follower Ctrl+C는 원본 복귀/도킹 동작을 요청한다(목표 전송 이후에만). Nav2와 localization을 먼저 끄지 않는다. 다시 Ctrl+C는 취소 요청이다. 비상 시 물리 정지 수단 사용. 종료 및 정지 확인 후 다른 터미널 종료.

## Gazebo
실기와 분리된 새 터미널에서 `bash scripts/mission.sh sim start`, 별도 터미널에서 `bash scripts/mission.sh sim follower`, 별도 터미널에서 `bash scripts/mission.sh sim fake 2.0 1.0` (RViz에서 빈 좌표 확인 후 변경). fake 종료 후 `bash scripts/mission.sh sim fake lost lost`로 놓침을 시험한다. 도메인 50 localhost 전용, namespace 없음. 원본 warehouse에는 RC카가 없어 OAK-D 실제 검출은 검증할 수 없다.

## 보존 및 검증
- SOURCE_MANIFEST.csv: 복사한 원본 파일별 출처와 SHA256. 새 파일은 INTEGRATION.md, scripts/mission.sh, VALIDATION.txt, README_INTEGRATED.txt 및 manifest 자체.
- team의 6개 패키지와 V3 follower를 유지. rc_interfaces는 동일하므로 team 사본만 사용.
- TurtleBot4 core/desktop/simulator/Create3 소스 유지. 실습, 탐색, 튜토리얼은 reference에 보존하고 COLCON_IGNORE 처리. 원본 지도 중복은 reference에 보존. 기존 build/install/log/.git 제외.
- V3 실기 설정 및 시뮬 설정, 두 YOLO 모델, 지도 원본 그대로. 기존 FSM/velocity mux 및 contract launch는 V3 실기에서 실행하지 않는다. V3가 기존 FSM의 안전 허가 구조를 사용하지 않는 점은 별도 현장 검증 필요.
- ROS 빌드, 센서, DDS, Nav2, Gazebo 및 실기 동작은 이 환경에서 미검증. 기존 V3 종료/도킹 로직의 성공 여부도 실기 확인 필요.
