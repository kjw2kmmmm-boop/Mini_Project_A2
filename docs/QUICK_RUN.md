# V3 자동 실기 Launch

기존 터미널별 절차는 [INTEGRATION.md](../INTEGRATION.md)에 유지한다.
간편 실행은 ROS 2 Launch가 기존 패키지/노드를 한 세션에서 관리한다. tmux, zenity 및 단계별 팝업 불필요.
팀 원본 지도, 모델, ROS namespace, 추종 설정 및 Nav2 launch는 유지한다.

## 최초 준비
- ROS Jazzy, 비전 venv, 승인된 교정 JSON 및 SHA256, 공식 Discovery 설정을 준비한다.
- 실기 전용 workspace의 non-symlink 빌드에 rc_bringup을 포함한다.
- 원본 OpenCV/RViz 창을 위한 데스크톱 환경은 필요하다.
- 도크/undock 직후 실제 초기 자세를 팀이 독립 확인하고 기존 rc_follower.yaml과 일치하는지 검증한다.
- 다른 PC의 localization, Nav2, webcam, follower, teleop 제어를 중복 운용하지 않는다.
- 현장 책임자 승인, 주변 공간, 독립 물리 정지 수단, watchdog, 단일 제어권 확인 후 명시적으로 authorize_motion을 설정한다.
- 승인된 교정 변수를 개인 환경에 설정한다. 승인 JSON이나 해시를 자동 생성/승인하지 않는다.

## 실행

새 터미널에서 ROS/다른 overlay는 미리 source하지 않고:

```bash
cd ~/ROKEY/Mini_Project_A2
source ~/venvs/rokey_venv/bin/activate
# CAMERA_ID, CALIBRATION_FILE, CALIBRATION_SHA256을 승인된 실제 값으로 export
bash scripts/run_real_scenario.sh authorize_motion:=true
```

위 스크립트는 실기 프로필을 읽고 실제 ROS 2 Launch를 실행하며 입력을 요청하지 않는다.
이미 해당 venv, Jazzy, 현재 workspace, 실기 프로필 및 교정 변수 설정이 끝난 셸에서는 직접 실행한다.

```bash
ros2 launch rc_bringup system.launch.py authorize_motion:=true
# 별도 RViz를 이미 실행 중인 경우:
ros2 launch rc_bringup system.launch.py authorize_motion:=true rviz:=false
```

authorize_motion이 없으면 노드 시작 전에 거부한다. 이는 단계 승인 팝업이 아니라 한 번의 명시적 실기 시작 요청이다.

## 웹캠 실행 위치 선택

기본 local 모드는 기존 명령 그대로다. external 선택 시에는 웹캠이 연결된 팀원 PC에서
`bash scripts/run_webcam.sh`를 먼저 실행하고 관제 PC에서 다음을 실행한다.

```bash
bash scripts/run_real_scenario.sh webcam_source:=external authorize_motion:=true
```

관제 PC는 로컬 카메라/교정 변수가 불필요하며 외부 TargetMap 발행자 하나를 확인한다.
실제 좌표 및 시간 검증과 기존 준비 조건은 유지한다.
팀원 PC의 최소 빌드 및 최신 교정 가져오기: [분산 실행](DISTRIBUTED_WEBCAM.md).

## 자동 실행 조건

| 단계 | 자동 조건 |
|---|---|
| preflight | 모델·설치 코드·지도·교정 해시, Discovery, 중복 graph 조회 |
| undock | 신선한 도크 상태, map/AMCL active, 유효한 최신 웹캠 map 좌표 및 예상 초기 위치가 free cell, undock 서버, 알려진 속도 발행자 검사 |
| Nav2 시작 | 원본 undock 액션 성공과 신선한 비도킹 상태, 초기 자세 전송 후 전용 stdout 이벤트 |
| 추종 시작 | 원본 Nav2 lifecycle 전부 active, NavigateToPose/Spin 서버, 신선한 scan/odom/RGB-D/CameraInfo, AMCL/TF, 유효 웹캠 목표, collision_monitor 속도 경로 |
| 추종 중 | lifecycle/센서/TF/속도 경로 확인 실패 시 추종 루프 중단 및 기존 Nav2 취소 요청; 대상 상실은 기존 재탐색 로직 |

자동 대기 기본 120초, undock 후 상태 확인 15초. 웹캠은 기존 lost_timeout_sec 이내, 센서/TF 2초 이내(AMCL/CameraInfo 5초), 미래 stamp 허용 0.2초(TF 1.2초, AMCL transform_tolerance 반영).
AMCL 위치는 설정 초기 위치와 0.6m/35도 이내, AMCL과 TF는 0.3m/20도 이내, x/y/yaw 공분산 대각값 0.36 이하를 요구한다. 이 수치는 **신규 소프트웨어 준비 기준이며 현장 검증값이 아니다**. AMCL이 정지 상태이면 실제 scan 갱신을 요청한다.
초기 자세 전송 전 AMCL 샘플은 사용하지 않는다.

위 기준은 실제 위치의 정확성, 장애물 검출 사각지대, 단일 제어권 또는 독립 안전 정지를 보증하지 않는다.
graph 확인은 알려진 발행자를 확인하는 순간 스냅샷이다. teleop 및 원본 docking_server의 동시 명령 금지.
원본 undock 및 Nav2 액션 호출이 응답하지 않으면 vendor 대기에서 지연될 수 있고, 추론/액션 블로킹 중 지속 감시는 제한된다.
도크 안에서는 센서가 꺼질 수 있어 scan/RGB-D 확인은 undock 후 적용한다. undock 경로는 사전에 물리적으로 확보한다.

## 종료

추종 중 정상 복귀 경로가 안전할 때 별도의 동일 실기 환경 셸에서:

```bash
ros2 service call /robot2/rc_follower/finish std_srvs/srv/Trigger '{}'
```

서비스는 정상 복귀 요청을 받았다는 응답만 반환한다. 기존 복귀/도킹 로직을 실행하며 Follower가 끝난 후 Launch 전체 종료를 요청한다.
실제 도킹 성공은 현장에서 확인한다. Launch Ctrl+C는 일반 종료(자동 복귀 없음), 비상정지가 아니다.
실행 중 오류 또는 비상 시 독립 물리 정지 수단을 사용한다. 정상 복귀/도킹 중에는 원본 동작이 유지되며, 신규 독립 안전 감독기는 아니다.
준비 실패 시 안전 상태 확인 후 원인을 해결하고 필요하면 기존 단계별 명령으로 진단한다.

실행 기록: [V3_TEST_RECORD.md](V3_TEST_RECORD.md).
