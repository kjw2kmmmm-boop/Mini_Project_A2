# 웹캠 분산 실행 — local / external

같은 `kim_integrated_ws`에서 동일한 `rc_vision_node`가 USB 영상, YOLO, bbox 중심점,
4점 Homography, `/rc_vision/rc_car_point` (PointStamped)을 담당한다. 기존 TargetMap은 진단용으로만 유지한다. 팀 sohojin 최신 ZIP의
RC/Dummy 신뢰도 내림차순 및 종류별 최고 유효 진단점 선택을 적용했다.
기존 관제용 좌표의 승인, 단일 RC 대상 요구 및 교정 영역 제한은 유지한다.
원본 팀 코드의 교정 사각형 밖 무제한 투영이나 승인 없는 좌표 발행은 사용하지 않는다.
동일 모델 SHA256(31a501f9305e5276ed3f98f8214d0c1a405de6171c620b0db92914025dcbb173)
확인 완료. OAK-D/추종/Nav2/IDL/지도 파일은 변경하지 않았다.

## 교정 데이터 최신화 (웹캠이 연결된 PC에서만)

최신 팀 워크스페이스의 `src/rc_vision/config/homography.npy`를 개인 경로로 복사한다.
현장 교정 파일은 저장소 규칙에 따라 Git에 커밋하지 않는다.
기존 JSON을 덮어쓰지 말고 새로운 파일을 생성한다.

```bash
cd ~/ROKEY/Mini_Project_A2
source ~/venvs/rokey_venv/bin/activate
mkdir -p ~/.config/rokey
# 팀 파일을 ~/.config/rokey/team_homography.npy 로 복사한 뒤:
python3 scripts/import_team_calibration.py ~/.config/rokey/team_homography.npy \
  --camera-id 4 --output ~/.config/rokey/team_webcam_calibration.json
```

4는 팀원 코드의 기본 장치 ID 예시다. 실제 설치 카메라 번호를 선택한다.
NPY의 역변환으로 기준 픽셀을 복원한다(약 358,168 / 53,231 / 89,409 / 521,295).
이것은 수학적 일치 검증이지 실제 기준점 사진이나 지도 동일성의 증거가 아니다.
기존 map 기준점은 최신 팀 좌표로 변경되었다. robot2_map_v2와 카메라 설치 및 해상도,
독립 실측 지점의 투영 오차 및 유효 영역을 현장에서 확인한다.
카메라가 변경/이동된 경우 기존 행렬을 재사용하지 않고 [교정 가이드](WEBCAM_MAP.md)에 따라 다시 교정한다.

확인/승인 후 **웹캠 PC에서만** 다음 변수를 설정한다(값은 실제 승인 파일의 SHA256):
```bash
export CAMERA_ID=4
export CALIBRATION_FILE="$HOME/.config/rokey/team_webcam_calibration.json"
# export CALIBRATION_SHA256=검증_승인된_SHA256
```

## A. 로컬 웹캠 — 한 PC

기존 전체 빌드, 공식 실기 Discovery 설정 및 venv를 유지한다.
웹캠 교정 변수 및 현장 안전 확인 후 새 터미널에서:
```bash
bash scripts/run_real_scenario.sh webcam_source:=local authorize_motion:=true
```
기본값 local이지만 별도의 팀 ROI 이벤트 발행 노드가 필요하다. 통합 USB 어댑터는 ROI start를 자체 생성하지 않는다. 다른 웹캠 발행자가 있으면 시작을 거부한다.

## B. 외부 웹캠 — 두 PC

**기존 팀원 WS 사용 가능:** 이미 팀원 노트북의 기존 ROS 워크스페이스에서
`/rc_vision/rc_car_point`와 `/rc_event/started`를 올바르게 발행하고 있다면 이 브랜치를 내려받거나
`run_webcam.sh`로 바꿀 필요가 없다. 기존 카메라/YOLO/교정/실행 명령을 그대로 유지한다.
같은 SLAM 지도 좌표계 및 동기화된 시스템 시간, 동일 DDS 환경과 표준 PointStamped/String 타입이 필요하다.
발행 노드의 이름은 제한하지 않는다. 중복 발행은 금지한다.
아래 통합 WS 실행은 웹캠 쪽에도 통합 소스를 사용하고 싶을 때의 선택 사항이다.

팀원 PC는 동일 ROS Jazzy/venv, 공식 Discovery 서버 및 domain 2 설정을 사용한다.
웹캠과 지도/IDL 패키지만 빌드해도 된다. 새 터미널에서:
```bash
cd ~/ROKEY/Mini_Project_A2
source /opt/ros/jazzy/setup.bash
source ~/venvs/rokey_venv/bin/activate
colcon build --packages-up-to rc_vision rc_navigation
```
새 ROS 미설정 터미널에서 venv 활성화, 승인된 교정 변수 설정 후:
```bash
bash scripts/run_webcam.sh
```
이 명령은 USB 카메라와 비전 노드만 실행한다. 로봇 제어, AMCL, Nav2, Follower 또는 ROI 이벤트 발행자는 시작하지 않는다. 별도 팀 ROI 노드는 반드시 실행한다.
직접 launch는 `ros2 launch rc_vision webcam.launch.py`이며, 기본은 미승인 진단 모드이다.
실기 전용 wrapper는 설치 코드, 지도, 교정 해시와 중복 발행자를 검사한다.

관제 PC는 전체 rc_bringup 빌드 및 공식 실기 설정을 유지한다.
동일한 실기 환경 셸에서 먼저 아래를 확인한다. 다른 제어 노드는 시작하지 않는다.
```bash
ros2 topic info /rc_vision/rc_car_point -v
ros2 topic info /rc_event/started -v
ros2 topic echo /rc_vision/rc_car_point
# 별도 셸에서 이벤트 관측 (발행하지 않음)
ros2 topic echo /rc_event/started --qos-durability transient_local --qos-reliability reliable
```
각각 발행자 정확히 1개, PointStamped RELIABLE/VOLATILE, String RELIABLE/TRANSIENT_LOCAL, map, 양수이며 신선한 stamp, 실제 RC Car 위치를 확인한다. PointStamped에는 detected/position_valid가 없으므로 외부 팀 노드가 승인된 단일 RC 좌표만 발행해야 한다. 두 PC 시간 동기화 필수.

새 ROS 미설정 터미널에서 venv를 활성화한 뒤 현장 안전 확인 및 팀 승인 후:
```bash
bash scripts/run_real_scenario.sh webcam_source:=external authorize_motion:=true
```
관제 PC는 카메라 ID/JSON/승인 SHA256 변수를 요구하지 않으며 USB 노드를 켜지 않는다.
실기 launch는 두 외부 토픽 각각 발행자 정확히 한 개 및 타입/QoS를 읽기 전용 검사하고,
기존 follower 준비/시간/목표 검증과 undock → Nav2 순서를 그대로 사용한다.
외부 메시지 자체에 교정 ID/승인 해시가 없으므로 원격 교정의 물리 정확성은 검증할 수 없다.
원격 발행 중단은 원본 follower의 관측 상실/재탐색 정책을 따른다(즉시 비상정지와 동일하지 않음).
실행 중 publisher 중복이나 원격 PC 이탈/재연결은 운영자가 감독해야 하며,
초기 graph 검사만으로 런타임 단일 제어권이나 연결 상태를 보증하지 않는다.

## 기존 터미널 방식

팀원 PC에서 기존 WS의 웹캠 명령 또는 `run_webcam.sh` 중 하나만 실행하고 관제 PC에서는 기존 3단계 웹캠 실행을 생략한다.
나머지 단계는 [기존 통합 실행](../INTEGRATION.md)과 동일하다.
동일 토픽에 다른 웹캠/테스트 publisher를 동시에 실행하지 않는다.
이벤트 노드 `/rc_event/started`는 필수 소비 인터페이스다. 새 시험 전에 팀원 ROI 노드에서 이전 start 상태를 초기화하고 새 이벤트를 발생시킨다. String 메시지는 출발 허용 용도이며 비상정지 명령이 아니다.
