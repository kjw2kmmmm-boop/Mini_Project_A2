# 외부 웹캠 — SLAM 지도 좌표 교정 및 ROS 연동

> 이 문서의 웹캠 교정 규칙은 V3에서도 유지한다. 기존 2단계 관제/ComputeApproach 설명은 레거시 경로이며 실제 V3에서는 TargetMap을 rc_follower가 소비한다. [V3 실행 가이드](../INTEGRATION.md) / [V3 실기 구조](V3_RUNTIME.md).


## 현재 범위

외부 고정 USB 웹캠을 USER PC에 연결하고, 팀원이 개발한 YOLO 검출과 4점 Homography로 영상 픽셀을 SLAM 지도 `map` XY(m)로 직접 변환한다. 별도 웹캠 로컬 좌표계나 중간 변환 노드는 사용하지 않는다. 지도/교정이 준비되지 않아도 객체 탐지 알림만 제공할 수 있다. 유효한 좌표는 교정 승인 이후에만 발행한다.

`webcam_yolo_node`는 독립 실행하는 실제 비전 어댑터 후보이다. `webcam_node`는 별도의 synthetic ROS 이미지 입력용 fail-closed template이며 기존 fake/contract launch 동작을 유지한다. 두 노드를 동일한 실물 발행자로 동시에 실행하지 않는다. 본 PR은 SLAM/Nav2/관제 실물 실행을 활성화하지 않는다.

## 설정 및 기준점

`config/webcam_params.yaml`의 `rc_vision_node.ros__parameters`만 실제 USB 비전 노드 설정이다. 같은 파일의 `webcam_template` 섹션은 기존 계약 시험 전용이다.

| 설정 | 설명 |
|---|---|
| camera_id / width / height | 실제 설치된 장치 및 교정 해상도. -1 자동 탐색은 진단용으로만 허용 |
| map_id | 실제 사용 지도 식별자. 현재 팀원 제출 기준 robot2_map_v2; 실제 map YAML/PGM 및 기준점과 대조 |
| slam_world_pts | P1→P2→P3→P4 지도 좌표(m), 8개 실수 |
| calibration_file / calibration_output | 사용자 홈의 webcam_map_calibration.json, 생성/재사용 경로 |
| approved_calibration_sha256 | 독립 검증을 완료한 정확한 JSON 파일의 SHA256. 기본 빈 값(이동 가능한 좌표 금지) |
| model_weights / device / conf_threshold / imgsz | 기존 웹캠 모델/연산 장치/검출 설정 |
| target_class_names / dummy_class_names | 실제 모델의 클래스 이름을 실행 로그와 비교 |

팀원 제출 RViz Publish Point 측정값(검증 대기):

| 기준점 | map x(m) | map y(m) |
|---|---:|---:|
| P1 | 4.214556 | -1.497771 |
| P2 | 4.219813 | -2.549225 |
| P3 | 5.124693 | -2.588513 |
| P4 | 5.148838 | -1.580723 |

이 값은 기본 지도 [robot2_map_v2](../src/rc_navigation/maps/README.md)용이다. 실물 환경 프로필 MAP_PATH가 동일 원본 YAML/PGM을 선택한다. 새 회전/정렬 지도(robot2_map_v2_aligned 등) 또는 원점 변경 시 기존 값/교정을 재사용하지 않는다. 지도 버전, YAML origin/resolution, PGM checksum, 실제 기준점 사진/위치 및 카메라 고정 상태를 팀에서 대조한 후 수정한다. map_id는 현장 설정 식별자이며 실행 중 Map Server의 파일을 자동 검증하는 기능은 아니다.

## 4점 교정 및 독립 검증

1. RViz의 실제 SLAM 지도 좌표에서 P1~P4를 확인하고 YAML에 동일 순서로 입력한다.
2. 웹캠 장치 ID와 실제 해상도를 명시하고 실행한다. 화면에서 동일한 실제 바닥 기준점 4개를 순서대로 클릭한다. `r`은 현재 교정 초기화, `l`은 저장된 교정 재로드, `q`는 종료다.
3. OpenCV findHomography로 직접 pixel-to-map 행렬을 계산한다. JSON에는 map_id, frame_id, camera_id, image_size, pixel_points, map_points, homography를 기록한다. 무효/비볼록/특이 행렬 및 보정 영역 밖 투영은 거부한다. 교정된 사각형을 저장/로드하여 재실행 후에도 동일 영역을 제한한다. 기존 Local NPY나 메타데이터 없는 NPY는 자동 로드하지 않는다. ZIP에는 새 지도 교정 행렬이 없으므로 현장에서 새로 교정한다.
4. 화면의 MAP CANDIDATE 좌표를 독립 실측점에서 비교한다. 4개 적합점의 오차는 별도 검증점 정확도를 보장하지 않는다. 팀원의 bbox 중심점 대표점은 유지했으므로 물체 높이/렌즈 왜곡에 따른 오차 및 바닥 대표점 적합성을 확인한다. 허용 오차는 팀 승인값으로 기록한다.
5. 실제 지도·카메라·해상도·검증 영역·오차를 승인한 뒤 JSON의 SHA256을 YAML의 approved_calibration_sha256에 설정하고 노드를 재시작한다. 값은 특정 교정 파일과 결부된다. 파일/기준점/카메라/해상도가 바뀌면 새 검증 후 승인한다. 카메라 실제 위치/지도 변경은 자동 감지하지 못하므로 운용자가 확인한다.

## 실행 (ROS 2 Jazzy, USER PC, 독립 시험)

Ubuntu 시스템 Python을 변경하지 말고 ROS Python 호환 비전 환경(OpenCV GUI, NumPy, PyTorch, Ultralytics)을 준비한다. 모델 가중치는 기존 파일 하나만 사용한다. 새 작업공간/깨끗한 overlay에서 빌드한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to rc_vision
source install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=91
ros2 run rc_vision webcam_yolo_node --ros-args \
  --params-file "$(ros2 pkg prefix --share rc_vision)/config/webcam_params.yaml" \
  -p camera_id:=3
```

camera_id=3은 예시이며 실제 교정 장치로 지정한다. 설정을 바꿀 때는 재시작한다. 승인 없이 실물 네트워크에 연결하지 않는다. 승인 전에는 화면에서 Global 후보 좌표를 볼 수 있지만 관제용 position_valid는 false이며 PointStamped 좌표는 발행하지 않는다. 교정 파일 확인 예:

```bash
sha256sum ~/.ros/rc_vision/webcam_map_calibration.json
```

독립 검증·승인 후 동일 명령에 `-p approved_calibration_sha256:=<검증한_SHA256>`를 추가하거나 YAML에 기록한다. 개인 설정 파일/실측 사진/교정 파일은 팀의 데이터 관리 규칙에 따라 전달하고 무단 업로드하지 않는다.

## ROS 출력 계약

| Topic | 타입 | frame | 조건 |
|---|---|---|---|
| /rc_car/global_goal | rc_interfaces/msg/TargetMap | map | 탐지 상태 및 승인된 단일 RC Car 지도 좌표 |
| /rc_vision/rc_car_point | geometry_msgs/msg/PointStamped | map | 승인된 교정 내 RC Car 진단 좌표 |
| /rc_vision/dummy_point | geometry_msgs/msg/PointStamped | map | 승인된 교정 내 Dummy 진단 좌표 |
| /rc_vision/target_point | geometry_msgs/msg/PointStamped | map | 승인된 교정 내 전체 검출 진단 좌표 |

모든 좌표 m, z=0; RELIABLE/VOLATILE/KEEP_LAST depth=5. USB stamp는 PC 프레임 수신 시각이며 촬영 시각/시간 동기 검증은 남아 있다. 관제는 점 진단 토픽이 아닌 TargetMap만 소비한다. 다중 RC Car 탐지, 미검출, 투영 영역 이탈, 교정 미승인, 카메라 오류, 처리 실패는 position_valid=false, position=(0,0,0)으로 발행한다. detected는 좌표 유효성과 독립적인 모델 검출 상태이다. 미발행/중단 시 관제는 자체 freshness timeout으로 무효 처리해야 한다.

다른 터미널에 같은 overlay/Domain/Discovery 적용 후:
```bash
ros2 topic echo /rc_car/global_goal
ros2 topic echo /rc_vision/rc_car_point
```

기존 IDL/Topic/QoS는 유지한다. 관제는 신선한 유효 TargetMap과 START/안전 조건을 재검증하고 RC Car 중심 자체가 아니라 ComputeApproach의 이격 접근점을 Nav2 목표로 승인한다. 비전 노드는 속도 명령이나 Action을 발행하지 않는다. OAK-D의 로봇 상대 좌표와 ObserveLocal은 별도 기능이므로 변경하지 않는다.
