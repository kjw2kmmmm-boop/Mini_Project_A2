# 외부 웹캠 — Local floor 좌표 검증 단계

**현장 SLAM 지도가 아직 생성되지 않았다.** 이 노드는 웹캠의 픽셀을 로컬 바닥 평면(m)으로 변환하는 독립 테스트 도구이며, Nav2 `map`, `odom`, `base_link` 또는 Nav2 local_costmap 좌표를 계산하지 않는다. `webcam_floor`는 웹캠 전용 Local map(바닥 평면) 프레임이다.

## ROS 통신 (현재 구현)

| Topic | 타입 | frame_id | 의미 |
|---|---|---|---|
| /rc_vision/rc_car_point | geometry_msgs/msg/PointStamped | webcam_floor | 검증 가능한 로컬 RC Car XY (m), z=0 |
| /rc_vision/dummy_point | geometry_msgs/msg/PointStamped | webcam_floor | 로컬 더미 XY |
| /rc_vision/target_point | geometry_msgs/msg/PointStamped | webcam_floor | 로컬 전체 검출 XY (미승인 클래스는 RC Car로 취급하지 않음) |
| /rc_car/global_goal | rc_interfaces/msg/TargetMap | map | **Detection Alert만 제공; detected/confidence, position_valid=false 항상 유지** |

마지막 메시지의 position=(0,0,0)은 무효 placeholder이며 실제 지도 원점/이동 목표가 아니다. 관제는 기존 계약대로 detected와 position_valid, frame 및 관측 신선도를 검사하므로 로컬 검출 알림으로 이동할 수 없다. 로컬 PointStamped는 유효한 투영값만 발행한다. 미검출/수신 실패/교정 실패 시 새 로컬 점을 발행하지 않고 관제용 무효 관측을 보낸다. 소비자는 로컬 점에도 freshness timeout을 적용해야 한다.

모든 관측 Topic은 기존 RELIABLE/VOLATILE/depth=5 QoS. 직접 USB 캡처의 stamp는 프레임을 받은 호스트 ROS 시각이며 하드웨어 촬영 시각 동기 검증은 아직 미완료. 기존 TargetMap IDL 및 관제/주행 계약은 변경하지 않는다. `system.launch.py`의 fake/contract 경로도 그대로이며, 이 노드를 자동 실행하지 않는다.

## 로컬 캘리브레이션

- 기존 `src/rc_vision/config/homography.npy`는 팀원 교정 결과를 보존한다. 생성 당시 카메라 ID, 해상도, 설치 위치, 기준점 실측과 원점/축은 별도 확인해야 한다. 3x3 행렬의 finite/비특이성 및 투영 유한성 검사는 물리 정확도 검증을 대체하지 않는다.
- 새 캘리브레이션은 P1=(0,0), P2=(실측 가로길이,0), P3=(가로,세로), P4=(0,세로) 순서다. `floor_width_m`, `floor_height_m` 초기값은 기존 1m 예시이며 실측 후 적용한다.
- 캘리브레이션을 다시 할 때 `r`을 눌러 기존 활성 행렬을 폐기하고 기준점 4개를 찍는다. 신규 P1 기준 H는 기본 `~/.ros/rc_vision/homography.npy`에 저장하며 저장소/설치된 기존 가중치나 행렬을 덮어쓰지 않는다. 다음 실행에서 해당 파일을 `calibration_file`로 명시하면 다시 사용 가능하다.
- `tests/calibrate_bottom_left.py`는 영상 좌측 하단을 원점으로 하는 별도 실험이다. 기본 `~/.ros/rc_vision/homography_bottom_left.npy`로 분리 저장한다. 원점 정의/축을 맞추기 전 P1 행렬처럼 사용하지 않는다.
- 카메라가 이동하거나 해상도가 바뀌면 재교정한다. 저장 H에는 생성 환경/ROI 메타데이터가 없으므로 현장 독립 검증점과 오차를 기록한다. 새로 클릭한 ROI 밖 점은 투영 발행하지 않는다. 대표점은 팀원 알고리즘의 bbox 중심점을 유지하며 바닥 대표점의 정확성은 실측 평가 대상이다.

## 독립 실행 (USER PC, 모터 제어 없음)

ROS Jazzy 및 팀 비전 환경에 OpenCV GUI 지원, NumPy, Ultralytics와 호환되는 PyTorch가 필요하다. ROS Python과 호환되는 관리 환경을 사용하고 모델/classes와 GPU/CPU는 환경에서 확인한다. 기존 fake/contract CI는 이런 실제 모델 의존성을 강제하지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to rc_vision
source install/local_setup.bash

export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=91
ros2 run rc_vision webcam_yolo_node --ros-args \
  --params-file "$(ros2 pkg prefix --share rc_vision)/config/webcam_local_params.yaml"
```

교정에 사용한 카메라를 확인한 뒤 `-p camera_id:=3`(3은 예시) 등으로 명시적으로 선택한다. auto(-1)는 시험용 탐색이고, 명시한 ID가 없으면 다른 장치로 자동 전환하지 않는다. 모델 기본 경로는 `weights/webcam/yolo8n_best.pt`이며 다른 모델로 자동 대체하지 않는다. 기존 모델의 class 이름을 실행 로그에서 보고 `target_class_names`, `dummy_class_names`를 검증·설정한다. 승인되지 않은 클래스는 공식 RC Car 알림을 발생시키지 않는다. CPU 기본값은 성능 측정 전 초기값.

다른 터미널에 동일 overlay/Domain/Discovery 적용 후:

```bash
ros2 topic echo /rc_vision/rc_car_point
# 별도 터미널:
ros2 topic echo /rc_car/global_goal
```

로컬 점의 frame_id가 webcam_floor인지, global_goal은 RC Car 검출 시에도 position_valid=false이고 x/y/z=0인지 확인한다. 로봇 주행은 하지 않는다. 미검출, 교정 초기화, 카메라 중단 시 global_goal 무효 상태도 확인한다.

## SLAM 지도 생성 이후 (별도 검증/PR)

공간 실측점의 `webcam_floor`와 `map` 대응을 구해 원점·축·스케일을 정합하거나, 지도 좌표 기준으로 pixel-to-map 직접 교정한다. 독립 검증점의 오차 및 평면/TF 유효성, 대상의 바닥 대표점, 관측 시각과 만료 기준을 승인한다. 그 전에는 global_goal의 실제 위치 유효화, TF 가정, Nav2 목표 요청을 구현하지 않는다.
