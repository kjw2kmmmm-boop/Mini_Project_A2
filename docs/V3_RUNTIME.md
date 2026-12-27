# V3 실제 실행 구조와 인터페이스

기준: `kim_integrated_ws` V3 실행 소스 (원본 팀 통합 이후 정리).
이 문서는 현재 V3의 동작과 실제 사용 인터페이스를 설명한다. 공유 IDL은 호환성을 위해 보존한다.

## 실행 담당과 경계

| 기능 | 구현/설정 | 실행 위치 |
|---|---|---|
| 고정 USB 웹캠 | `rc_vision/webcam_yolo_node.py`, `webcam_params.yaml` | PC |
| 웹캠 교정 | `rc_vision/webcam_map_contract.py`, 승인 JSON | PC |
| 근거리 RGB-D, 목표 우선순위, 추종/탐색 | `rc_mini_v3/rc_follower_node.py`, `helpers.py`, `rc_follower.yaml` | PC |
| 지도/AMCL/Nav2/RViz | `turtlebot4_navigation`, `turtlebot4_viz` 원본 launch 및 config | PC |
| 센서와 하부 제어 | TurtleBot4 Raspberry Pi/Create3, 기존 onboard launch | 로봇 |

웹캠은 픽셀에서 `map` 좌표로 직접 변환한다. V3는 별도 로컬 XY 인터페이스 없이 같은 map 좌표를 받는다.
OAK-D는 bbox 중앙 깊이 중앙값, 카메라 내부 파라미터 K, TF를 사용하여 map 위치를 follower 내부에서 계산한다.
V3의 `rc_follower`가 이동 판단 및 표준 ROS Action을 담당한다.

자동 Launch의 lifecycle 시작 및 응답 유실 처리: [QUICK_RUN.md](QUICK_RUN.md). 수동 실행 방식은 그대로 유지한다.

## 실제 ROS 통신

| Interface | Type | 방향 / 용도 |
|---|---|---|
| `/rc_car/global_goal` | rc_interfaces/msg/TargetMap | 웹캠 → follower; detected, position_valid, frame_id=map, position.x/y (m) |
| `/rc_vision/rc_car_point`, `/rc_vision/dummy_point`, `/rc_vision/target_point` | geometry_msgs/msg/PointStamped | 웹캠 → 진단 및 더미 회피 (dummy_point); map, m |
| `/robot2/oakd/rgb/image_raw/compressed` | sensor_msgs/msg/CompressedImage | 로봇 → follower; 원본 compressed RGB |
| `/robot2/oakd/stereo/image_raw` | sensor_msgs/msg/Image | 로봇 → follower; 원본 실기 16UC1 mm |
| `/robot2/oakd/rgb/camera_info` | sensor_msgs/msg/CameraInfo | 로봇 → follower; K |
| `/robot2/tf`, `/robot2/tf_static` | tf2_msgs/msg/TFMessage | 로봇 및 AMCL → PC 노드; map → odom → base_link → 카메라 |
| `/robot2/scan`, `/robot2/odom` | sensor_msgs/msg/LaserScan, nav_msgs/msg/Odometry | 로봇 → AMCL/Nav2/RViz |
| `/robot2/map`, `/robot2/amcl_pose`, `/robot2/initialpose` | nav_msgs/msg/OccupancyGrid, geometry_msgs/msg/PoseWithCovarianceStamped (뒤 2개) | 저장 지도 / 위치 추정 / 초기 위치 |
| `/robot2/navigate_to_pose`, `/robot2/spin` | nav2_msgs/action/NavigateToPose, nav2_msgs/action/Spin | follower의 Navigator ↔ Nav2; Goal/Feedback/Cancel/Result |
| `/robot2/dock`, `/robot2/undock` | irobot_create_msgs/action/Dock, irobot_create_msgs/action/Undock | Navigator ↔ 로봇 도킹 |
| `/robot2/cmd_vel_nav` → `/robot2/cmd_vel_smoothed` → `/robot2/cmd_vel` | 원본 Nav2 설정: geometry_msgs/msg/TwistStamped | controller/behavior → velocity_smoother → collision_monitor → 로봇 bridge. 실제 토픽/타입/QoS/활성 상태 및 발행자 현장 확인 |
| `/robot2/collision_monitor_state` | 실제 타입 현장 조회 | 원본 collision_monitor 상태 토픽 설정; 사용 가능 여부 현장 확인 |

웹캠 TargetMap은 기존 publisher depth 5 및 follower subscriber depth 10(ROS 기본 Reliable/Volatile)을 사용한다.
RGB/depth는 ApproximateTimeSynchronizer(queue 10, slop 0.1 s)의 기존 흐름을 유지한다.
센서 실제 encoding, 시간 동기, RGB-D 정합, TF, 속도 publisher 목록은 현장 확인 항목이다.
`/rc_car/vision/oakd_target_map`, `/rc_car/vision/observe_local`, 별도 MotionPermit는 V3에서 사용하는 관측/허가 경로가 아니다.

## 현재 기본 설정 (ryu 적용)

| 설정 | 설정값 |
|---|---|
| 실기 Domain / namespace / map | 2 / /robot2 / robot2_map_v2 |
| 실기 초기 pose | [0.0, 0.0] NORTH; undock 직후 실제 자세 검증 필수 |
| OAK-D 신뢰 거리 상한 | 2.0 m |
| 깊이 보정 | 0.832 × depth(m) + 0.097 m (원본 팀 측정 범위 유지) |
| Depth ROI/유효 범위(보정 전) | 중앙 30%, 0.2–5 m |
| 정지 거리 / 재개 거리 | 0.9 m / 0.9 m |
| 목표 갱신 | 0.3 m 이상 변화 / 최소 0.5 s |
| OAK-D 추론 간격 / 유효 관측 상실 | 0.1 s / 1.2 s |
| 탐색 | 6.28 rad, 35 s 한도 |
| 웹캠/OAK-D 모델 | `src/rc_vision/weights/webcam/yolo8n_best.pt` / `models/best.pt` |

수치는 ryu의 설정을 반영했으며 실기 재검증 전이다.
구성 및 모델 교체는 원본 성공 환경과 대조한 후 별도 PR에서 검증한다.

## 원본 실행 흐름과 한계

1. Follower 시작 시 dock 상태를 조회하며, 도크에 있지 않으면 먼저 dock을 요청한다.
   **따라서 실행 자체가 이동 가능하다.** 초기 단계에서 임의 실행하지 않는다.
2. 승인된 웹캠 좌표를 수신하고 undock, 원본 초기 pose 설정, Nav2 활성 대기, 작업자 Enter.
3. 유효한 OAK-D 좌표 우선, 없으면 웹캠 좌표로 Nav2 목표 반복 갱신.
4. 근접 시 이동 목표를 취소하고 필요하면 방향 맞춤 목표를 보낸다. 멀어지면 추종 재개.
5. 둘 다 잃으면 마지막 관측점으로 접근/회전 탐색; 다시 보이면 추종, 실패하면 대기.
6. Ctrl+C는 일반 종료로, 목표를 전송한 뒤에는 복귀 및 도킹을 시도한다.
   두 번째 Ctrl+C는 취소 요청이다. 독립적인 물리 정지와 동일하지 않다.

V3 원본은 관측 수신 시각 기반 freshness와 최신 TF를 사용한다. 촬영 시각에 맞춘 TF 및
지연/NaN 등 모든 이상 조건에 대한 안전 검증, Action 취소 후 실제 정지 확인과 독립 속도 안전 경로는
현장 검증/별도 코드 검토가 필요한 항목이다. 원본 TurtleBot4의 navigation_launch.py/nav2.yaml에는 velocity_smoother와 collision_monitor가 포함되어 있으며 scan과 더미 PointCloud2 관측을 사용한다. Nav2 서버 목록/속도 경로는 유지하고 ryu 튜닝을 적용한다. 자동 Launch만 wrapper의 autostart 인자로 지연된 공식 Lifecycle Manager 시작을 적용한다. 해당 노드의 활성 상태와 실제 정지 효과는 현장에서 확인한다. 기존 Nav2 Costmap 경로 계획을 이용한다는 사실만으로
낮은 RC Car 또는 모든 장애물을 감지·회피·정지한다고 보장할 수 없다.
추가 제어 노드나 강제적인 정지 예외/timeout 완화는 이번 개선에 포함하지 않는다.

## 관련 문서

- [인터페이스 요약](INTERFACES.md) 및 [JSON](contracts.json): V3 사용 인터페이스 및 호환 IDL 목록.
- [통합 실행](../INTEGRATION.md): V3의 실제 실행 순서.
- [시험기록](V3_TEST_RECORD.md): 실제 결과를 기록하고 다음 팀원이 재현할 때 사용.

## ryu 통합

[변경 범위와 현장 재시험](RYU_INTEGRATION.md).
