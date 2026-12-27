# V3 실제 실행 구조와 인터페이스

기준: `kim_integrated_ws` V3 실행 소스 (원본 팀 통합 이후 정리).
이 문서는 현재 V3의 동작과 실제 사용 인터페이스를 설명한다. 공유 IDL은 호환성을 위해 보존한다.

## 실행 담당과 경계

| 기능 | 구현/설정 | 실행 위치 |
|---|---|---|
| 고정 USB 웹캠 | `rc_vision/webcam_yolo_node.py`, `webcam_params.yaml` (참고 어댑터) | 팀원 웹캠 PC |
| 웹캠 교정 | `rc_vision/webcam_map_contract.py`, 승인 JSON | 팀원 웹캠 PC |
| 근거리 RGB-D, 목표 우선순위, 추종/탐색 | `rc_mini_v3/rc_follower_node.py`, `helpers.py`, `rc_follower.yaml` | 메인 PC |
| 지도/AMCL/Nav2/RViz | `turtlebot4_navigation`, `turtlebot4_viz` 원본 launch 및 config | 메인 PC |
| 센서와 하부 제어 | TurtleBot4 Raspberry Pi/Create3, 기존 onboard launch | 로봇 |

웹캠은 픽셀에서 `map` 좌표로 직접 변환한다. V3는 별도 로컬 XY 인터페이스 없이 같은 map 좌표를 받는다.
OAK-D는 bbox 중앙 깊이 중앙값, 카메라 내부 파라미터 K, TF를 사용하여 map 위치를 follower 내부에서 계산한다.
V3의 `rc_follower`가 이동 판단 및 표준 ROS Action을 담당한다.

자동 Launch의 lifecycle 시작 및 응답 유실 처리: [QUICK_RUN.md](QUICK_RUN.md). 수동 실행 방식은 그대로 유지한다.

## 실제 ROS 통신

| Interface | Type | 방향 / 용도 |
|---|---|---|
| `/rc_vision/rc_car_point` | geometry_msgs/msg/PointStamped | 웹캠 → follower; frame_id=map, point.x/y (m), 신선한 stamp |
| `/rc_event/started` | std_msgs/msg/String | 팀 ROI 발행자 → follower; start 이벤트 필수, RELIABLE/TRANSIENT_LOCAL |
| `/rc_car/global_goal` | rc_interfaces/msg/TargetMap | 팀원 웹캠의 레거시 진단 출력; follower 구독 없음 |
| `/rc_vision/dummy_point`, `/rc_vision/target_point` | geometry_msgs/msg/PointStamped | 웹캠 → 진단 및 더미 회피 (dummy_point); map, m |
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

웹캠 PointStamped는 publisher depth 5 및 follower subscriber depth 10(ROS 기본 Reliable/Volatile)을 사용한다. 팀 웹캠의 승인/단일 대상 정책은 발행자에서 보장해야 한다. 메인 PC는 웹캠 패키지를 빌드하거나 실행하지 않는다.
실기 수동/자동 실행에서 출발 이벤트 전까지 undock하지 않으며, 준비 대기 120초 및 undock 상태 확인 15초를 적용한다. 팀 PointStamped에는 교정/검출 유효성 필드가 없어 외부 발행자가 승인된 단일 RC 점만 발행해야 한다. ROI String은 stamp가 없어 이전 latched start와 새 start를 식별할 수 없으므로 새 시험 전에 팀 발행자 상태를 초기화해야 한다.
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

1. 실기 Follower 시작 시 신선한 도크 상태를 검사하며, 도크에 있지 않으면 준비 대기 후 타임아웃한다.
   **따라서 실행 자체가 이동 가능하다.** 초기 단계에서 임의 실행하지 않는다.
2. 승인된 웹캠 좌표 및 ROI start를 수신하고 undock, 원본 초기 pose 설정, Nav2 활성 및 준비 상태 검증 후 Enter 없이 1차 접근. 터미널별 실행은 Nav2 autostart=true/read-only 검사, 자동 Launch는 기존 지연 STARTUP.
3. 유효한 OAK-D 좌표 우선, 없으면 웹캠 좌표로 Nav2 목표 반복 갱신.
4. 근접 시 이동 목표를 취소하고 필요하면 방향 맞춤 목표를 보낸다. 멀어지면 추종 재개.
5. 둘 다 잃으면 마지막 관측점으로 접근/회전 탐색; 다시 보이면 추종, 실패하면 대기.
6. Ctrl+C는 일반 종료로, 목표를 전송한 뒤에는 복귀 및 도킹을 시도한다.
   두 번째 Ctrl+C는 취소 요청이다. 독립적인 물리 정지와 동일하지 않다.

웹캠은 map 좌표, 유한값, 실제 메시지 stamp와 수신 시각의 freshness를 검사한다. 원본 OAK-D 처리에는 최신 TF를 사용한다. 촬영 시각에 맞춘 TF 및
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

## 웹캠 1차 접근 후보 검증

- 웹캠 위치가 주도할 때만 적용한다. 출발/undock/AMCL 준비 조건, 필수 ROI 이벤트, OAK-D 우선순위, 근거리 추종 및 기존 재탐색 알고리즘은 유지한다. 단, 첫 접근을 승인하기도 전에 관측을 잃으면 미검증 마지막 위치로 이동하지 않는다.
- 현재 위치 방향 기준 0°, ±30°, ±60°, ±90°, ±120°, ±150°, 180°의 12개 후보. 실기 반경 0.9m 고정(확장 없음), 더미 이격 0.65m, 작은 각도 우선 및 같은 각도에서 더미 이격이 큰 후보 우선.
- 상대 ROS 토픽 `global_costmap/costmap` (실기 `/robot2/global_costmap/costmap`, OccupancyGrid, Reliable/Transient Local, 기존 1Hz full costmap)을 사용한다. 2.5초 이내 stamp 및 수신 시각이 필요하다. unknown/지도 밖/점유 셀은 거부한다.
- 후보 중심은 비용 99 이상 금지, 반경 0.21m의 보수적 원형 footprint(기존 0.189m + 여유)와 겹치는 lethal(100)/unknown 셀을 거부한다. 후보→RC카 직선은 grid supercover로 lethal/unknown 차단을 확인한다. inflation만으로 시야를 차단하지 않는다.
- 별도 ComputePathToPose ActionClient(`compute_path_to_pose`, GridBased, 현재 로봇 자세 사용)로 순서대로 경로를 검증한다. Navigator의 이동/회전 액션 상태를 공유하지 않는다. 2초 초과 응답은 폐기/취소하며 이전 요청 종료 전 중복 발행하지 않는다. 응답이 계속 유실되면 웹캠 접근은 중단 상태로 유지된다.
- 경로 성공, map frame, 유한 좌표, 시작점 0.3m 이내, 종점 후보점 0.10m 이내(NavFn 허용 오차 0.5m로 인한 먼 대체 종점 거부), 종점 footprint/LOS, 경로상 unknown/99 이상 셀, RC카 및 더미 중심에 대한 최소 이격을 검사한다. 낮은 RC카가 LiDAR에 잡히지 않을 수 있어 RC카 반경 0.20m, 더미 반경 0.15m 가정과 footprint 합을 경로 이격에 사용한다. 최초 통과 후보를 선택(전체 후보 중 최단 경로 보장 아님).
- 승인된 목표는 기존 0.3m 갱신 기준을 RC카 관측 위치 변화에 적용하여 유지한다. 더 크게 이동하거나 목표 footprint/LOS/더미 조건이 변경되면 이전 목표 취소 후 새 후보 검사, 최소 목표 갱신 주기 0.5초 유지. 계획 중 대상 이동이 기준을 넘으면 이전 결과를 버린다. 0.9m는 후보 생성 시점의 반경이며 관측/제어 지연과 기존 갱신 기준으로 실제 정지 거리가 정확히 0.9m인 것은 아니다.
- 모든 후보 실패/Costmap 유실/경로 실패 시 새 NavigateToPose를 보내지 않고 재평가한다. Nav2는 실제 NavigateToPose 주행 중 자체적으로 경로를 다시 계획한다. 이 사전 검사는 안전 인증 또는 실제 경로의 고정/보장을 의미하지 않는다.
- 오프라인 테스트 `python3 -m unittest discover -s tests`. ROS Jazzy 빌드 및 실기/시뮬 검증은 별도 필요. 현장에서는 RViz global costmap 및 첫 목표, planner 응답과 실제 정지 거리/더미 잔류를 확인한다.
