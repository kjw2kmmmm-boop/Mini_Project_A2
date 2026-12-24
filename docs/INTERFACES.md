# ROS 2 통신 계약 v0.3 (검토용)

기준: src/rc_interfaces의 IDL, docs/contracts.json의 기계 판독 규격. PC 중심 배치이며
실제 TurtleBot4 namespace, 원본 토픽, QoS, 주기, 명령 타입은 장비에서 조사 후 remap/adapter로 적용한다.

## 1. 프로젝트 엔드포인트
| 종류 | 논리 이름 | 타입 | 방향 |
|---|---|---|---|
| Topic | /rc_car/global_goal | rc_interfaces/msg/TargetMap | webcam → 관제 |
| Service | /rc_car/vision/observe_local | rc_interfaces/srv/ObserveLocal | 관제 ↔ OAK-D 비전 |
| Service | /rc_car/navigation/compute_approach | rc_interfaces/srv/ComputeApproach | 관제 ↔ 주행 접근 계산 |
| Action | /navigate_to_pose | nav2_msgs/action/NavigateToPose | 관제 ↔ Nav2 (GLOBAL, PRECISE 순차 요청) |
| Topic | /rc_car/control/status | rc_interfaces/msg/MissionStatus | 관제 → 모니터 |
| Topic | /rc_car/control/permit | rc_interfaces/msg/MotionPermit | 관제 → 안전 gate |
| Topic | /rc_car/cmd_vel/nav | geometry_msgs/msg/TwistStamped | Nav2 후보 → gate |
| Topic | /cmd_vel | geometry_msgs/msg/TwistStamped | 최종 안전 출력 → 로봇 (실제 namespace/type 확인) |
| Service | /rc_car/start | std_srvs/srv/Trigger | 작업자 ↔ 관제 |
| Service | /rc_car/stop | std_srvs/srv/Trigger | 작업자 ↔ 관제 |
| Service | /rc_car/reset | std_srvs/srv/Trigger | 작업자 ↔ 관제 |

통합 fake/contract 구현은 /rc_car/fake/start·stop·reset·status, /rc_car/fake/global_goal,
 /rc_car/fake/vision/observe_local, /rc_car/fake/navigation/compute_approach를 제공한다.
서비스·비전 어댑터는 실패/무효만 반환하며 실제 제어권은 항상 STOP이다.

### 외부 웹캠 — SLAM map 직접 교정
독립 실행 `webcam_yolo_node`는 USB RGB의 RC Car 검출과 4점 Homography로 map XY(m, z=0)를 계산한다. /rc_vision/rc_car_point, /rc_vision/dummy_point, /rc_vision/target_point는 교정 승인 이후만 발행하는 PointStamped(frame_id=map) 진단 출력이다.
/rc_car/global_goal의 TargetMap은 기존 IDL/Topic/QoS를 유지한다. detected/confidence는 검출 상태, position_valid는 승인된 지도 교정·유효 투영·단일 RC Car 검출을 충족할 때만 true이다. 실패/미승인 시 위치는 무효이며 position=(0,0,0). 진단 점은 관제 이동 입력이 아니다. real/sim 및 실제 제어권 허가는 활성화하지 않는다.
USB 프레임 stamp는 호스트 수신 시각이다. 실제 지도 좌표 이용 전 하드웨어 촬영 시각/ROS 시간 일치도와 지도/교정 정확도 검증이 필요하다. 상세 [웹캠 지도 교정 안내](WEBCAM_MAP.md).

## 1.1 Phase 1 추가 연동 계획 (기존 IDL 유지)
- Detection Alert / System Monitor: Topic `/rc_car/global_goal`의 detected/position_valid/confidence/stamp 및 `/rc_car/control/status`의 상태·오류·허가를 구독하는 소비자. 탐지 알림과 유효한 이동 좌표, 실제 이동 허가를 서로 구분한다. 작업자 명령은 기존 `/rc_car/start`, `/rc_car/stop`, `/rc_car/reset`을 사용한다. 구현 예정이며 fake 네임스페이스에서는 mock/읽기 전용으로 검증한다.
- Dock/Undock 및 초기화: 장비에서 제공하는 표준 Action과 상태 피드백을 조사해 관제에 연동한다. FQN/type/QoS와 실제 제어권·안전 경로는 장비 확인 및 공통 PR 승인 전 미확정(현재 NAV/STOP 계약으로 전용 도킹 동작을 허가하지 않는다).
- Phase 2 Tracking & Approach는 현재 IDL에 추가하지 않는다. 추종 방식, 목표 갱신, 객체 상실, 정지 및 단일 안전 출력 경로를 승인한 후 별도 공통 계약 PR로 변경한다.

## 2. 장치 간 ROS 2 표준 센서 계약
아래는 의미와 타입이다. 표준 이름 예시는 조사 시작점이며 실물 FQN이 아니다.
| 입력 | 타입 | 생산 → 소비 | 시각/좌표 |
|---|---|---|---|
| 외부 RGB | USB 프레임 (실제) / sensor_msgs/msg/Image (격리 템플릿) | PC USB → webcam_yolo_node / mock driver → webcam_node | 호스트 수신 stamp (USB) / 입력 stamp (ROS) |
| OAK-D RGB | sensor_msgs/msg/Image | TurtleBot4 → PC oakd_node | 촬영 stamp |
| RGB 정렬 Depth | sensor_msgs/msg/Image | TurtleBot4 → PC oakd_node | 대응 RGB stamp/pixel |
| OAK-D CameraInfo | sensor_msgs/msg/CameraInfo | TurtleBot4 → PC oakd_node | intrinsics / optical frame |
| LiDAR (예: scan) | sensor_msgs/msg/LaserScan | TurtleBot4 → SLAM/AMCL/Nav2 | LiDAR frame |
| Odometry (예: odom) | nav_msgs/msg/Odometry | TurtleBot4 → AMCL/Nav2/정지 확인 | odom → base_link |
| TF, TF static | tf2_msgs/msg/TFMessage | 로봇 및 위치 추정 → 전 모듈 | map → odom → base_link → camera |
| 로봇 안전/정지 피드백 | 실물 드라이버 확인 | TurtleBot4 → 관제/안전 | 최신 실제 증거 |

프로젝트 관측/상태/permit/속도 후보 Topic: RELIABLE, VOLATILE, KEEP_LAST depth=5.
센서 구독은 실제 offered QoS와 호환되도록 설정한다 (Image/LaserScan은 센서 프로파일 우선 확인).
ROS 시간 통일·시각 동기, use_sim_time은 환경에 맞춤. stamp는 실제 관측/생성 시각이며 절대 최신 시각으로 덮어쓰지 않는다.
미래/만료 stamp, 값 NaN/Inf, frame 오류, 통신 이상은 무효. watchdog은 별도 monotonic 수신 시간도 검사한다.
거리 m, 각도 rad, 선속도 m/s, 각속도 rad/s, 시간 s, confidence 0~1.
관측·permit·속도 후보 주기 및 timeout은 실제 네트워크/안전 시험으로 확정한다.

## 3. TargetMap
- header.stamp = 실제 촬영 시각, frame_id=map; detected, position_valid, confidence, position.
- position은 RC Car의 합의된 바닥 대표점(m), 평면 z=0. 캘리브레이션 및 map 정합 후 finite 값만 유효.
- detected && position_valid && confidence 승인 범위 && 신선한 stamp일 때만 사용.
- 미검출/교정 실패 시 valid=false. (0,0,0) 역시 valid bit 없이는 사용하지 않는다. SLAM 지도 또는 승인된 지도 교정이 없으면 detected=true라도 position_valid=false이며 이동 불가.
- 1차 목표는 승인 시점의 관측을 고정한다. 주행 중 새 관측으로 계속 목표를 바꾸지 않는다.

## 4. ObserveLocal / TargetRelative
관제는 STOP_GLOBAL의 실제 정지 확인 후 ACQUIRE, STOP_PRECISE(또는 2차 이동 생략 시 정지 유지) 후 VERIFY를 요청한다.
Request: mission_id, phase (ACQUIRE 또는 VERIFY), not_before (정지 확인 이후의 최소 ROS 시각).
Response: 요청 mission_id/phase echo, success, TargetRelative target, error_code, message.
- ACQUIRE와 VERIFY는 서로 다른 새 관측이다. 촬영 stamp >= not_before, VERIFY는 이전 관측보다 새로워야 한다.
- RGB + 정렬 depth + CameraInfo + 관측 시각 TF를 동기 검증한다. 요청 전 오래된 이미지·같은 결과 재사용 금지.
- TargetRelative.header는 관측 stamp, frame_id=base_link. detected, distance_valid, confidence,
  bearing_rad(정면 +X, 왼쪽 +, 오른쪽 -, [-pi, pi]), distance_m(기준 원점→대표점 수평거리, >0).
- success=true라도 유효 플래그, 시간, frame, finite, confidence, 요청 식별자, timeout을 관제가 재검증한다.
- 미검출/잘못된 depth/TF/timeout은 success=false, valid=false, 명확한 error_code. 유효 거리 없이 이동 금지.
- PC에서 필요 시 1회 처리한다. 서비스 응답 대기에는 timeout을 사용하고 늦은 응답은 폐기한다.
- ACQUIRE 상대 위치를 관측 시각 map←base_link TF로 변환하여 TargetMap snapshot을 구성한다.
- VERIFY는 승인된 안전거리 + 목표거리 오차 + 정면 방향 오차 + 실제 정지까지 검증한다.
- 현재 구현은 RGB stamp만 기억하고 유효한 요청도 UNIMPLEMENTED를 반환한다(잘못된 요청·오래된 RGB는 별도 오류).

## 5. ComputeApproach
Request: mission_id, phase (GLOBAL/PRECISE), TargetMap target, geometry_msgs/PoseStamped robot_pose(map), approach_offset_m.
Response: success, geometry_msgs/PoseStamped approach_pose, error_code, message.
- 두 단계 모두 target은 지도 frame의 검증된 고정 snapshot. RC Car 좌표 자체를 목표로 쓰지 않는다.
- 관측 시각 기반 객체좌표, 최신 로봇 pose, 승인된 단계별 이격거리로 후보를 구한다.
- Costmap/footprint/장애물/경로 도달 가능성·quaternion·TF와 유효 범위 검증 후 success=true.
- 이미 목표 허용 범위에 있는 경우 관제가 정지·VERIFY로 분기한다. 너무 가까운 상태에서 자동 후진 금지.
- 후보 계산 helper는 기하학만 제공. TF/Costmap 미검증 또는 후보 없음은 실패. 현재 템플릿은 UNIMPLEMENTED.

## 6. NavigateToPose Action
관제가 유일한 Goal lifecycle owner. GLOBAL/PRECISE 각각 별도의 goal/motion_id를 사용한다.
PLAN_*: 검증 자세에 대해 Goal 요청 후 수락 확인; 수락 전에는 permit 비활성.
NAV_*: 승인된 goal에 대해 진행상태/Action Result, 안전 lease, timeout 감시.
STOP_*: Action 종결/취소 확인, permit 철회, 오래된 velocity 후보 폐기 및 물리 정지 확인.
두 Goal은 겹치지 않는다. 1차 Action 성공만으로 로봇이 정지했다고 판단하지 않는다.
실패/ABORTED/CANCELED/거절/timeout은 STOPPED, 취소 및 정지. 이전 goal 결과는 무시한다.

## 7. MissionStatus / MotionPermit / 단일 안전 경로
상태: CHECKING, READY, WAIT_EXTERNAL, PLAN_GLOBAL, NAV_GLOBAL, STOP_GLOBAL, ACQUIRE_LOCAL,
PLAN_PRECISE, NAV_PRECISE, STOP_PRECISE, VERIFY, DONE, STOPPED.
- MissionStatus: mission_id, motion_id, state, requested_mode, control_mode, target_detected,
  motion_allowed, error_code, message. 요청과 실제 gate 허가를 구별한다.
- MotionPermit: stamp, mission_id, motion_id(매 Goal 고유), mode=NAV/STOP, enabled.
  STOP에서는 enabled=false, motion_id는 비움. fake에서는 실제 허가/goal ID 없음.
- gate는 현재 mission/motion_id 일치 + 신선 lease + 후보/receipt age + 안전 상태 정상일 때만 NAV 허용.
  후보는 표준 TwistStamped로 ID가 없으므로 전환 시 큐 폐기/이전 Goal 종결/정지 확인,
  새 허가 epoch 이전 stamp 거부가 필수다. 만료·STOP·TF/센서/통신 이상 시 zero/차단.
- 안전 경로: /rc_car/cmd_vel/nav → gate → collision monitoring/watchdog → 실제 /cmd_vel.
  PC 통신 유실 시에도 로봇 측 command timeout과 독립 물리 정지 수단 작동을 검증해야 한다.
- 실제 gate/permit producer/정지 확인은 미구현. 현장 승인 없이 속도 출력 금지.
  ROS 계약은 안전 인증된 절차나 물리 E-stop을 대체하지 않는다.

## 8. 오류 코드 / 버전
성공은 빈 오류 문자열. 실패는 아래 코드와 사람이 이해할 message.
INVALID_INPUT, INVALID_FRAME, STALE_DATA, CALIBRATION_MISSING, TF_UNAVAILABLE, NO_SAFE_APPROACH,
NAV_REJECTED, NAV_FAILED, TARGET_LOST, RANGE_INVALID, TIMEOUT, CANCELLED, STOP_REQUESTED,
CONTROL_LOST, UNIMPLEMENTED, INTERNAL_ERROR, VERIFY_FAILED.
RESET은 STOP 래치 해제 요청이며 사전 점검 전 이동 허가가 아니다.

v0.2와 호환되지 않는다(ObserveLocal 추가, ComputeApproach.phase, motion_id 추가, 추종 Action 삭제).
모든 생산자/소비자가 동일 SHA로 새 overlay 재빌드 후 시험한다.
