# 통신 계약 v0.2 (개발 기준 초안)

통합 담당자 승인 전에는 실물 사양이 아니다. IDL 정의는 src/rc_interfaces가 기준,
이 문서는 필드 의미와 생명주기, docs/contracts.json은 자동 검사 대상이다.
하드웨어 이름은 실제 환경에서 확인하고 Launch remap으로 연결한다.

## 엔드포인트
방향은 Goal/Request 및 Topic의 데이터 흐름이다. Action Result/Feedback은 반대 방향.

| 종류 | 이름(논리적 기준) | 타입 | 방향 |
|---|---|---|---|
| Topic | /rc_car/global_goal | rc_interfaces/msg/TargetMap | 외부 비전 -> 관제 |
| Topic | /rc_car/local_target | rc_interfaces/msg/TargetRelative | 자체 비전 -> 추종, 관제 |
| Topic | /rc_car/control/status | rc_interfaces/msg/MissionStatus | 관제 -> 모니터 |
| Topic | /rc_car/control/permit | rc_interfaces/msg/MotionPermit | 관제 -> 속도 gate |
| Topic | /rc_car/cmd_vel/nav | geometry_msgs/msg/TwistStamped | Nav2 속도 후보 -> gate |
| Topic | /rc_car/cmd_vel/follow | geometry_msgs/msg/TwistStamped | 추종 속도 후보 -> gate |
| Service | /rc_car/navigation/compute_approach | rc_interfaces/srv/ComputeApproach | 관제 -> 접근 자세 계산 |
| Action | /navigate_to_pose | nav2_msgs/action/NavigateToPose | 관제 -> Nav2 |
| Action | /rc_car/follow_target | rc_interfaces/action/FollowTarget | 관제 -> 추종 |
| Service | /rc_car/start | std_srvs/srv/Trigger | 작업자 -> 관제 |
| Service | /rc_car/stop | std_srvs/srv/Trigger | 작업자 -> 관제 |
| Service | /rc_car/reset | std_srvs/srv/Trigger | 작업자 -> 관제 |
| Topic | /cmd_vel (실제 로봇 namespace 적용) | geometry_msgs/msg/TwistStamped | 최종 안전 출력 -> 로봇 |

위는 목표 계약. 현재 실제 동작 가능한 것은 /rc_car/fake/start, stop, reset,
status와 격리된 템플릿/ROS 통신 검사뿐이다. 실제 Action client, 속도 gate 및 real/sim Launch는 미구현.

## QoS, 시간, 단위
- 프로젝트 관측/상태/permit/속도 후보 Topic: RELIABLE, VOLATILE, KEEP_LAST depth=5.
- 원본 카메라/LiDAR/odom의 실제 QoS는 topic info -v로 확인한다. 센서 구독은 제공자 QoS와 호환.
- raw 속도 토픽 타입은 실제 Jazzy TurtleBot4와 Nav2 설정을 확인한다; 필요 시 명시적 remap 및 adapter.
- 기준 시간: ROS clock 통일; Gazebo use_sim_time=true, 실물 false; 시각 동기 확인.
- header.stamp는 실제 관측 또는 속도 생성 시각. 과거 데이터를 최신 stamp로 덮어쓰기 금지.
- 수신 지연/시계 역행/미래 stamp는 무효. 동작 watchdog은 monotonic receipt clock도 별도로 사용.
- 거리 m, 각도 rad, 선속도 m/s, 각속도 rad/s, 시간 s, 신뢰도 0~1.
- 개발 초기값: 관측 10Hz 목표, 상태/permit 10Hz 목표, 속도 후보 10Hz 이상 목표.
  실제 rate/timeout/안전한 속도는 현장에서 측정·승인 후 확정한다.

## TargetMap
| 필드 | 의미 |
|---|---|
| header | 실제 영상 촬영 시각, frame_id=map |
| detected | RC Car 검출 여부 |
| position_valid | calibration + map 좌표 변환이 유효한지 |
| confidence | 검출 점수 (0~1); 미검출이면 0 |
| position | 바닥 기준 RC Car 대표점, m; 평면일 때 z=0 |
- 유효 조건: detected && position_valid, 유효 0~1 confidence, finite xyz, 최신 stamp, frame_id 정확.
- 미검출/교정 실패 시 valid=false, 값은 진단 전용; (0,0,0)도 유효 여부 없이 목표로 사용 금지.
- 특정 지점과 RMSE를 명시해 교정 검증. Pixel/mm/카메라 좌표를 직접 map 값으로 발행하지 않는다.
- 초기 MVP는 첫 안정 관측의 goal 1건만 승인. 주행 중 외부 관측 수신으로 goal을 무한 갱신하지 않는다.

## TargetRelative
| 필드 | 의미 |
|---|---|
| header | 대응 영상 관측 시각, frame_id=base_link |
| detected | RC Car 검출 및 방향 측정 가능 |
| distance_valid | 동기된 거리·TF 측정이 유효한지 |
| confidence | 검출 점수 (0~1) |
| bearing_rad | 로봇 정면 +X, 왼쪽 +, 오른쪽 -, [-pi, pi] |
| distance_m | base_link 원점에서 일관되게 정의한 RC Car 대표점까지 수평 거리(m), 0 이상 |
- depth와 RGB stamp/좌표를 대응시키고 TF를 관측 시각에 확인한다.
- detected=false, distance_valid=false, NaN, 낮은 신뢰도, 오래된 관측 -> 접근 금지.
- 로봇 중심 기준 거리와 전면 clearance는 다르다. 차량 크기/footprint/제동거리 검증 후 목표 거리 승인.
- 목표 거리 이하일 때 후진해서 오차 보상하지 않고 정지. 단독 카메라 거리만 쓰지 말고 최종 장애물 감시 유지.

## ComputeApproach
- Request: mission_id, TargetMap target snapshot, robot_pose(map), approach_offset_m.
- Response success=true인 경우만 접근 pose(map, normalized quaternion, finite) 사용.
- 계산 담당 rc_navigation은 검증된 Costmap/footprint 및 유효 TF를 사용한다. 단순 방향 계산 함수는 후보 생성일 뿐.
- RC Car 자체 위치를 그대로 NavigateToPose Goal으로 사용하지 않는다.
- 유효 후보 없음/TF 또는 Costmap 부재: success=false, error_code 필수. 관제는 이동하지 않는다.
- 현재 제공 템플릿은 UNIMPLEMENTED만 반환한다.

## NavigateToPose (표준 Nav2)
관제가 유일한 Goal lifecycle owner. rc_navigation은 지도/설정/ComputeApproach 제공.
Goal 수락 여부, feedback, SUCCEEDED/ABORTED/CANCELED/timeout을 확인한다.
Goal 종료 또는 취소 확인 및 실제 정지 확인 전 추종 permit 발행 금지.

## FollowTarget
- Goal: mission_id, target_distance_m. 유효 양수, 승인된 설정과 일치해야 수락.
- Feedback: target_detected, distance_valid, current_distance_m, bearing_rad, tracking_state.
  tracking_state는 ACQUIRING/FOLLOWING/LOST_HOLD/FINISHING.
- Result: success, error_code, message, final_distance_valid, final_distance_m.
  유효한 거리와 목표 도달 유지/정지 확인 전 success=true 금지.
- 추종 후보만 /rc_car/cmd_vel/follow에 발행한다. 직접 /cmd_vel 발행 금지.
- 대상/거리 무효면 즉시 zero 후보 + LOST_HOLD feedback. 관제가 허가 차단.
  재탐지되어도 신선·연속 유효 관측 및 관제 permit을 확인한 후 재개한다.
- 취소 시 후보 차단 및 zero, 종결 결과와 정지 확인. 오래된 goal/mission 결과는 무시한다.
- 현재 추종 템플릿은 모든 Goal을 거절한다.

## MissionStatus와 MotionPermit
- 상태: CHECKING, READY, WAIT_EXTERNAL, NAVIGATING, ACQUIRING, FOLLOWING, LOST_HOLD,
  FINISHING, DONE, STOPPED.
- MissionStatus: 요청 상태 및 control_mode 실제 허가(NAV/FOLLOW/STOP)를 구분한다.
  requested_mode는 FSM의 요청; motion_allowed는 실제 이동 허가로 해석한다.
- MotionPermit: stamp, mission_id, mode, enabled. 모드 NAV/FOLLOW/STOP.
  관제는 10Hz 개발 목표로 발행한다. gate는 enabled=true 및 mode/mission_id 일치, 신선 stamp와 receipt,
  신선한 후보 및 충돌감시 정상일 때만 해당 소스 사용. 그 외 zero/차단.
- gate는 permit 변경·만료·STOP·센서 이상·통신 중단에서 zero/차단하고 구동계 정지 확인이 필요.
- mode 전환은 기존 Action 종료/취소 -> 후보 폐기 -> 실제 정지 -> 새 mode 허가.
- 최종 /cmd_vel publisher는 단일 안전 경로만 허용한다. 미구현 gate 상태에서 real/sim 실행 금지.
- 이 소프트웨어 계약은 안전 인증된 비상정지나 독립 물리 정지 수단을 대체하지 않는다.

## 오류 코드
정상 성공은 빈 문자열. 실패는 명확한 코드와 사람용 message.
INVALID_INPUT, INVALID_FRAME, STALE_DATA, CALIBRATION_MISSING, TF_UNAVAILABLE,
NO_SAFE_APPROACH, NAV_REJECTED, NAV_FAILED, TARGET_LOST, RANGE_INVALID, TIMEOUT,
CANCELLED, STOP_REQUESTED, CONTROL_LOST, UNIMPLEMENTED, INTERNAL_ERROR.
FSM 내부 event는 별도 내부 이름이다; 실제 ROS 결과로 변환 시 위 코드에 매핑한다.
RESET은 STOP 래치 해제 요청이지 이동 허가가 아니다. 사전점검 재수행.

## 버전 규칙
IDL은 통합 담당자 승인 없는 수정 금지; 필드 추가/삭제/타입 변경 시 전체 생산자/소비자 재빌드,
contracts.json 및 문서/테스트 함께 변경. 팀원은 동일 기준 SHA에서 개발한다.
