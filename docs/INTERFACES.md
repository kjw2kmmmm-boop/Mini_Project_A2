# ROS 2 통신 계약 v0.5 draft

기존 메시지 IDL은 유지. 현 미션은 고정 2차 접근 대신 Nav2 목표 갱신. 표는 **목표 계약**, 실제 구현 범위는 아래와 [인계](FOLLOW_INTEGRATION.md)에서 구분한다.

| 종류 | 이름 | 타입 | 방향 |
|---|---|---|---|
| Topic | /rc_car/global_goal | rc_interfaces/msg/TargetMap | 웹캠 → 관제 |
| Topic | /rc_car/vision/oakd_target_map | rc_interfaces/msg/TargetMap | OAK-D → 관제 |
| Service | /rc_car/navigation/compute_approach | rc_interfaces/srv/ComputeApproach | 관제 ↔ 주행 (GLOBAL/FOLLOW) |
| Action | /navigate_to_pose | nav2_msgs/action/NavigateToPose | 관제 ↔ Nav2 |
| Action | /spin | nav2_msgs/action/Spin | 관제 ↔ Nav2 (재탐색) |
| Topic | /rc_car/control/status | rc_interfaces/msg/MissionStatus | 관제 → Monitor |
| Topic | /rc_car/control/permit | rc_interfaces/msg/MotionPermit | 관제 → gate |
| Topic | /rc_car/cmd_vel/nav | geometry_msgs/msg/TwistStamped | Nav2 → gate |
| Topic | /cmd_vel | geometry_msgs/msg/TwistStamped | 최종 안전 출력 → 로봇 |
| Service | /rc_car/start | std_srvs/srv/Trigger | 작업자 ↔ 관제 |
| Service | /rc_car/stop | std_srvs/srv/Trigger | 작업자 ↔ 관제 |
| Service | /rc_car/reset | std_srvs/srv/Trigger | 작업자 ↔ 관제 |

## 관측·시간
TargetMap: header.frame_id=map, header.stamp 원래 관측 시각(USB 웹캠은 host 수신), detected, position_valid, confidence ∈ [0,1], position(m, z=0). 유효 플래그와 finite, frame, freshness 재검증. 분리된 토픽으로 센서 구분; OAK-D RGB/정렬 depth/CameraInfo/관측 시각 TF가 승인되어야 position_valid=true. 외부 웹캠 [지도 보정](WEBCAM_MAP.md) 유지. 상대 좌표 메시지는 추종에서 필요하지 않음.
프로젝트 관측/상태/permit: RELIABLE VOLATILE KEEP_LAST 5; 센서 토픽은 offered QoS 확인(sensor_data). RGB compressed/raw와 depth 16UC1(mm)/32FC1(m) 구분. 실제 namespace/map/센서/시간 동기 확인. future/zero/stale stamp, NaN/Inf 무효. watchdog에는 monotonic receipt age도 필요.

## 관제와 Nav2
START 이후 웹캠 신선 관측을 고정하여 GLOBAL; Goal 종결 및 물리 정지 확인 후 FOLLOW. OAK-D 우선, 웹캠 fallback; 두 관측 모두 만료되면 기존 Goal 취소/정지 확인, 마지막 관측을 탐색용으로만 사용. 근거리 HOLD; 재개 hysteresis. 후보점은 RC카 좌표 자체가 아닌 이격 위치.
ComputeApproach target/robot_pose는 map, phase GLOBAL/FOLLOW, offset m. Costmap/footprint/도달 가능성/TF 검증 전 real success 금지. 현재 실제 서비스는 미구현.
관제만 Action lifecycle 소유: Goal 수락 후 NAV permit, 이전 Goal 취소/종결·실제 정지·후보 큐 폐기 후 교체. Spin 역시 같은 독점권. Nav2 실패/거절/timeout/통신 이상은 STOP 래치; 적절한 물리 안전 경로 전 실제 실행 금지.
MotionPermit stamp, mission_id, motion_id(매 Goal 고유), NAV/STOP, enabled; STOP은 enabled=false와 빈 motion_id. MissionStatus는 requested_mode와 control_mode/allowed 분리. 단일 최종 속도 발행 경로와 robot-side watchdog/물리 정지 검증이 선행. Dock/Undock 표준 Action 및 독립 안전 경로는 승인 필요.

## 격리 시험 및 호환
기존 `/rc_car/fake/vision/observe_local` ObserveLocal(ACQUIRE/VERIFY), TargetRelative 및 fake navigation template는 예전 IDL 호환 검사 전용. PRECISE는 현재 관제에서 요청하지 않음.
`follow_preview` 모드의 실제 엔드포인트는 /rc_car/fake/global_goal, /rc_car/fake/vision/oakd_target_map (TargetMap), /rc_car/fake/test/robot_pose (geometry_msgs/msg/PoseStamped), /rc_car/fake/test/nav_feedback (std_msgs/msg/String), /rc_car/fake/follow_intent (std_msgs/msg/String), /rc_car/fake/preview_compute_approach (ComputeApproach), /rc_car/fake/follow_candidate (PoseStamped), fake start/stop/reset/status. 후보 service는 합성 데이터 전용이고 Costmap 검증 없음; 실제 Action/permit/속도 미발행. JSON feedback은 합성 전용, 상세 [인계](FOLLOW_INTEGRATION.md).
오류 코드 및 IDL 필드 목록은 [JSON 계약](contracts.json). 실제 제어 경로와 fake를 혼합하지 않는다.
