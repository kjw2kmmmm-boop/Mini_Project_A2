# 팀원 V3 추종 기능 인계 (v0.5 draft)
기준: Mini_Project 7a8fc31699f1180c1aa5a83382d47d4e386e47b0, 입력 mini_project_v3_ws.zip (팀원 12/24 21:59 수정, source commit 미제공). 기존 통합 zip의 Git tree와 기준 commit 일치.

| V3 기능 | 새 모듈 | 상태 |
|---|---|---|
| best_box, depth 중앙값, pixel→camera | rc_vision/oakd_measurement.py | 원본 선택 이전 |
| RGB-D+YOLO+map TF | rc_vision/oakd_tracking_node.py | 읽기 전용 어댑터, 관측 stamp 사용, 정합 승인 전 무효 |
| 외부/OAK-D 우선순위, timeout, hysteresis, 목표 갱신, 상실 탐색 | rc_control/follow_policy.py | 순수 정책 + 단위 시험 |
| 접근 목표 기하 계산 | rc_navigation/approach_goal.py | 후보 계산 |
| 관제·주행 ROS 연동 | follow_preview_node / follow_candidate_node | 격리 synthetic feedback + 후보 service |
| goToPose/Spin/dock/undock | 실제 Action 연동 및 안전 gate | 미완료; preview는 직접 호출하지 않음 |

원본과 의도적으로 다른 점: 1차 완료 및 정지 후 OAK-D 전환, 작업자 START 필수, 실패/TF/안전 이상 래치, 관측 원본 stamp 사용, RGB-depth 일치 검사, CameraInfo 시각 검증, 자동 후진/근거리 회전·Ctrl+C 자동 도킹 제외. 탐색 후보 및 Spin intent는 실제 실행되지 않는다.

## OAK-D 독립 실행
팀 V3의 models/best.pt를 담당 PC 전용 경로에 둔다. 저장소에는 신규 가중치를 커밋하지 않는다; 기존 웹캠 가중치와 혼용 금지. vision 환경의 ultralytics, numpy, opencv, ROS cv_bridge/message_filters/tf2 필요. 모델/토픽 실제 조사 후 oakd_tracking.yaml 별도 복사하여 입력; alignment_approved 기본 false (승인 전 위치 무효). 보정식 0.832 × depth + 0.097, 0.75~2m에서 팀원 측정, raw depth 16UC1(mm)/32FC1(m), 2m 범위 제한. 웹캠 바닥 대표점과 OAK-D 박스 중심의 map XY 편차는 실제 교정 시험에서 확인. 시뮬레이션 보정은 별도 시험.
```bash
ros2 run rc_vision oakd_tracking_node --ros-args --params-file <승인된_설정.yaml>
```
이 노드는 관측만 발행하며 이동하지 않는다.

## 격리 ROS preview
실물과 분리한 ROS Domain, LOCALHOST에서 실행. fake와 동시에 실행하지 않는다.
```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch rc_bringup system.launch.py mode:=follow_preview
# 별도 터미널에서
ros2 service call /rc_car/fake/start std_srvs/srv/Trigger '{}'
ros2 topic echo /rc_car/fake/follow_intent
ros2 topic echo /rc_car/fake/follow_candidate
```
별도 테스트 publisher가 다음 입력을 제공해야 한다. pose와 feedback을 2초 이내 지속 갱신하고 시작 후 새 stamped 관측을 제공한다.
- /rc_car/fake/test/robot_pose: PoseStamped, map, 현재 stamp, 가상 robot XY
- /rc_car/fake/global_goal: TargetMap, map, 현재 stamp, detected/position_valid=true, confidence≥0.5, 가상 RC카 XY
- /rc_car/fake/vision/oakd_target_map: 동일 타입, 가상 OAK-D 관측
- /rc_car/fake/test/nav_feedback: String JSON 예시 {"global_done":false,"task_idle":true,"stopped":true,"safety_ok":true,"nav_failed":false}. 오직 합성 feedback이며 실제 안전 신호 아님. GLOBAL intent 발생 후 가상 이동 중에는 task_idle/stopped=false; 도착 후 global_done/task_idle/stopped=true 및 pose/관측 갱신.
- intent GLOBAL/FOLLOW/SEARCH_GOTO → fake preview ComputeApproach → PoseStamped 후보; SPIN/CANCEL/STOP은 진단 intent. 실제 robot motion_allowed=false.
- STOP 및 RESET은 fake Trigger. 두 센서 관측 중단 → 2초 후 탐색; 가상 feedback으로 완료 처리 → WAIT_REACQUIRE. 실제 시험 전 안전 승인 필수.

## 실행/검증 경계
팀원 V3 README는 빌드/9개 단위/분리 도메인 일부 확인만 보고. 현재 통합은 정적 검사 및 단위 시험 36개만 실행, ROS Jazzy 및 hardware/Gazebo 시험 미수행. 실물 launch 비활성 유지. 실제 Action client, Costmap 검증, 안전 gate, stop acknowledgement 및 도킹 복귀는 다음 PR에서 장비 검증과 함께 구현한다.
