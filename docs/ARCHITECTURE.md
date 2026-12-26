# 시스템 구조 — PC 중심형 v0.3

> **레거시 2단계 접근용 계약 문서 (보존).** kim_integrated_ws의 실제 V3 실행에는 [통합 실행 가이드](../INTEGRATION.md)와 [V3 실기 구조](V3_RUNTIME.md)를 우선한다.


![System architecture](images/system_architecture.svg)

## 배치 및 책임
| 모듈 / 실행 위치 | 책임 |
|---|---|
| USER PC / rc_vision | webcam_yolo_node(USB→map 직접 교정), oakd node(정지 후 상대 인식) 분리. 모델은 PC에서 추론. 장치/입력 토픽과 모델/교정은 설정 |
| USER PC / rc_control | 미션/FSM, 요청·응답 및 Action 생명주기, stop barrier, permit, 최종 검증 |
| USER PC / System Monitor (예정) | TargetMap/MissionStatus 구독, 작업자 Trigger 요청; 직접 속도 명령 금지 |
| USER PC / rc_navigation | 두 단계 접근 후보 계산 및 Costmap 검증, 지도 생성/위치 추정/Nav2 설정 |
| USER PC / 안전 경로 | 단일 Nav2 후보 → permit/시간 검증 → collision monitoring → 실제 속도 명령 |
| TurtleBot4 / Raspberry Pi | ROS 2 센서 드라이버·네트워크·구동계 연결, 안전 상태/로봇 측 command timeout 검증 |
| TurtleBot4 / OAK-D, LiDAR, Create 3 | RGB-D, LaserScan, Odometry/TF, 실제 구동 |
| rc_interfaces / 공통 | msg/srv만 사용자 정의; 이동은 nav2_msgs 표준 Action |
| rc_bringup / USER PC | launch, namespace/remap, 설정/배치 선택 (실물 기능은 아직 비활성) |

## ROS 2 데이터 흐름
![ROS communication](images/ros_communication.svg)

- PC 내부: TargetMap → 관제, ObserveLocal 요청/결과, ComputeApproach 요청/결과, 동일 Nav2 Action을 순차 사용.
- Detection Alert/Monitor는 기존 TargetMap 및 MissionStatus를 활용하는 소비자로 계획한다. 별도 Topic/DB/UI 구현은 팀원 협의 후 결정한다.
- Wi-Fi/DDS: TurtleBot4 센서/상태/TF → PC, 최종 명령 → 로봇. 실제 FQN·QoS 및 Twist/TwistStamped는 조사 후 확정.
- OAK-D는 정지 후 필요한 RGB-D 샘플만 처리하는 것을 목표로 한다. 드라이버가 연속 발행한다면 압축·발행 주기/구독 제어를 검토한다. Nav2용 scan/odom/TF는 계속 공급해야 한다.
- Mapping 시 SLAM Toolbox로 지도 생성/저장. 운용 시 Map Server + AMCL + Nav2. map→odom TF 작성자를 중복 기동하지 않는다.
- 최종 cmd_vel은 하나의 승인된 경로만 허용. PC 명령이 끊겨도 로봇 측 timeout·독립 정지 수단이 실제 작동해야 한다.

## 모듈 적용 원칙
![Package structure](images/package_structure.svg)
PC에 기능을 집중하되 패키지는 장치와 독립적으로 분리한다. 향후 측정 결과에 따라 비전이나 Nav2를 로봇 측으로
이전할 수 있도록 공통 계약을 유지한다. OAK-D 내장 AI 가속은 이번 초기 통합에서 요구하지 않는다.

## 구현 상태
- 구현: 외부 웹캠 YOLO/pixel-to-map 독립 어댑터 후보(교정 승인 필요), 계약 v0.3 (유지), 순수 FSM/기하·유효성 helper, 독립 fail-closed 어댑터, 카메라별 설정/외부 웹캠 가중치 설치, fake/contract launch,
  정적·순수 테스트 및 격리 ROS smoke 코드.
- 미구현: 외부 웹캠 실제 교정 정확도 승인, OAK-D detector/동기 RGB-D/TF adapter, Costmap 기반 승인, 실제 관제 Action client, Detection Alert/Monitor, Dock/Undock 준비 처리,
  로봇 정지 확인·permit producer/gate/collision monitoring 및 실물/sim launch.
- 안전: fake/contract를 실제 데이터 기반 동작 검증으로 오인하지 않는다. 장비 연결·실제 움직임은 별도 승인과 실측 근거가 필요하다.
