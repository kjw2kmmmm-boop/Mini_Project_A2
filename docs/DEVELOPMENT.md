# 담당자별 모듈 개발 가이드 — v0.3

> **레거시 2단계 접근용 계약 문서 (보존).** kim_integrated_ws의 실제 V3 실행에는 [통합 실행 가이드](../INTEGRATION.md)와 [V3 실기 구조](V3_RUNTIME.md)를 우선한다.


이 브랜치는 기능 완성본이 아니라 독립 개발 및 인계 기준이다. 각 담당자의 검증된 알고리즘은 보존하고 공통 계약에 맞춘 어댑터만 연결한다.
모든 주 계산은 USER PC에서 실행한다. 로봇 내부의 기본 센서·통신·구동 드라이버는 유지한다.
각 기능은 독립 실행·단위 검증 가능해야 하며 실제 모델/교정/Costmap/제어는 팀원 구현 범위다.

| 담당 | Core / Node | 입력 및 출력 | 합격 근거 |
|---|---|---|---|
| 외부 비전 | webcam_yolo_node.py, webcam_map_contract.py, coordinate_transform.py | USB RGB → TargetMap(map) | 모델 검증, 기준점/교정 RMSE, invalid/stale |
| 로봇 비전 | detector.py, coordinate_transform.py, oakd_node.py | RGB-D/CameraInfo/TF → ObserveLocal의 TargetRelative | RGB-depth 정합, 거리/각도 오차, ACQUIRE와 VERIFY 새 관측 |
| 자율주행 | approach_goal.py, navigation_node.py, config/, maps/ | ComputeApproach GLOBAL/PRECISE → 검증 pose, Nav2 후보 | map/TF/Costmap/footprint, 도달·회피·최종 오차 |
| 관제/안전 | states.py, contracts.py, mission_fsm_node.py, velocity_mux_node.py | 관측·서비스·Action → 상태/permit | 순차 Goal, 실제 정지 barrier, ID/lease/timeout/최종 검증 |
| System Monitor (개발 예정) | 별도 모듈, 기존 ROS 계약 구독 | TargetMap/MissionStatus → 표시; Trigger → 작업자 요청 | 감지·유효성·미션·오류 구분, 직접 속도 발행 없음 |
| 통합 | rc_interfaces, rc_bringup, docs/tests | 동일 계약/환경 설정 | 단위→ROS mock→실물 승인 |
| 부가음 | turtlebot4_beep | 승인 namespace/상태 → audio | 안전 경로 비간섭 |

## 1. 단위 모듈 구현 규칙
![Modular workflow](images/module_workflow.svg)
- 알고리즘(Core)은 ROS 비의존 함수/클래스로 분리한다. Node는 pub/sub/Service/Action/메시지 변환을 담당한다.
- 현재 rc_vision의 webcam/oakd, rc_navigation의 접근 계산, rc_control의 FSM/안전 모듈 경계를 유지한다.
  하나의 거대 노드에 비전·제어·관제를 합치지 않는다.
- 필요하면 webcam_calibration.py, oakd_measurement.py, local_goal_transform.py, nav_client.py 같은 내부 모듈을 추가한다
  (파일명 예시, 현재 구현된 파일 아님). 다른 파트 내부 구현 직접 import 금지.
- 센서·모델/교정·지도·속도·거리·topic/namespace는 합의된 YAML/parameter로 관리한다.
- ROS 노드는 독립 console_script, package.xml/setup.py 의존성, 설치 경로/launch를 함께 관리한다.
- Core 단위 테스트 → LOCALHOST mock ROS 입출력 시험 → 계약 검사 → 통합 PR, 실기능 근거 별도.

## 2. 외부 비전 (PC)
- 실제 USB RGB를 USER PC에서 받고 팀원 YOLO가 RC Car를 찾는다. 격리 이미지 템플릿은 별도 유지한다.
- 바닥 대표점과 calibration으로 실제 map 좌표 변환; TargetMap에서 stamp, frame, valid flag를 보존.
- 외부 웹캠 기존 가중치는 `weights/webcam/yolo8n_best.pt`로 제공한다. `config/webcam_params.yaml`의 `model_weights`는 설치된 package share 기준 상대경로이다. YOLO 추론 코드는 포함하되 대표점/클래스/교정 정확도는 팀원 검증 대상이며 격리 템플릿은 검출하지 않는다.
- 실제 비전은 OpenCV `VideoCapture`로 직접 USB 입력을 받으며 카메라 ID는 설정한다. `webcam_node.py`의 ROS 이미지 입력은 격리 계약 시험 전용이다.
- `webcam_yolo_node.py`는 별도 [SLAM 지도 교정 시험](WEBCAM_MAP.md)으로 실행한다. `coordinate_transform.pixel_to_map`과 교정 파일 검증 helper를 사용한다. 승인 전에는 무효 TargetMap, 승인 후에는 유효 지도 관측만 발행한다.
- 실제 모델 선택/Confidence/해상도/CPU-GPU는 검출 성능·처리 시간 검증 후 확정한다. 초기 설정 0.8/640/cpu를 실측 승인값으로 간주하지 않는다.
```bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 run rc_vision webcam_node --ros-args -p image_topic:=/rc_car/fake/test/webcam_rgb
```

## 3. 로봇 자체 카메라 비전 (PC 추론)
- Raspberry Pi OAK-D 드라이버의 RGB + 대응 Depth + CameraInfo를 PC로 받는다.
- 실제 요청 ACQUIRE/VERIFY에 맞는 새 동기 프레임과 TF로 bearing/distance를 계산한다.
- `config/oakd_params.yaml`에 모델·입력 토픽을 별도로 선언했다. 빈 경로와 -1/0은 미확정 표시이며 사용 불가. 외부 웹캠 가중치를 자동으로 선택하지 않는다.
- 카메라 축과 base_link 축 차이를 명시하고 카메라 중심이 아닌 base_link 기준 거리로 통일.
- 현재 oakd_node는 RGB stamp만 기억하며 ObserveLocal 서비스에서 실패 반환. 동기화/모델/교정은 미구현.
```bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 run rc_vision oakd_node --ros-args -p image_topic:=/rc_car/fake/test/oakd_rgb
```
실제 영상은 계속 전송할 필요가 있는지 시험하고 정지 구간에 맞춰 사용한다. OAK-D 가속 전환은 2차 최적화.

## 4. 자율주행 (PC)
- SLAM은 지도 생성/저장 단계에서 실행한다. 운용은 기본 지도 robot2_map_v2, AMCL, Nav2를 권장. 실제 localization 설정에는 [실물 환경 프로필](REAL_ROBOT_ENV.md)의 MAP_PATH를 전달한다.
- 접근점 기하는 후보 생성만 제공한다. relative_to_map_xy는 시간 정합된 TF-derived pose를 받은 순수 helper.
- 실제 ComputeApproach 담당자는 Costmap/footprint/도달 가능성과 안전한 자세를 검증한 후 success 반환.
- Nav2 Action Client 생명주기는 관제 소유. 첫 Goal 종결 및 실제 정지 확인 후 둘째 Goal 수락.
- 최종 거리/각도 요구가 일반 Nav2로 충족 가능한지 실측하고 과도한 근접·후진 금지.
```bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 run rc_navigation navigation_node
```

## 5. 관제 및 통합 (PC)
- 상태 머신은 합성 이벤트를 사용한 fake만 제공한다. 실제 goal 수락/종결/stop 확인, observation 응답 검증,
  motion_id 생성, permit producer와 단일 gate, collision monitor는 별도 구현 필요.
- 순수 guard는 시간, confidence, frame/유한값, mission+motion ID 일치 여부 확인. 실제 인증/안전 대체 금지.
- motion 허가는 NAV_GLOBAL/NAV_PRECISE만; 실제 정지 확인 실패 또는 단계 실패 시 STOPPED.
- VERIFY에서는 신규 거리/방향 검증과 정지 확인, 실패 시 오류 정지. 자동 반복 이동 금지.
- `system.launch.py mode:=fake`는 상태 시연, `mode:=contract`는 독립 어댑터만 시작. 둘 다 실물 미연결.
- real/sim은 별도 승인 후 구현. 공통 계약과 launch 변경은 보호 경로이고 통합 PR로 리뷰한다.

## 6. 팀원 검증/인수인계
- [개발 단계 및 요구사항](ROADMAP.md)의 개발 담당 및 인계 기준을 확인한다. Detection Alert, Monitor, Dock/Undock의 신규 알고리즘은 이 통합 기준에서 미리 구현하지 않는다.
- 담당자별 실행명령, 실제 topic/type/QoS/frame/주기/stamp, 모델 checksum, 교정 근거, 지도 기준, 테스트 결과를 기록.
- 기능별 테스트 파일을 작성한다 (예: test_webcam.py/test_oakd.py/test_navigation.py).
- PC CPU/RAM, 네트워크 지연/대역폭, 모델 처리 시간, Nav2 위치/방향 오차 및 stop 확인 지연을 측정.
- OAK-D 추론/SLAM/Nav2 동시 처리 성능이 부족하면 스트림 주기·경량 모델·장치 배치를 재검토.
- fake/계약 smoke 통과를 실제 비전·주행 성공으로 기록하지 않는다.
