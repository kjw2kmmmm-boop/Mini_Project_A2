# 담당자별 개발 가이드

통합 기준은 AGENTS.md와 INTERFACES.md다. 각 파트 알고리즘을 ROS wrapper에서 분리한다.
Vision/Navigation wrapper는 처음에는 fail-closed이며 실제 알고리즘 구현은 담당자의 작업이다.

| 담당 | 수정 범위 | 입력 | 출력 | 검증 |
|---|---|---|---|---|
| 외부 비전 | rc_vision/webcam_node.py, detector.py 및 외부 보정 | BGR 또는 기존 검출 결과 | TargetMap | 검출, 교정 기준점 오차, invalid/stale |
| 자체 비전 | rc_vision/oakd_node.py 및 OAK-D 알고리즘 | RGB+동기 depth+camera_info/TF | TargetRelative | 검출, 방향 부호, 거리 오차/유효성 |
| 자율주행 | rc_navigation/navigation_node.py, approach_goal.py, config/maps | ComputeApproach 요청 및 Nav2 설정 | 검증 접근 자세, Nav2 후보 속도 | map/TF, Costmap, Goal 도달 및 장애물 회피 |
| 추종 | rc_navigation/follower_node.py 및 추종 알고리즘 | FollowTarget goal, TargetRelative | Feedback/Result, 전용 속도 후보 | 목표거리, 상실, 취소, 좌우 방향 |
| 통합 | rc_control, rc_interfaces, rc_bringup, docs/tests | 각 파트 계약 | FSM/permit/단일 안전 경로 | stale/stop/lease/mode, fake/실기능 |
| 경고음 | turtlebot4_beep | 승인된 로봇 namespace 및 상태 | audio | namespace 확인, stop 경로 비간섭 |

## 단위 모듈 구현 규칙 (필수)

- **단일 책임**: 외부 웹캠 검출·교정, OAK-D 재탐지·거리 측정, 접근점 계산·Nav2 설정, 추종 제어, 미션 관제는 각 담당 모듈에 둔다. 하나의 큰 `main.py`/노드에 모든 기능을 넣지 않는다.
- **Core / ROS 어댑터 분리**: 기존 알고리즘은 가급적 ROS에 의존하지 않는 함수/클래스로 유지한다. Node는 센서 변환, 메시지 조립/검증, pub/sub, Service/Action 콜백만 담당한다. ROS를 켜지 않고 핵심 계산을 테스트할 수 있어야 한다.
- **현재 패키지 경계 유지**: `rc_vision`은 webcam/oakd 별도 실행점, `rc_navigation`은 navigation/follower 별도 실행점을 사용한다. 공유 helper가 필요한 경우 합의된 함수 계약으로 분리한다. 다른 담당자의 구현 직접 import 금지 및 공유 파일 수정 범위 사전 합의.
- **새 코드 배치 예시(제안)**: OAK-D 측정 로직이 커지면 `rc_vision/oakd_measurement.py`, 추종 계산 로직이 커지면 `rc_navigation/follow_controller.py` 같은 별도 내부 모듈을 추가하고 담당 Node에서 호출한다. 해당 예시 파일은 현재 제공되지 않으며 이름·세부 설계는 담당자가 정한다.
- **실행 및 설정**: 각 ROS 노드는 독립 실행 가능한 console_scripts와 필요한 YAML/ROS parameters를 갖는다. 모든 기능을 실행하는 shell/launch에 알고리즘을 넣지 않는다. `rc_bringup`은 검증된 노드·환경·remap 조합을 담당한다.
- **통신 경계**: 노드 간 데이터·명령은 `rc_interfaces` 및 계약된 표준 메시지를 사용한다. 관제가 Action 생명주기와 이동 허가를 관리한다. 추종/Nav2는 전용 후보 속도만 출력하며 비전은 속도 출력 금지.

### 기능별 검증 절차

| 검증 단계 | 담당자 작업 | 제출 근거 |
|---|---|---|
| Core 단위 | 정상 입력·경계값·무효 데이터·실패 조건을 독립 검증 | 담당 모듈별 단위 테스트 및 결과 |
| ROS 노드 단독 | LOCALHOST와 격리 namespace에서 mock 입력/응답을 사용 | 실행 명령, 실제 입력/출력 및 오류 로그 |
| 계약 | Topic/Service/Action 타입·QoS·frame·stamp·단위 비교 | 인터페이스 검사와 ROS 통신 시험 결과 |
| 통합 PR | 승인된 기준 SHA에서 담당 파일만 수정, 한 기능씩 통합 | Handoff, 변경 파일, PASS/FAIL/SKIP |

현재 `tests/test_fsm.py`와 `tests/test_contracts.py`는 공통 FSM·validator 및 접근 후보 기하, 계약을 검사한다. 실제 검출·교정·추종 알고리즘 단위 테스트와 실기능 검증은 팀원 구현 시 추가해야 한다. 테스트 파일은 기능별로 구분한다(예: `test_webcam.py`, `test_oakd.py`, `test_navigation.py`, `test_follower.py`; 예시이며 현재 존재하지 않음). Fake/무동작 템플릿 또는 ROS mock 성공은 실제 기능 성공으로 기록하지 않는다.

## 외부 비전
detector.detect(image) 예시는 기존 함수에 연결할 내부 슬롯이다. image는 구현자가 선택한 영상 표현;
ROS sensor_msgs/Image를 OpenCV BGR로 변환했다면 encoding과 변환 방법을 전달 문서에 명시한다.
Detection.confidence, center_u/v는 내부 결과며 직접 global_goal로 전송하지 않는다.
coordinate_transform.pixel_to_map에서 검증된 보정 설정을 사용한다. ROS wrapper에서 TargetMap 조립.
현재 webcam_node는 입력 토픽을 지정해야 기동하고 모든 관측을 invalid로 발행하는 안전 템플릿이다.
담당자는 입력을 연결하고 실패 응답, header 유지, finite 검사를 포함한 유효 결과 변환을 구현한다.
```bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 run rc_vision webcam_node --ros-args -p image_topic:=/test/image
```

## 자체 비전
oakd_node는 단일 이미지 입력에서 방향/거리 무효 메시지만 발행하는 기본 템플릿이다.
실제 구현 시 동기화 RGB/Depth/CameraInfo, 시간에 맞는 TF, 보정, 거리계산을 추가하고
base_link 기준 TargetRelative를 생성한다. 현재 dtype/토픽/Depth 존재 여부는 실제 환경에서 확인한다.
```bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 run rc_vision oakd_node --ros-args -p image_topic:=/test/image
```
템플릿은 기본 fake namespace이며 실제 계약으로 연결하려면 검토된 Launch의 remap/parameter와
별도 테스트가 필요하다. 두 노드 모두 구동 명령 없음. 기존 템플릿과 실제 공급자를 동시에 켜지 않는다.

## 자율주행
지도 생성(SLAM Toolbox), 위치추정(AMCL), Nav2 파라미터/Costmap은 주행 파트 소유.
geometry helper는 후보만 계산하므로 collision/footprint 검사 후 ComputeApproach success.
navigation_node는 격리 서비스에서 실패 반환만 하는 시작점. Nav2 Action Client는 관제가 소유.
```bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 run rc_navigation navigation_node
```

## 추종
follower_node는 격리 FollowTarget Action Server 틀. 현재 모든 Goal을 REJECT하며 속도 발행 없음.
실제 알고리즘을 붙일 때 Goal 검증, 최신 센서, Action feedback/cancel, timeout, 정지 확인과
전용 후보 속도 topic을 구현한다. 다른 Action의 Goal을 동시에 수락하지 않는다.
```bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 run rc_navigation follower_node
```

## 설정·패키징
기능 코드는 각 패키지 내부에, 이름 및 상호작용은 계약에, 설정은 YAML/ROS parameters에 둔다.
새 python 실행점은 setup.py console_scripts, 파일은 data_files, ROS 의존성은 package.xml 등록.
ROS 2에서는 동일 인터페이스 커밋으로 모든 PC 다시 빌드하고 overlay source 순서 확인.
모델/교정/지도 파일이 필요한 경우 전달 양식에 경로, checksum 또는 버전, 생성/획득 절차 작성.
