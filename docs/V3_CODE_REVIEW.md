# V3 코드 리뷰 — 기능 보존 리팩터링

기준: feat/v3-following-enhancement, commit 65c3e465871f605a258bdc241ecbe7492fd7e168.
이번 변경은 설계/동작 변경이 아니라 계산 중복 제거와 리뷰용 설명 추가이다.

## 1. 기능별 코드 읽는 순서

| 코드 | 리뷰 포인트 |
|---|---|
| rc_bringup/launch/system.launch.py | 환경과 외부 발행자 확인, Localization 시작, Follower의 undock/초기 pose 후 Nav2 지연 실행 |
| rc_mini_v3/rc_mini_v3/remote_webcam_graph.py | 각 외부 웹캠 토픽의 발행자 수, 메시지 종류 및 QoS 검증. 데이터 내용/실물 안전을 인증하지 않음 |
| rc_mini_v3/rc_mini_v3/auto_readiness.py | lifecycle, AMCL, TF, 센서 최신성, 속도 경로와 출발 조건 |
| rc_mini_v3/rc_mini_v3/rc_follower_node.py | run → on_rgbd/detect_oakd → car_xy → approach → face_oakd_pixel/search → cancel_goal |
| rc_mini_v3/rc_mini_v3/helpers.py | depth 단위 변환, ROI 중앙값, 3D 역투영, 정지거리 및 탐색 계산 |
| rc_mini_v3/rc_mini_v3/first_approach.py | Grid → candidates → valid_goal → PlannerProbe → valid_path; 승인된 초기 접근 목표만 사용 |
| rc_mini_v3/rc_mini_v3/dummy_costmap_node.py | 외부 dummy_point → TTL 적용 → 중심/반경 점 → PointCloud2 |

위 경로의 상위 디렉터리는 src/이다. 팀원 웹캠 PC의 실제 기존 WS 코드는 이번 변경 대상이 아니다.

## 2. 지정된 원본 패키지 레퍼런스 대조

출처: [Google Drive 원본 패키지 모음](https://drive.google.com/drive/folders/1aITBA0cYUhEiBf6iJd0-fwyAJ4S5Sbzg).
강의 예제와 구분하여 사용자가 지정한 아카이브의 실제 소스를 비교하였다.

| 아카이브 및 소스 | 비교 결과 / 적용 방향 |
|---|---|
| turtlebot4-jazzy.zip — turtlebot4_navigation/turtlebot4_navigation/turtlebot4_navigator.py | 통합 브랜치 vendor 파일과 byte 단위 동일. 공식 TurtleBot4Navigator를 이미 사용하므로 재작성/복사 불필요. |
| turtlebot4-jazzy.zip — turtlebot4_navigation/launch/localization.launch.py | 통합 브랜치와 byte 단위 동일. 기존 AMCL/map server 호출 유지. |
| turtlebot4_desktop-jazzy.zip — turtlebot4_viz/launch/view_navigation.launch.py | 통합 브랜치와 byte 단위 동일. 기존 RViz 호출 유지. |
| turtlebot4-jazzy.zip — turtlebot4_navigation/launch/nav2.launch.py | 팀 버전은 autostart 전달 및 로컬 navigation_launch.py 사용을 추가. 원본으로 복원하면 지연 시작 계약이 깨지므로 보존. |
| turtlebot4-jazzy.zip — turtlebot4_navigation/config/nav2.yaml | 원본 MPPI와 팀 DWB 구성, 속도 제한, 목표 허용오차, 외부 더미 obstacle source, 회전 제한 및 lifecycle bond_timeout이 다름. 검증된 팀 설정 보존. |
| navigation2-main.zip — nav2_simple_commander/nav2_simple_commander/robot_navigator.py | getPath, getGlobalCostmap, lifecycleStartup, followObjectByTopic 확인. 이미 사용하는 공식 액션/API 유지. main 스냅샷의 패키지 버전 1.5.0을 Jazzy 설치 버전으로 가정하지 않음. |
| navigation2-main.zip — nav2_simple_commander/nav2_simple_commander/costmap_2d.py | PyCostmap2D는 nav2_msgs/Costmap의 uint8 비용과 metadata를 사용. V3는 nav_msgs/OccupancyGrid의 -1/0~100 비용 및 회전 원점 검사 사용. 직접 대체하지 않음. |
| navigation2-main.zip — nav2_bringup/launch/navigation_launch.py | 팀 wrapper와 다른 버전. main에는 following_server 등 추가 구성 존재. 통째로 교체하지 않음. |
| turtlebot4_tutorials-jazzy.zip — turtlebot4_python_tutorials/turtlebot4_python_tutorials/nav_to_pose.py | 공식 Navigator 사용 예제. 초기 pose 및 undock 순서가 V3와 다르며 V3 출발/준비 상태 검사 없음. 기존 실행 순서 유지. |
| turtlebot4_robot-jazzy.zip — turtlebot4_bringup/launch/oakd.launch.py | 로봇에서 DepthAI 카메라 드라이버를 component로 실행. PC의 OAK-D 구독/YOLO 로직으로 교체하는 코드가 아니므로 유지. |
| depthai-ros-humble.zip — depthai_ros_driver/config/rgbd.yaml, launch/rgbd_pcl.launch.py | RGB-D 및 PointCloud 구성 참조. Humble 드라이버를 Jazzy 실물에 덮어쓰거나 기존 거리 보정과 YOLO 인식을 대체하지 않음. |

### 공식 API로 대체하지 않는 이유

- BasicNavigator.getPath()와 getGlobalCostmap()는 서비스/액션 응답을 기다린다. getPath()는 Navigator 내부의 goal_handle/result_future도 변경한다. V3 최초 접근과 동시 관측, 만료, 취소 및 결과 무효화 정책을 유지하려면 별도 비동기 PlannerProbe가 필요하다.
- BasicNavigator.lifecycleStartup()는 발견한 lifecycle manager에 STARTUP을 요청한다. V3는 undock, DDS 조회 응답, 초기 pose, 단일 STARTUP과 실행 상태 확인을 분리한다. 기존 실패/복구 정책을 삭제하지 않는다.
- main의 FollowObject는 별도 action과 following_server가 필요하다. 현재 Jazzy 환경에서 지원 여부 및 동작 동등성이 검증되지 않았으며 기존 웹캠/OAK-D 전환, 정지거리 및 상실 탐색 정책을 자동으로 보존하지 않는다.
- 지정 아카이브 중 simulator/setup/hardware/rplidar 및 Galactic examples는 해당 PC의 실기 추종 실행 코드를 대체하는 대상이 아니므로 상세 비교에서 제외했다.

현행 코드가 원본 API를 이미 활용하고 있으므로 원본 파일이나 드라이버를 추가 복사하지 않는다. 기존 ROI 중앙값, 거리 보정, 좌표 검증과 추종 정책을 보존하면서 중복 산술과 설명을 개선하는 방향을 선택했다.

## 3. 최적화와 동일성

- depth_to_metres: 기존 float32 변환과 16UC1 mm→m 연산을 같은 순서로 실행. 32FC1 및 기타 인코딩의 종전 처리도 유지.
- box_depth_m: boolean indexing으로 생성한 독립 임시 배열을 median의 overwrite_input 옵션으로 재사용. 입력 영상 및 ROI 카운트/비율은 변경하지 않음.
- Grid: 스냅샷 원점의 sin/cos, 원 검사 반경 제곱과 행 범위를 재사용하고 중심 셀의 중복 map 변환 제거. unknown/inscribed/lethal 기준 및 후보 순서 불변.
- free_cell: 같은 원점 sin/cos를 중복 계산하지 않음.
- 더미 PointCloud2: 고정된 8방향 sin/cos만 미리 계산. 좌표/순서/TTL/발행 주기/메시지 형식 유지.

최적화는 NumPy 임시 메모리와 반복 산술을 대상으로 한다. 실물 GPU 추론 프레임률 또는 전체 주행 성능 향상 수치를 보장하지 않는다.

## 4. 변경하지 않은 계약

외부 웹캠의 PointStamped, String 출발 이벤트, 더미 좌표, namespace, QoS, 지도/모델, 파라미터, 최초 접근 후보 정책, OAK-D 우선순위, 추종/상실/탐색/정상 종료 정책, mission.sh, Nav2 액션 및 collision_monitor 속도 경로를 유지한다.

## 5. 검증

전체 저장소에서 다음을 실행한다.

```bash
python3 scripts/check_integrated_baseline.py
python3 scripts/check_interfaces.py
python3 -m unittest discover -s tests -v
PYTHONPATH=src/rc_mini_v3 python3 -m pytest src/rc_mini_v3/test -q
```

test_refactor_equivalence.py는 기존 수식과 단위 변환, ROI 중앙값, 회전 지도 footprint, 더미 방위의 동일성을 비교한다.
별도 현장 테스트에서 외부 웹캠 이벤트/좌표, 초기 위치, 접근, OAK-D 전환, 정지/재추종, 상실 탐색, 더미 장애물, 정상 종료를 검증 후 V3_TEST_RECORD.md에 기록한다.
정적/모의 시험은 실물 주행 및 정지 성능 인증이 아니다.

이번 리뷰 작업의 별도 파일 스냅샷에서는 변경 전 74개, 변경 후 79개 unittest가 모두 통과했다.
수정한 기존 파일 10개의 원본 Git blob은 기준 커밋과 일치함을 확인했다.
전체 원본 자산/IDL 검증과 pytest, ROS 빌드 및 실물 주행은 이 환경에서 완료하지 못했으므로 실제 저장소/현장에서 재검증한다.
