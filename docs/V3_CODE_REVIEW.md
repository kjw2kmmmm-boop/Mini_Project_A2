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

## 2. 최적화와 동일성

- depth_to_metres: 기존 float32 변환과 16UC1 mm→m 연산을 같은 순서로 실행. 32FC1 및 기타 인코딩의 종전 처리도 유지.
- box_depth_m: boolean indexing으로 생성한 독립 임시 배열을 median의 overwrite_input 옵션으로 재사용. 입력 영상 및 ROI 카운트/비율은 변경하지 않음.
- Grid: 스냅샷 원점의 sin/cos, 원 검사 반경 제곱과 행 범위를 재사용하고 중심 셀의 중복 map 변환 제거. unknown/inscribed/lethal 기준 및 후보 순서 불변.
- free_cell: 같은 원점 sin/cos를 중복 계산하지 않음.
- 더미 PointCloud2: 고정된 8방향 sin/cos만 미리 계산. 좌표/순서/TTL/발행 주기/메시지 형식 유지.

최적화는 NumPy 임시 메모리와 반복 산술을 대상으로 한다. 실물 GPU 추론 프레임률 또는 전체 주행 성능 향상 수치를 보장하지 않는다.

## 3. 변경하지 않은 계약

외부 웹캠의 PointStamped, String 출발 이벤트, 더미 좌표, namespace, QoS, 지도/모델, 파라미터, 최초 접근 후보 정책, OAK-D 우선순위, 추종/상실/탐색/정상 종료 정책, mission.sh, Nav2 액션 및 collision_monitor 속도 경로를 유지한다.

## 4. 검증

외부 원본 패키지 또는 드라이버를 적용하지 않는다. 기존 V3 계산과 인터페이스만 사용한다.

전체 저장소에서 Python 3.12 환경으로 다음을 실행한다.

```bash
python3 -m pip install numpy pytest
python3 scripts/check_integrated_baseline.py
python3 scripts/check_interfaces.py
python3 -m unittest discover -s tests -v
PYTHONPATH=src/rc_mini_v3 python3 -m pytest src/rc_mini_v3/test -q
```

test_refactor_equivalence.py는 기존 수식과 단위 변환, ROI 중앙값, 회전 지도 footprint, 더미 방위의 동일성을 비교한다.
별도 현장 테스트에서 외부 웹캠 이벤트/좌표, 초기 위치, 접근, OAK-D 전환, 정지/재추종, 상실 탐색, 더미 장애물, 정상 종료를 검증 후 V3_TEST_RECORD.md에 기록한다.
정적/모의 시험은 실물 주행 및 정지 성능 인증이 아니다.

CI는 NumPy와 pytest를 단위 시험 전에 설치한다. 기존에 변경된 6개 파일의 승인 해시와 이번에 수정한 파일의 해시를 명시적으로 갱신하며 원본 manifest 및 검증 규칙 자체는 보존한다.
