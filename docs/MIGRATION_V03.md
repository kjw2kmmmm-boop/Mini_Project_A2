> 이전 v0.3의 역사 기록입니다. 현재 시나리오는 [V3 추종 통합](FOLLOW_INTEGRATION.md) 참조.

# 통합 변경 매핑 및 검증 기록

- 기준/참조: [Mini_Project_A2](https://github.com/kjw2kmmmm-boop/Mini_Project_A2/tree/Mini_Project_A2) at `ec6c2e50ff30be9ed9737d47970e0fc59ea08275`.
- 신규 통합 브랜치: Mini_Project. 원본 통합 브랜치 및 main은 수정·병합하지 않는다.
- 계약 v0.3 초안. PC 중심형이며 정지 객체를 대상으로 1차 접근, 재인식, 2차 접근, 최종 검증을 수행한다.

| v0.2 기준 | v0.3 변경 | 영향 / 필요한 검증 |
|---|---|---|
| global_goal TargetMap | 유지 | 외부 카메라 교정 및 map 정합 |
| local_target Topic | ObserveLocal Service + TargetRelative 응답 | PC에서 RGB-D/TF를 정지 후 인식, 관측 stamp 검증 |
| ComputeApproach | phase GLOBAL/PRECISE 추가 | 공통 안전 후보 계산; 두 단계 이격거리 실측 |
| FollowTarget Action/follower_node | 제거(기존 브랜치 보존) | 별도 추종 속도 후보 제거, 모든 이동은 Nav2 |
| NavigateToPose | 동일 표준 Action 순차 최대 2회 | Goal ID, 종료/취소, 실제 정지, 큐 폐기/새 permit |
| MotionPermit/MissionStatus | motion_id 추가, NAV/STOP만 허용 | lease/이전 Goal 배제, 로봇 피드백 실측 |
| 관제 FSM | PLAN/NAV/STOP 두 단계 + ACQUIRE/VERIFY | 정상, 이동 생략, 오류/stop/reset/timeout 시험 |
| 배치 | PC 비전/관제/지도·위치추정/Nav2, 로봇 센서·구동 | DDS/QoS/namespace, 대역폭/성능, 독립 안전 |
| 기존 이미지 | 시스템/통신/상태/패키지/모듈 SVG | XML/링크 렌더 검증 |

## 검증 기록 (새 브랜치 구성 시)
| 검증 | 결과 | 근거 |
|---|---|---|
| 정적 계약 검사 | PASS | python3 scripts/check_interfaces.py |
| Python 단위 테스트 | PASS | python3 -m unittest discover -s tests -v (14개) |
| Python 문법 | PASS | python3 -m compileall -q src tests |
| README 등 상대 링크와 SVG XML | PASS | 정적 검사 및 SVG 렌더 미리보기 |
| ROS Jazzy colcon build | SKIP (로컬) | 작업 환경에 ROS Jazzy 미설치 |
| ROS transport smoke | SKIP (로컬) | ROS Jazzy 및 생성 메시지 필요, CI 대상 |
| 카메라·Nav2·Gazebo·실물 통합 | SKIP | 실제 알고리즘/지도/보정/장비/안전 통합 미완료 |

## 합의해야 할 값
센서 토픽/namespace 및 DDS, camera calibration 및 RGB-depth 정합·거리 기준,
목표 물체의 위치 대표점, 1차/2차 거리·최종 위치/방향 허용 오차와 차량 footprint/안전거리,
PC CPU/RAM/영상 대역폭, Nav2 도달·실제 정지 확인, robot-side watchdog/독립 정지.
값을 추측하지 않고 config에서 null로 유지하며 실제 기능은 fail-closed.
