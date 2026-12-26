# 검증 계획 — v0.3

> **레거시 2단계 접근용 계약 문서 (보존).** kim_integrated_ws의 실제 V3 실행에는 [통합 실행 가이드](../INTEGRATION.md)와 [V3 실기 구조](V3_RUNTIME.md)를 우선한다.


| 계층 | 검증 내용 | 실행 / 근거 |
|---|---|---|
| A | IDL/JSON/문서/엔드포인트 및 구조 이미지 | python3 scripts/check_interfaces.py |
| B | 순수 FSM, 거리/좌표·시간·ID guard, 실패 래치 | python3 -m unittest discover -s tests -v |
| C | ROS 생성 타입, fake Topic/Service/Nav2 mock Action 2회 | ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 tests/ros_contract_smoke.py |
| D | 실제 기능 개별 구현 및 입력/출력 어댑터 | 담당자 Handoff 및 단위/재현 로그 |
| E | Gazebo 전체 기능 및 실패·충돌 회피 | 별도 sim 통합 후 |
| F | 실물 성능 및 안전 | 현장 승인, 실제 센서/TF/통신/정지 장치 검증 후 |

| 케이스 | 기대 |
|---|---|
| normal | 두 Goal을 순서대로 가정 → VERIFY → DONE |
| already_in_range | 2차 이동 생략, 반드시 새 최종 검증 |
| local_failure / local_timeout | STOPPED |
| global_nav_failure / precise_nav_failure | STOPPED |
| stop_timeout | 정지 확인 전 다음 단계 금지, STOPPED |
| verification_failure | STOPPED, 자동 반복 금지 |
| STOP / RESET | STOP 래치 및 새 사전 점검 |
| stale/invalid/NaN/미래 stamp | 관측/permit 무효 |
| 잘못된 motion_id | 이전 Goal 허가 거부 |
| ROS smoke | 카메라별 설정 및 설치된 외부 웹캠 가중치 확인(추론 없음), 독립 어댑터 실패 응답, 메시지 roundtrip, 순차 Nav2 mock 2개 |
| Detection Alert/Monitor (담당자 구현 후) | 탐지/유효 좌표/실제 허가 구분, 상태와 오류 표시; fake 데이터와 실제 데이터 구분 |
| Dock/Undock 및 초기화 (담당자 구현 후) | 상태/표준 Action 결과/도킹 안전 경로 및 초기 위치 검증; 현재 미구현 |
| 기본 지도 및 실물 프로필 (offline) | YAML/PGM 원본 SHA, map_id 및 기준점 범위, 가상 Discovery 설정·격리 환경 성공/실패 (실제 통신 아님) |
| 웹캠 지도 교정 단위 | 승인 파일 digest, 지도·카메라·해상도 일치, 투영 영역, 무효/유효 TargetMap |
| 실제 교정 | 기준점/미사용 검증점 map 오차 및 대표점 높이 오차 기록; 승인 전 위치 무효 확인 |
| 실제 OAK-D | RGB-D/TF 일치, 거리/방향 오차·유효 거리, 새 관측 |
| 실제 Nav2 | 1차/2차 접근 거리·각도·도달 오차, 실제 정지 후 재인식 |
| 무선 통신 이상 | 안전 정지, 장애물/센서 오류, PC 연결 끊김 및 robot command timeout |
| 처리 성능 | PC CPU/RAM, topic bw/hz, 지연, 추론 시간, Costmap 주기 |

```bash
python3 scripts/check_interfaces.py
python3 -m unittest discover -s tests -v
python3 -m compileall -q src tests
# ROS Jazzy:
colcon build --symlink-install --packages-up-to rc_control rc_vision rc_navigation rc_bringup
source install/local_setup.bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 tests/ros_contract_smoke.py
```

A/B 성공은 C~F 성공이 아니다. 새 비전 설정 및 모델 설치 검증은 실제 추론 성공을 뜻하지 않는다. 통합 담당자는 실제 실행 환경·PASS/FAIL/SKIP 및 사유를 기록한다.
Fake/contract run은 실물 명령을 생성하지 않는다. real/sim 모드는 아직 비활성.
