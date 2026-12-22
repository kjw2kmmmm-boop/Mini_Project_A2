# 통합 검증 계획

## 구분
| 단계 | 무엇을 검증 | 근거 |
|---|---|---|
| A | 구조/IDL/엔드포인트/설정 계약 | scripts/check_interfaces.py |
| B | 순수 FSM, 좌표/데이터 validator 및 실패 모드 | tests/test_fsm.py, test_contracts.py |
| C | 실제 ROS 생성 메시지, pub/sub, service/action mock roundtrip | tests/ros_contract_smoke.py |
| D | 실제 팀원 기능 노드 입출력, launch, 단독 시험 | 각 담당 테스트 및 Handoff |
| E | Gazebo 기반 실제 Nav2/추종 | sim 통합 구현 후 |
| F | 실제 로봇 안전/성능 | 현장 승인 후 |

A/B PASS는 C~F의 성공을 의미하지 않는다. fake FSM은 상태 전이, ROS smoke는 격리 계약 통신만 검증한다.
현재 실물/시뮬레이션 구동은 비활성.

## 케이스
| ID | 시나리오 | 기대 결과 |
|---|---|---|
| T01 | normal | DONE |
| T02 | target_loss | LOST_HOLD 후 유효한 재탐지, DONE |
| T03 | nav_failure | STOPPED |
| T04 | persistent_loss | STOPPED |
| T05 | stop/reset | stop 래치, reset -> CHECKING |
| T06 | invalid frame/NaN/stale | 관측 불허 |
| T07 | ROS mock 계약 | 유효 메시지 왕복, 잘못된 값 무효, svc/action 결과 |
| T08 | 실제 외부 map 교정 | 기준점 오차 기록 |
| T09 | 실제 장애물 회피 | 접근 목표 도달 또는 안전 정지 |
| T10 | 실제 대상 상실/통신 중단 | 제어권 만료/정지 |
| T11 | 실제 NAV->FOLLOW 전환 | 기존 Action 종료 + 실제 정지 + 후보 독점 |
| T12 | 목표 거리 유지 | 실제 정지 후 DONE |

```bash
python3 scripts/check_interfaces.py
python3 -m unittest discover -s tests -v
python3 -m compileall -q src
# ROS Jazzy에서:
colcon build --symlink-install --packages-up-to rc_control rc_vision rc_navigation rc_bringup
source install/local_setup.bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 tests/ros_contract_smoke.py
```
Fake launch 실행·정지·reset 방법은 README 참조. 실제 팀원 기능이 붙으면 새 노드의 발행/구독 QoS 및
message stamp/valid bit를 ros2 topic info -v와 재현 데이터로 검사한다.
각 PR은 실제 테스트 명령과 환경, PASS/FAIL/SKIP, 로그 증거, 알려진 조건/실패를 남긴다.
CI/정적 검사는 외부 장비 및 동적 remap과 코드의 모든 안전 경로를 보증하지 않는다.
