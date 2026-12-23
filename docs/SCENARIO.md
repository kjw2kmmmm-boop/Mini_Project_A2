# 시나리오 — RC Car 탐지 및 2단계 접근

## 범위
TurtleBot4 Standard 1대, 외부 고정 웹캠 1대, RC Car 1대, 실내 장애물 공간.
MVP는 미션 중 RC Car 정지 조건이다. 바닥의 실제 좌표와 지도 좌표를 맞춘다.
추종·동적 목표 갱신·DB/UI는 이번 개발 범위에 포함하지 않는다.
필요 안전거리, 목표 오차, 속도, 카메라 시야와 교정 값은 실측 후 승인한다.

![Mission flow](images/mission_flow.svg)

| 상태 | 기능 / 성공 조건 | 이동 요청 |
|---|---|---|
| CHECKING | 센서/TF/지도/통신/안전 경로 및 정지 확인 | STOP |
| READY | 명시적 START 대기 | STOP |
| WAIT_EXTERNAL | 외부 비전의 신선하고 유효한 TargetMap 대기 | STOP |
| PLAN_GLOBAL | 접근 후보 검증, GLOBAL 자세 계산, Nav2 Goal 수락 대기 | STOP |
| NAV_GLOBAL | 승인된 1차 목표로 자율주행 | NAV |
| STOP_GLOBAL | 첫 Action 종결, 허가 해제, 실제 정지 확인 | STOP |
| ACQUIRE_LOCAL | 새 OAK-D RGB-D 관측 요청(ACQUIRE), 위치/거리 검증 | STOP |
| PLAN_PRECISE | 보정된 PRECISE 자세 계산, Nav2 Goal 수락 대기 | STOP |
| NAV_PRECISE | 고정된 2차 목표로 자율주행 | NAV |
| STOP_PRECISE | Action 종결, 허가 해제, 실제 정지 확인 | STOP |
| VERIFY | 새 OAK-D 관측 요청(VERIFY), 목표 거리와 방향 확인 | STOP |
| DONE | 허용 범위 만족, 실제 정지 유지 | STOP |
| STOPPED | 오류/STOP 래치, RESET 및 사전 점검 전 재시작 금지 | STOP |

ACQUIRE_LOCAL에서 이미 최종 허용 범위 및 안전거리 만족 시 2차 이동을 생략하고 VERIFY로 이동한다.
단지 범위 안에 있다는 이유로 검증 전 DONE을 기록하지 않는다. 너무 가까우면 안전 정지 후 수동 검토한다.
2차 이동은 단 한 번의 고정 목표이며 VERIFY 실패 시 자동 반복·후진·추종하지 않는다.

## 예외 및 성공 조건
- 외부 미검출/교정 실패/오래된 관측: 유효 좌표 전까지 이동 불허; 단계 timeout 시 STOPPED.
- 접근 자세 안전 검증 실패, Goal 거절/Abort/취소, 정지 확인 실패: STOPPED.
- RGB-D 미동기, 거리/TF 무효, 재인식 실패, 최종 검증 실패: STOPPED, 원인 보고.
- STOP/안전/관제/통신 이상: permit 철회, Action 취소, 안전 경로 차단, 실제 정지 및 명시 RESET.
- 이동 성공은 Nav2 결과만으로 판단하지 않고 정지 및 최종 독립 관측까지 필요하다.
- 장애물 회피는 Nav2 목표 경로 내에서 처리하되 카메라 관측은 주행 목표를 실시간 갱신하지 않는다.

이 문서는 기능 기준 시나리오이며 교육장에서 합의한 실제 물체 배치·좌표·시간·허용 오차는 별도 확정한다.
