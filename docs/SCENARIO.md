# 시나리오 — 웹캠 1차 접근 + OAK-D 고도화 추종
![Mission flow](images/mission_flow.svg)

| 상태 | 판단 / 다음 단계 |
|---|---|
| CHECKING / READY | 센서, 지도, TF, 안전 및 START 확인 |
| WAIT_EXTERNAL / PLAN_GLOBAL | 외부 웹캠 map 유효 위치, 이격된 후보 계산 |
| NAV_GLOBAL / STOP_GLOBAL | 1차 Nav2 접근 후 Goal 종결과 실제 정지 확인 |
| FOLLOW | OAK-D 우선, 웹캠 fallback; 신선 좌표에 따라 목표 갱신 |
| HOLD | 목표 거리 이내 이동 중단, 재개 거리 초과 시 FOLLOW |
| SEARCH | 둘 다 상실 시 기존 Goal 취소/정지 확인 → 마지막 위치 부근 → Spin |
| WAIT_REACQUIRE | 탐색 소진 시 정지, 새 유효 위치 대기 |
| DONE / STOPPED | 작업 종료 또는 오류/STOP 래치; RESET 후 재점검 |

V3 개발값: 정지 1m, 재개 1.3m, 관측 상실 2초, 갱신 0.3m 및 1초, OAK-D 최대 2m, Spin 360°. 실물 안전 승인 수치가 아니다.
OAK-D 무효 시 유효한 웹캠을 사용한다. 시간/TF/통신/안전 이상과 Nav2 실패는 STOP. 자동 후진, 정지 중 자동 회전 추종, Ctrl+C 자동 도킹은 현장 검증 전 사용하지 않는다.
현재 실행은 격리 `fake`, `contract`, `follow_preview`만 가능. 실제 동작 연결 및 시험 범위는 [인계](FOLLOW_INTEGRATION.md).
