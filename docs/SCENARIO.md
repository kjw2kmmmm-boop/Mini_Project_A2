# 미션 시나리오: RC Car 탐지 및 자율 추종

## 기준 시나리오
TurtleBot4 Standard 1대, 외부 웹캠 1대, RC Car 1대, 실내 장애물 공간.
RC Car는 초기 TurtleBot4 카메라 시야 밖에 배치한다.
1. CHECKING: 관제가 연결/센서/TF/정지 상태를 확인한다.
2. READY: 명시 START 이후 WAIT_EXTERNAL로 전환한다.
3. 외부 카메라가 RC Car를 찾고 map 좌표를 산출한다.
4. 관제가 위치 검증 후 접근 자세를 계산 요청하고 Nav2 Goal을 전송한다.
5. NAVIGATING: 장애물을 회피하면서 접근 자세까지 이동한다.
6. Nav2 성공/취소 및 정지 확인 후 ACQUIRING: 자체 카메라로 재탐지한다.
7. FOLLOWING: 유효한 거리와 방향으로 접근/추종한다.
8. 목표 거리를 유지하면 FINISHING: 속도 권한 차단 및 정지 확인.
9. DONE: 실행 종료, RESET 후 재점검 및 새 명령 대기.

## 예외
- 외부 미검출/좌표 무효: 대기. Goal 전송하지 않는다.
- 접근 후보 없음, Nav2 거절·Abort·Timeout: STOPPED, 이유 기록.
- 로컬 검출/거리 무효 또는 만료: LOST_HOLD, 즉시 이동 금지. 재탐지 성공 시 정상 확인 후 재개.
- 재탐지 시간 초과: STOPPED. 자동으로 다른 목표를 추적하지 않는다.
- STOP, 센서/TF/관제 유실, 안전 경로 이상: 동작 취소 및 정지 래치. 재개에는 수동 RESET과 재점검 필요.

## 범위와 미확정
초기 MVP는 Nav2 접근 중 RC Car 고정, 이후 자체 비전에서 이동 대상으로 시험한다.
동적 전역 목표 재갱신, 복잡한 자동 복구, DB/UI는 2차 범위.
목표 거리, 접근 이격, 속도, 임계값, 카메라 교정 및 실물 namespace는 실측 후 승인한다.
초기 개발/테스트 값은 rc_bringup/config/mission.yaml 참고. 실제 안전값은 아니다.
