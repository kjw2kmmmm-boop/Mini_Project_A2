# 팀 Git 규약 — V3

1. 통합 담당자가 승인한 kim_integrated_ws 기준 SHA에서 새 feat/fix/docs 브랜치 생성.
2. 팀원 알고리즘, 모델, 지도, namespace 및 기존 실행 순서는 유지한다.
3. 공용 IDL/계약, Follower, vendor 코드와 실제 주행 설정은 담당자 승인 후 별도 PR.
4. 개발 파트별 독립 시험 → 원본 자산 검사/정적 검사 → 현장 검증(별도 승인).
5. 실제 IP, 비밀번호, 개인 교정 JSON, build/install/log, 신규 모델은 무단 커밋하지 않는다.
6. main 및 통합 기준 직접 push/force push 금지. review 후 PR 병합.
7. PR에 기준 SHA, 변경 범위, 테스트 PASS/FAIL/SKIP 및 미검증 항목 기록.

| 담당 | 경로 |
|---|---|
| 웹캠 | src/rc_vision |
| 추종/OAK-D | src/rc_mini_v3 |
| 지도 | src/rc_navigation/maps |
| 인터페이스/환경 | src/rc_interfaces, src/rc_bringup, scripts, docs, tests |
| TurtleBot4 원본 의존성 | src/dependencies (변경 최소화) |

실기 실행은 [INTEGRATION.md](INTEGRATION.md), 검증은 [V3_TEST_RECORD.md](docs/V3_TEST_RECORD.md) 참조.
