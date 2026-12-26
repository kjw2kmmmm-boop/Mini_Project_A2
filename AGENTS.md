# ROKEY Mini_Project_A2 — V3 통합 작업 규칙

- 먼저 README.md, INTEGRATION.md, docs/V3_RUNTIME.md, docs/INTERFACES.md,
  docs/QUICK_RUN.md, docs/V3_TEST_RECORD.md, docs/contracts.json 및 CONTRIBUTING.md를 읽는다.
- kim_integrated_ws는 외부 웹캠 map 좌표 + OAK-D RGB-D + Nav2 추종으로 검증된 팀원 코드의 통합 브랜치이다.
- 검증된 알고리즘, namespace, 지도, 모델, 실제 실행 설정, mission.sh 단계 및 종료 순서를 유지한다.
- 실제 로봇 구동은 현장 책임자 승인, 센서/TF/통신, 독립적인 물리 정지 수단, watchdog 및 단일 제어권 확인 이후.
- 간편 실행은 현장 승인 후 명시적 실기 시작 인자와 실제 준비 상태를 요구하며 [3/4] 순서를 유지한다. 초기 pose 실제 위치 정확성 및 물리 안전은 현장 검증한다.
- 비전은 속도를 발행하지 않는다. Nav2의 velocity_smoother/collision_monitor 경로를 우회하지 않는다.
- IDL 및 실제 인터페이스, 추종 알고리즘, 파라미터, 실행 순서와 안전 관련 경로 수정은 담당자 승인 후 별도 PR에서 수행한다.
- 보호 경로: src/rc_interfaces/, src/rc_mini_v3/, src/rc_bringup/, src/dependencies/, docs/contracts.json,
  scripts/mission.sh, scripts/real_robot_env.sh, .github/, AGENTS.md, scripts/check_interfaces.py.
- 개인 IP, 비밀번호, 캘리브레이션 파일, 모델 신규 업로드, build/install/log는 커밋하지 않는다.
- git 기준 SHA 확인 → 새 브랜치 → 원본/IDL 검사 및 단위 시험 → 현장 재시험 기록 → PR.
- main 또는 통합 기준에 직접 push/force push, 무단 merge 금지. 정적/격리 시험을 실물 성공으로 기록하지 않는다.
