# 통합 계약 변경 이력

## v0.2 (검토용, 아직 동결/실물 검증되지 않음)
- 기본 v0.1 템플릿 + AGENTS, 파트별 개발/통합/인계 문서 및 계약 JSON.
- ComputeApproach 서비스 추가: 관제는 Nav2 Action lifecycle, 주행 패키지는 접근 자세 검증.
- MotionPermit 메시지 및 제어권 계약 추가: 실제 gate는 미구현.
- MissionStatus.requested_mode 추가: 요청과 실제 허가 구분.
- FollowTarget에 mission_id 및 final_distance_valid 추가: 오래된 작업/거리 실패 구분.
- 오류 코드, 시간, QoS, 필드 및 fail-closed 템플릿/검증 정의.
- 이전 v0.1과 IDL 호환되지 않는다. 공통 기준 SHA로 전체 재빌드 필요.
- 현재 ROS smoke 및 실제 장비 결과는 CI/현장 검증 전까지 미검증으로 표시한다.

## v0.1 (기존 패치)
- 초기 5개 핵심 패키지, Message/Action, 순수 FSM, isolated fake 상태 시험.
