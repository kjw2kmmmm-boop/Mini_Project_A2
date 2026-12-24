# 개발용 검사
- python3 scripts/check_interfaces.py — IDL과 문서/계약/격리 템플릿의 정적 drift 검사.
- bash scripts/check_environment.sh — ROS 환경과 빌드된 패키지 경로 확인 (구동 없음).
- source scripts/real_robot_env.sh — 별도 실물 셸의 공통 Discovery/namespace/기본 지도 설정 (구동 없음). [가이드](../docs/REAL_ROBOT_ENV.md).
- 테스트: docs/TEST_PLAN.md.
정적 검사는 동적 remap이나 실제 속도제어의 안전을 보장하지 않는다.
