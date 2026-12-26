# 개발용 검사
- python3 scripts/check_interfaces.py — IDL과 문서/계약/격리 템플릿의 정적 drift 검사.
- bash scripts/check_environment.sh — ROS 환경과 빌드된 패키지 경로 확인 (구동 없음).
- source scripts/real_robot_env.sh — 별도 실물 셸의 공통 Discovery/namespace/기본 지도 설정 (구동 없음). [가이드](../docs/REAL_ROBOT_ENV.md).
- 테스트: docs/TEST_PLAN.md.
정적 검사는 동적 remap이나 실제 속도제어의 안전을 보장하지 않는다.

## kim_integrated_ws 실제 V3
- `bash scripts/mission.sh real|sim ...` — 기존 원본 실행 순서. [실행 가이드](../INTEGRATION.md).
- `python3 scripts/check_integrated_baseline.py` — SOURCE_MANIFEST.csv의 src/models/reference 원본 자산 SHA256 비교.
- `bash scripts/integrated_preflight.sh local` — venv 및 설치 상태 점검; ROS/overlay를 미리 source하지 않은 별도 터미널.
- `bash scripts/integrated_preflight.sh real` — 위 점검 + 공식 DDS 프로필 및 승인된 교정 JSON identity/hash 확인(환경변수 필요).
- `bash scripts/integrated_preflight.sh graph` — 공식 실기 프로필에서 주요 ROS endpoint를 읽기 전용으로 조회.
- `integrated_runtime_check.py`는 preflight 내부의 파일/의존성 검사. 단독 실행 대신 위 shell 진입점을 사용.
- 진단은 실행되지 않는 별도 도구이며 launch, parameter 변경, ROS 발행, robot motion을 수행하지 않는다.
