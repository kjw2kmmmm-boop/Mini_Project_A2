# 팀 Git 규약
1. 통합 담당자가 승인한 기준 branch/tag 및 SHA에서 feat/<part> 또는 integrate/<part>-<sha> 생성.
2. 다른 팀원 소스 URL/branch/SHA는 읽기 전용 참조. 필요한 코드만 이전한다.
3. 맡은 패키지를 수정한다. AGENTS.md, rc_interfaces, rc_control, rc_bringup, docs/INTERFACES.md,
   docs/contracts.json, .github, check_interfaces.py 변경은 통합 담당자 승인 필요.
4. IDL 변경 시 producer/consumer, 전체 재빌드, 문서, JSON 및 시험을 함께 변경.
5. main 및 합의된 통합 기준 브랜치에 직접 push/force push 금지. 검토 후 PR 한 건씩 squash 병합.
6. 다른 파트 구현 직접 import 금지. ROS interface 및 명시적인 dependencies 사용.
7. 키·비밀번호·개인 IP·실제 영상·build/install/log 제외. 기존 외부 웹캠 가중치만 보존하며 승인 없는 추가 가중치 업로드는 금지.
8. 실물 운동 및 sim/real 활성화는 통합 승인과 현장 안전검증 전에는 금지.

| 담당 | 경로 |
|---|---|
| 통합 | src/rc_interfaces, rc_control, rc_bringup, docs, tests, .github |
| 비전 | src/rc_vision |
| 자율주행/정밀 접근 | src/rc_navigation (각 담당 파일 구분) |
| 모니터 (예정) | 별도 모듈, 기존 인터페이스 구독 및 작업자 Trigger 요청 |
| 부가 기능 | src/turtlebot4_beep |

커밋: feat(scope): description / fix(scope): description / docs: description.
PR은 source/base SHA와 매핑표, 의존성, 실행법, 테스트 증거 및 미검증 항목 포함.
CODEOWNERS는 실제 Write 권한 계정 합의 후 설정한다. 주석 예시는 보호를 강제하지 않는다.
저장소 관리자만 branch protection/ruleset 활성화. 현재 설정 적용 여부를 별도로 확인한다.
