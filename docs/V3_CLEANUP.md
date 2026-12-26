# V3 정리 범위

기준 원격 커밋: f04c9ad15c524f06c10118270c7f58e492e32d84.
기존 실물 시나리오에 미사용인 소프트웨어만 정리하고 원래 동작은 유지한다.

| 대상 | 조치 |
|---|---|
| rc_control | 구형 2단계 접근 FSM 제거 |
| rc_bringup | 구형 fake/contract launch 대신 V3 실기 통합 Launch |
| turtlebot4_beep | 실제 V3 실행 경로에서 사용하지 않던 선택적 기능 제거 |
| rc_navigation | 지도 설치 전용 패키지로 유지, 접근 계산 템플릿 제거 |
| rc_vision | 외부 웹캠 실제 노드 유지, 구형 OAK-D/웹캠 템플릿 제거. 활성 rc_vision_node 설정값 동일 |
| rc_interfaces | 기존 공유 IDL 원본 유지(현재 V3가 쓰는 것은 TargetMap) |
| rc_mini_v3 | 알고리즘, 모델, 추종 설정, 시뮬 설정 보존; Launch 자동 준비 상태 및 종료 분기 추가 |
| src/dependencies | 기존 실기 및 Gazebo 지원 유지를 위해 vendor 소스 그대로 |
| reference | 원본 참고 자료; COLCON_IGNORE로 이미 빌드 제외, 역사 보존 |
| 문서 및 시험 | 삭제한 기능용 문서/테스트 제거, 실제 V3 계약 및 테스트로 교체 |

기존 mission.sh와 실기 프로필, 지도/모델, 실행 순서 유지. 기존 구형 기능이 필요하면 Git 이전 커밋에서 복원한다.
이전 build/install/log에는 삭제된 패키지가 남을 수 있으므로 별도 checkout/worktree에서 clean build를 권장한다.
SOURCE_MANIFEST.csv는 최초 원본 기록으로 보존한다. v3_cleanup_manifest.json에는 명시적으로 제거/정리한
원본 추적 경로와 변경된 패키지/Launch/Follower 자동 실행 코드 및 메타데이터 해시를 명시한다. 검사에서 변경되지 않은 나머지 파일을 누락시키지 않는다.
