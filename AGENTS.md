# ROKEY Mini_Project_A2 — AI 작업 계약

이 문서는 사람과 AI가 동일한 기준으로 기존 팀원 코드를 통합하기 위한 지침이다.

## 작업 전에 반드시 읽을 것
README.md, CONTRIBUTING.md, docs/SCENARIO.md, docs/ARCHITECTURE.md,
docs/INTERFACES.md, docs/contracts.json, docs/DEVELOPMENT.md,
docs/INTEGRATION_GUIDE.md, docs/ENVIRONMENT.md, docs/TEST_PLAN.md,
docs/HANDOFF_TEMPLATE.md, docs/CHANGELOG.md, docs/ROADMAP.md.
현재 IDL은 src/rc_interfaces의 .msg/.srv/.action이 기준이다.
문서/JSON/IDL 사이 충돌 발견 시 작업을 멈추고 통합 담당자에게 보고한다.

## 현재 통합 기준
- Mini_Project: v0.3 PC 중심 2단계 접근. 외부 및 OAK-D 비전, 관제, SLAM/AMCL/Nav2를 PC에 배치한다.
- OAK-D 재인식은 정지 뒤 ObserveLocal, 이동은 같은 Nav2 Action의 순차 Goal; 동적 실시간 추종은 Phase 2로 유보한다.
- v0.4는 통합 기반 및 설정 정리이며 ROS 계약 v0.3 유지. Detection Alert/Monitor/Dock/Undock은 연동 계획과 담당자 인계 기준만 정의한다.

## 작업 범위
- 기능 브랜치의 정확한 URL, ref, commit SHA, 통합 기준 commit SHA와 담당 영역을 확인한다.
- 소스 브랜치는 참조용이다. 공통 기준에서 새 작업 브랜치를 만들고 필요한 파일만 이전한다.
- 검증된 알고리즘은 유지하고 통신·좌표·단위·설정 변경은 어댑터에서 처리한다.
- 타 파트 구현을 직접 import하지 않는다. rc_interfaces 등 문서화된 ROS 계약으로 연결한다.
- package.xml, setup.py entry_points, config, launch, 모델 의존성과 실행 절차를 함께 점검한다.
- 공통 계약 변경은 통합 담당자가 승인하는 별도 PR에서만 수행한다.
- 보호 경로: src/rc_interfaces/, src/rc_control/, src/rc_bringup/,
  docs/INTERFACES.md, docs/contracts.json, AGENTS.md, .github/, scripts/check_interfaces.py.
  통합 담당자의 명시적 승인 없이 수정하지 않는다.
- 팀원 작업에서 다른 파트의 코드를 덮어쓰거나 무단 cherry-pick/merge하지 않는다.
- origin/main 직접 push, force push, 원격 브랜치 삭제 및 승인 없는 merge 금지.
- 소스에 키, 비밀번호, 실제 IP, 캡처 이미지, 데이터셋을 넣지 않는다. 기존 외부 웹캠 모델 `src/rc_vision/weights/webcam/yolo8n_best.pt`만 보존/설치하고 추가 가중치는 통합 담당자 승인 전 커밋하지 않는다. 웹캠/OAK-D 설정과 모델을 혼용하지 않는다.

## 안전 및 데이터
- 진짜 로봇 주행은 별도 현장 승인, 센서/TF/통신, 물리 정지 수단, watchdog과 제어권 검증 이후.
- 비전 노드는 속도를 발행하지 않는다. Nav2 후보는 계약된 전용 속도 토픽만 사용한다.
- 최종 /cmd_vel은 안전 경로의 한 발행자만 소유한다. 두 접근 Goal 사이에는 기존 Action 종료 및 실제 정지를 확인한다.
- 오래된 stamp, NaN, TF 실패, 카메라/거리 무효, 관제 lease 만료 또는 motion_id 불일치는 이동 금지/정지.
- 교정값, 하드웨어 namespace, 센서 타입과 주기, 실제 장비 검증 결과를 추측하지 않는다.
- fake/contract 테스트는 /rc_car/fake/*와 LOCALHOST에서 진행한다. real/sim Launch는 비활성이다.

## 필수 작업 흐름
1. 입력 자료·브랜치·SHA·실행 명령 확인.
2. 소스 코드 인벤토리와 계약 차이 표 작성(현재 -> 목표, 변경 파일, 미확정 항목).
3. 담당 범위 내 최소 변경; 누락 정보는 질문하거나 구현을 fail-closed로 유지.
4. python3 scripts/check_interfaces.py, python3 -m unittest discover -s tests -v,
   ROS 사용 가능 시 colcon build 및 docs/TEST_PLAN.md의 ROS 통신/실기능 시험.
5. 변경 목록, 의존성/설정, 실행 방법, 통합 증거, PASS/FAIL/SKIP 및 미검증 항목 보고.
6. 새 작업 브랜치에만 커밋/PR. 통합 담당자 검토 전 main에 병합하지 않는다.

가짜 테스트가 성공했어도 실제 알고리즘·ROS 통신·실물 검증의 성공으로 기록하지 않는다.
