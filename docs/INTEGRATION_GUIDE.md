# 기존 기능 브랜치를 AI로 통합하는 절차

> **레거시 2단계 접근용 계약 문서 (보존).** kim_integrated_ws의 실제 V3 실행에는 [통합 실행 가이드](../INTEGRATION.md)와 [V3 실기 구조](V3_RUNTIME.md)를 우선한다.


## 0. 입력 및 작업 기준
팀원은 HANDOFF_TEMPLATE.md를 채운다. 반드시 다음을 고정한다.
- 통합 저장소 URL와 기준 branch/tag 및 SHA (통합 담당자 승인본).
- 팀원 소스 URL와 branch 및 SHA, 담당 기능, 변경 가능 경로.
- 기존 실행 명령, 입출력/QoS/좌표/단위, 의존성/모델·교정, 테스트 증거.
누락 자료로 실제 통신/교정을 만들지 않는다. 공통 규약이 draft라면 통합 담당자와 승인 후 동결.

## 1. 소스 비교 (읽기만)
```bash
git status --short --branch
git fetch origin
git rev-parse origin/Mini_Project
# 같은 저장소의 기능 브랜치일 때
git log --oneline --decorate origin/<source-branch>
git diff --stat <base-sha>...<source-sha>
```
다른 저장소일 때는 별도 디렉터리에 clone하거나 승인된 remote를 추가해 읽고 SHA 확인.
완료 후 소스 브랜치에는 수정/force push/merge 하지 않는다. dirty tree면 중지한다.

## 2. 매핑 보고서 (변경 전)
| 기존 파일/기능 | 현재 입력/출력 | 공통 계약 | 변경 위치 | 필요 확인 |
|---|---|---|---|---|
| 예: detector.py | Pixel u,v | TargetMap(map,m) | webcam adapter | 실제 교정 행렬 |
이 예시처럼 단위/좌표를 추측하지 않는다. 목표를 RC Car 위치 그대로 보내는 기존 코드는 접근 목표와 분리.
Topic/Action type, QoS, timestamp, namespace, setup.py/ROS deps, 오류 처리, 단계 전환 비교.
명확하지 않은 calibration/namespace/속도/안전 조건은 담당자 확인 전 fail-closed 유지.

## 3. 작업 브랜치
```bash
git switch -c integrate/<part>-<short-source-sha> <base-sha>
```
기존 기능 코드를 담당 패키지 내부에 필요한 만큼 이전한다. 전체 저장소 덮어쓰기 금지.
원칙: 기존 알고리즘 유지 -> 어댑터/설정/노드 조정 -> 계약 검증.
통합 부주의로 테스트용 hardcoded pose, fake 필드, 개인 IP, 모델 및 불필요한 실물 실행을 가져오지 않는다.
공통 계약 변경 필요 시 별도 제안(PR)으로 producer/consumer 영향 및 호환성 보고.
웹캠/AMR 비전 어댑터는 각각의 YAML을 사용한다. 모델 테스트용 스크립트와 알고리즘은 별도 유지하고, 외부 웹캠 기존 가중치를 OAK-D 모델로 자동 전용하지 않는다.
기존 모델 1개 외 신규 가중치/개인 경로/카메라 번호가 필요한 스크립트는 공통 설정 방식과 담당자 승인부터 확인한다.

## 4. 빌드 및 단계별 검증
```bash
python3 scripts/check_interfaces.py
python3 -m unittest discover -s tests -v
# ROS 설치 환경에서는 ENVIRONMENT.md 순서로 source
colcon build --symlink-install --packages-up-to rc_control rc_vision rc_navigation rc_bringup
source install/local_setup.bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 tests/ros_contract_smoke.py
```
실제 팀원 노드의 단독 입출력과 실패 응답도 시험한다.
fake FSM, ROS smoke, 기능 알고리즘, 실제 장비 시험은 구별해서 기록한다.
ROS 환경이나 카메라/모델이 없으면 해당 항목은 SKIP(사유)으로 남긴다.
실물과 sim launch 활성화는 separate supervised approval 및 검증 필요.

## 5. PR / 병합
- PR target은 합의된 통합 기준 (초기 기준 Mini_Project, 이후 통합 담당자 승인 기준).
- Source SHA, base SHA, 변경 파일, 입출력 매핑, 실제 실행/재현 명령, PASS/FAIL/SKIP, 미확정 값을 제출.
- CI와 담당자 검토 후 한 파트씩 squash merge; 다른 기능은 새 기준에서 재검증.
- 공통 계약이 바뀌면 생산자·소비자·IDL/JSON·테스트·문서 전체를 같은 PR로 변경하고 공지.
- 자동으로 main에 병합하지 않는다. force push 금지. 문제가 생기면 revert/fix PR.

## 팀원이 AI에 제공하는 공통 요청
"AGENTS.md와 docs/의 계약을 먼저 읽고, 위 기준 SHA와 소스 SHA를 확인하라.
내 기존 기능과 검증된 알고리즘을 유지하면서 담당 범위 내 어댑터로 계약에 맞춰라.
수정 전 매핑 및 누락 정보, 변경 파일 및 영향 범위를 알려라. 새 통합 브랜치만 사용하고
공통 경로 변경·실물 실행·main merge는 승인 없이는 하지 마라. 실제 시험 결과와 미검증 항목을 보고하라."
