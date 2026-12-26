# 개발 단계 및 통합 인계 기준

> **레거시 2단계 접근용 계약 문서 (보존).** kim_integrated_ws의 실제 V3 실행에는 [통합 실행 가이드](../INTEGRATION.md)와 [V3 실기 구조](V3_RUNTIME.md)를 우선한다.


목표는 팀원이 각자 검증한 기능을 안전하게 연결하기 위한 공통 기준이다. 본 브랜치의 scaffold 자체를 프로젝트 기능 완성으로 평가하지 않는다.

참조: 강의 Day1_new_v2(1).pdf 17~22, 77~81쪽; Day2_new_v2_jazzy(1).pdf 10, 12~15, 40~47쪽. 아래는 강의 목표를 팀 상황에 맞게 나눈 개발 계획이지 실제 기능 구현/평가 완료 기록이 아니다.

## 현재 선행 단계 — 웹캠 SLAM map 좌표 검증
팀원 코드의 4점 pixel-to-map 교정을 통합한다. 제출한 지도 기준점은 robot2_map_v2용이며 교정 JSON·독립 오차·실제 지도 및 카메라 정합 승인 전에는 TargetMap.position_valid=false. [시험 방법](WEBCAM_MAP.md).

## Phase 1 — 정지 RC Car 2단계 접근

| 담당 | 개발 및 인계 범위 | 공통 계약 / 검증 자료 |
|---|---|---|
| 외부 웹캠 비전 | 모델/알림, 교정, 외부 객체 좌표 | TargetMap; 유효/미검출/오래된 관측 샘플, 모델 평가 및 교정 오차 |
| OAK-D 비전 | RGB-D 재인식/거리·방향 및 새 관측 | ObserveLocal(ACQUIRE/VERIFY) + TargetRelative; 신선/실패 응답, depth/TF 정합 근거 |
| 주행 | 지도 생성, Localization/Nav2·장애물 회피, 안전 접근점 | ComputeApproach(GLOBAL/PRECISE), NavigateToPose; 도달/실패/거리 오차 |
| 관제 | 순차 Goal, 취소/정지·오류 관리, 준비/초기화 | 기존 Trigger, MissionStatus, MotionPermit; 초기 위치, 정지/timeout, Dock/Undock 실제 Action 조사 및 연동 제안 |
| 모니터 (예정) | Detection Alert, 상태/오류, 작업자 UI | TargetMap/MissionStatus 구독, 기존 Trigger 요청; fake와 실제 상태 구분 |
| 통합 | IDL, adapter, 설치/launch, 테스트, 문서/SVG | 기준/소스 SHA, 인터페이스 매핑, CI와 독립·통합 시험 결과 |

Detection Alert는 대기 상태에도 표시할 수 있으며, MVP 이동은 명시적 START 이후 관제가 새 유효 관측을 검증할 때만 허용한다. 모델 탐지, 좌표 유효, 실제 이동 허가는 별개의 상태다.
Dock/Undock은 강의 평가 요구사항에 포함되지만, 장비 실제 타입/상태·안전 제어권을 승인해야 한다. 현재 fake/contract는 실제 이동 기능이 없으므로 독립 모의 데이터 또는 담당자 단독 환경에서 규격을 검증한다. UI/DB 프레임워크 선택과 도킹 복귀 여부는 팀 합의 사항이다.

## Phase 2 — 이동 객체 Tracking & Approach (Phase 1 검증 후)

- 동일 비전 모델 또는 별도 모델 선택은 두 환경의 검출/추종 평가 후 결정.
- 추종 대상 ID, 관측 시간, 거리/방향, 유효성 및 상실 처리와 목표 갱신 정책을 합의.
- Nav2 목표 갱신 또는 근거리 제어 방식 중 선택 전 새 Topic/Action·속도 제어권을 확정하지 않는다.
- 단일 최종 속도 출력, 객체 상실/통신 오류/안전거리 조건, 별도 검증을 먼저 설계한다.

## PR 전에 확인할 기준

1. 기존 기능의 입력/출력을 [HANDOFF_TEMPLATE.md](HANDOFF_TEMPLATE.md)에 기록하고 [INTERFACES.md](INTERFACES.md)와 비교.
2. 모듈별 실행 및 실패 샘플, 실제 모델/교정/지도/환경 자료 제공.
3. 필요 부분만 담당 패키지 adapter/설정에 연결하고 [INTEGRATION_GUIDE.md](INTEGRATION_GUIDE.md)에 따라 검증.
4. 실제 장비나 Gazebo 연동 전 안전/환경 승인. 테스트용 성공값은 실제 성능 증거가 아니다.

## 팀 합의 대기 항목

- 카메라 원본 토픽/QoS, 모델 클래스/threshold/device, 대표점과 calibration, OAK-D 모델 및 RGB-depth 정합.
- 지도 원점/좌표축, 1·2차 접근 이격거리, 최종 허용오차, TF/시간 동기, 네트워크와 timeout.
- 수동 START, 준비·도킹 순서/안전 제어경로, 모니터의 표시/명령 범위, 추종 알고리즘 결정 시점.
- IDL 변경은 별도 통합 승인 PR에서 producer/consumer/문서/JSON/시험과 함께 결정.
