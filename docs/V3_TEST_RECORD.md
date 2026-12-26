# V3 실기 시험 기록 / 팀원 인계 양식

사용자가 팀의 전체 시나리오 구동 성공을 보고했다. 정확한 성공 커밋, PC/로봇 설정,
로그 및 교정 증거는 이 문서 작성 시점에는 확인하지 못했다. 아래 기록은 실제 담당자가 채운다.
자동 검사는 실물 승인, 물리 정지, 충돌 검증 또는 독립 검증을 대신하지 않는다.

## 1. 성공 환경 기록

| 항목 | 실제 확인값 |
|---|---|
| 시험 일시 / 담당자 / 현장 책임자 | 미기록 |
| 실행 방식 (터미널별 / 통합 Launch) 및 자동 준비 조건 및 정상 종료 서비스 확인 | 미기록 |
| 원본 성공 커밋 / 이번 시험 커밋 / git status | 미기록 |
| OS / ROS / Python 경로 및 버전 (console shebang 포함) | 미기록 |
| CPU/GPU / RAM / CUDA / OpenCV / NumPy / torch / ultralytics | 미기록 |
| 로봇 namespace, Domain, RMW, Discovery 프로필 일치 | 미기록 |
| 지도 YAML/PGM SHA256 / Nav2 파라미터 SHA256 | 미기록 |
| 웹캠 모델 / OAK-D 모델 SHA256 | 미기록 |
| 웹캠 ID, 해상도, 고정 위치, 교정 JSON SHA256 | 미기록 |
| 독립 측정점 개수, 오차, 승인 기준 및 담당자 | 미기록 |
| undock 직후 실제 초기 pose x/y/yaw | 미기록 |
| TF·RGB-D·LiDAR·odom 현장 확인 및 시간 동기 | 미기록 |
| 물리 정지 수단 / watchdog / 단일 속도 제어권 확인 | 미기록 |

실제 IP, 개인 경로, 원본 로그에 포함된 민감 정보, 영상 및 교정 파일은 무단 커밋하지 않는다.
승인된 파일 해시는 원본 담당자와 비교하고 개인 PC에 보관한다.

## 2. 안전하게 환경 점검

별도 새 터미널에서 같은 성공 venv를 활성화한다. 기존 ROS overlay를 미리 source하지 않는다.

```bash
bash scripts/integrated_preflight.sh local
# 공식 real profile 및 승인 환경변수 설정 후 (구동 없음):
bash scripts/integrated_preflight.sh real
# 조회용 ROS graph: 현재 상태에 따라 미발견 토픽이 있을 수 있음
bash scripts/integrated_preflight.sh graph
```

`local`: 의존성, Python 실행 환경, 설치 overlay, 모델/지도 및 source/installed 일부 파일 일치.
`real`: 위 검사 + 원본 real profile 검증 및 웹캠 설정값과 승인 JSON의 identity/digest.
`graph`: 노드/토픽/액션 목록과 주요 topic endpoint/QoS 출력. 도크 상태에서는 센서 미발행 가능.
어느 진단도 로봇 운동이나 실제 추론을 실행하지 않으며, graph는 PASS/FAIL 안전 게이트가 아니다.

## 3. 시험 단계

안전 조건을 현장에서 사전 충족하지 못하면 운동 시험은 SKIP한다.
검증되지 않은 실제 좌표를 발행하거나 안전 상태를 조작하여 강제 주행하지 않는다.

| 순서 | 시험 항목 | 관찰 및 판정 기준 | 결과 |
|---|---|---|---|
| 0 | 원본 소스/지도/모델 비교 | baseline 검사, build 로그, 설치 파일 | 미실시 |
| 1 | ROS 연결 / 센서 | graph, 실기 profile, 실제 센서 stamp/Hz; 도크 센서 제한 고려 | 미실시 |
| 2 | 웹캠 단독 | 승인 교정, 실제 RC Car 확인, TargetMap map 좌표와 독립 실측 오차 | 미실시 |
| 3 | 위치 추정 및 Nav2 준비 | 현장 undock 절차 후 실제 pose, scan-map 정합, TF, Nav2/collision_monitor/velocity_smoother lifecycle 확인 | 미실시 |
| 4 | 1차 접근 | 목표가 RC Car 중심이 아닌 이격점, 경로 및 실제 이동 | 미실시 |
| 5 | OAK-D 전환/추종 | RGB-D 정합, 거리 보정/TF, 목표 갱신 및 제어권 | 미실시 |
| 6 | 근접 정지 및 재개 | 실제 정지 및 거리 변화, 안전 책임자 승인 | 미실시 |
| 7 | 대상 상실/재탐색 | 통제 공간에서 상실, 회전 탐색, 재획득 또는 대기 | 미실시 |
| 8 | 장애물 및 실패 처리 | 현장 승인된 별도 시험 계획으로 검증; 독립 정지 확인 | 미실시 |
| 9 | 정상 복귀/도킹 | 정상 종료 및 물리 정지/도킹 결과 | 미실시 |

필요 증거: 시각이 대응되는 follower/웹캠/Nav2 로그와 RViz 기록, 실제 대상 거리/위치 측정,
실제 정지 확인, 시험자의 판정 사유. PASS/FAIL/SKIP과 사유를 각 행에 기록한다.

## 4. 유지보수 및 회귀검사

- 소스 보존: `python3 scripts/check_integrated_baseline.py` (원래 manifest의 src/models/reference 파일).
- 실제 V3 정적 검사: `python3 scripts/check_interfaces.py`, `python3 -m unittest discover -s tests -v`.
- V3 원본 helper: `PYTHONPATH="$PWD/src/rc_mini_v3${PYTHONPATH:+:$PYTHONPATH}" python3 -m pytest src/rc_mini_v3/test -q`.
- 실제 성공 기록은 위 3절을 채워야 하며, 격리 ROS 검사 통과만으로 실기 PASS라고 표시하지 않는다.
- 기존 성공 환경에 운영 파일을 덮어쓰지 말고, 새 브랜치 또는 별도 worktree에서 변경 검토 후 PR.
