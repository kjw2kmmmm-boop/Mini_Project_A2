# rc_mini_v3 — RC Follower

현재 통합 WS 기준 실행/빌드: [INTEGRATION.md](../../INTEGRATION.md). 자동 Launch: [QUICK_RUN](../../docs/QUICK_RUN.md).

- 웹캠은 /rc_vision/rc_car_point (PointStamped, map, m) 및 별도 /rc_event/started (String) 공급.
- 실기는 신선한 좌표, 출발 이벤트, 로봇 준비 조건을 검증한 뒤 Undock. AMCL/Nav2 준비 후 Enter 없이 1차 접근.
- 1차 접근은 반경 0.9m, 12개 후보, 더미/Costmap/footprint/LOS/ComputePathToPose 검증.
- 유효한 근거리 OAK-D 좌표 우선. 웹캠으로 복귀 또는 두 관측 상실 시 기존 재탐색.
- 로봇 직접 속도 발행 없음. 종료/독립 물리 정지 조건은 통합 실행 가이드 참조.

## 실기 터미널별 실행

각각 새 셸, 같은 venv만 활성화, 저장소 루트에서 실행. **자동 Launch와 동시 실행 금지.**

1. `bash scripts/mission.sh real check`
2. `bash scripts/mission.sh real localization`
3. `bash scripts/mission.sh real rviz`
4. 팀 웹캠 PC의 좌표와 ROI 노드를 실행 (local이면 승인 교정 후 `bash scripts/mission.sh real webcam` + 별도 ROI 노드).
5. `bash scripts/mission.sh real dummy`
6. `bash scripts/mission.sh real follower` (도크/현장 안전 확인 YES, 이벤트 대기)
7. [3/4] 로그 이후 `bash scripts/mission.sh real nav2` (YES, vendor autostart)
8. 자동 준비 검사 완료 후 탐색/접근 시작; Follower Enter 없음.

## Gazebo (격리 domain 50)

각각 새 셸: `bash scripts/mission.sh sim start`, `bash scripts/mission.sh sim follower`, `bash scripts/mission.sh sim fake 2.0 1.0`, `bash scripts/mission.sh sim start-event`. 빈 실제 가상 맵 좌표로 수정하고, fake publisher Ctrl+C로 대상 상실 시험. 실기에서 가짜 좌표/이벤트 명령을 사용하지 않는다.

[현재 알고리즘 및 인터페이스](../../docs/V3_RUNTIME.md). ROS/실물 동작은 현장 검증이 필요하다.

## 기존 검증 기록 및 운용 주의

- 최초 V3 ZIP 개발 당시 빌드 및 9개 단위 시험을 수행한 기록이 있다. 이 기록은 최신 변경의 ROS/실물 성공 증거가 아니다.
- 도크에서는 라이다가 꺼질 수 있으므로 Nav2는 [3/4] 이후 시작한다.
- 실기 초기 좌표 및 방향은 undock 직후 실제 자세와 일치해야 한다. 시뮬 기본값 [-0.4, 0.0] SOUTH도 RViz에서 확인한다.
- 현장 카메라 ID(0 이상), 독립 검증한 교정 JSON 및 SHA256 승인이 필요하다. 자세한 절차는 [교정 가이드](../../docs/WEBCAM_MAP.md) 참조.
