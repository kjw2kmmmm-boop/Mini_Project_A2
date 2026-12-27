# ryu 기능 통합 (현장 재시험 대기)

> 아래는 최초 통합 이력이다. 이후 실제 팀 인터페이스를 확인해 PointStamped + 필수 ROI 이벤트로 변경했으며, 자동/터미널별 출발 및 1차 접근 검증은 [최신 V3 설명](V3_RUNTIME.md) 및 [통합 실행](../INTEGRATION.md)을 따른다.

- 기준: kim_integrated_ws 3be5f145219e9955e8e79d227a8f611770c2b96a
- 팀원 소스: ryu 20c4705a7979a4e88755c492322368b36bdde5ee
- Nav2 lifecycle 복구, launch-managed 준비 조건, RGB-D 시각 동기화, TargetMap 유효성/시각 검사, 분산 웹캠, 정상 종료 서비스, IDL, 모델/지도 및 속도 제어 경로 유지.
- ryu의 더미 PointCloud2 및 양쪽 Costmap, 30도 단위 접근 후보, ByteTrack 호출, 마지막 OAK-D 픽셀 기반 회전, 정지 후 카메라 중심 정렬, 추종/Nav2 파라미터 반영.
- 통합 Launch가 dummy_costmap을 시작하고 종료를 관리한다. 수동: 별도 셸 `bash scripts/mission.sh real dummy`.
- 출발 인터페이스는 기존 TargetMap 그대로. ROI 출발 신호는 `require_start_event:=true`로 추가 사용(외부 String Reliable/Transient Local 발행자 필요); 유효한 TargetMap과 기존 준비 조건도 필요. 기존 웹캠은 ROI 이벤트를 발행하지 않으므로 기본 false. PointStamped 단독으로 출발하지 않는다. 이벤트는 출발 조건으로만 사용하며 정지 명령이 아니다.
- ryu 원본과 달리 모든 접근 후보가 더미 이격 조건을 충족하지 못하면 목표를 보내지 않고 대기한다. 벽/Costmap 기반 목표점 유효성 검사는 추가되지 않았다.
- 수동 RViz Enter 확인 유지. RGB-D 동기화/준비 조건을 완화하지 않음.
- 더미 map 좌표는 최신 stamp만 사용. PointCloud2의 TTL은 발행 목록 유지 시간이며 clearing=false인 Nav2 표시 셀의 자동 삭제를 보장하지 않는다. RViz에서 유령 장애물, 재계획 및 clearing 동작 확인 필요.
- 정지/재개 0.9m, 여유 0m, 갱신 0.5s/0.3m, 추론 0.1s, 상실 1.2s, 탐색 35s. 실제 추론률/추종 떨림/정지거리 확인 필요.
- 기존 3장 PNG 구조도는 통합 기준 이력이며 신규 더미 흐름을 아직 표현하지 않는다.
- 실제 테스트는 승인된 환경에서만 진행하며 기존 물리 정지 수단과 제어권 확인을 유지한다. ROS 설치 환경, 실기 및 시뮬 미검증.

## 격리 시험

- unittest discover -s tests: 48 PASS (ROS 미사용; lifecycle, 분산 웹캠, map hash, 신규 접근/회전/PointCloud 포함).
- Python compileall 및 shell syntax: PASS.
- pytest 실행 환경 미설치: 원본 pytest 전체 suite 미실시. 신규 helper 경계 조건은 unittest로 별도 실행.
- 전체 workspace 자산 baseline 및 ROS 빌드/실기: 현장 검증 필요. 원본 git tree 기반 변경 파일 이외의 자산 보존.
