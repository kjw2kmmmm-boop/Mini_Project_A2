## V3 코드 리뷰 준비 — 기능 보존 최적화

- 외부 웹캠 전용 구성, ROI 출발 이벤트, 실제 실행 순서, Nav2 제어권 및 기존 파라미터 유지.
- 기존 RGB-D 거리 변환을 공통 함수로 분리하며 ROI 중앙값의 임시 배열 재사용, 격자/더미 반복 계산 최적화.
- 주요 모듈에 한글 설명 추가 및 계산 결과 동일성 회귀시험 추가. 외부 레퍼런스 적용 없음. 실제 GPU/로봇 재검증 필요.
- CI의 NumPy/pytest 설치 순서 및 기존 파일 무결성 해시 누락 수정.

## 자동 Launch Lifecycle 응답 유실 복구

- 자동 모드의 Nav2 autostart를 지연하고, 서버/manager 조회 응답이 안정적으로 확인된 뒤 공식 STARTUP을 한 번 요청한다.
- get_state/is_active 조회의 응답 타임아웃 및 재조회, 만료/늦은 응답 폐기, AMCL no-motion 조회 재요청 및 상세 로그 추가.
- 기존 수동 실행 기본값, IDL, 지도, 모델, 주행 설정, AMCL/센서/속도 경로 gate 유지. 실제 DDS/실기 재시험 필요.

## 자동 Launch 진단 강화 — feat/kim-distributed-webcam

- 기존 출발 조건과 원본 주행 알고리즘을 유지하고 대기 중/타임아웃에 개별 진단 출력 추가.
- DDS 발견 대기 10초, 외부 publisher 정보 및 시간·좌표·센서·Lifecycle·속도 경로 상세 표시.
- 팀원 기존 WS의 TargetMap 발행 방식 사용 가능함을 명시. 외부 PC에 새 교정 파일이나 통합 WS 설치를 강제하지 않음.
- 정적/격리 시험과 실제 주행은 별도 확인.

## 분산 웹캠 실행

- local/external Launch 모드 및 독립 웹캠 Launch 추가.
- 최신 팀 기준점 및 NPY 가져오기 도구, 종류별 최고 신뢰 진단점 선택을 반영.
- 기존 TargetMap, 모델, 주행/추종, 지도와 교정 승인 조건 유지. 실기 재검증 필요.

# 통합 계약 변경 이력

## kim_integrated_ws — 간편 실행 및 미사용 코드 정리

- 기존 mission.sh를 변경하지 않고 rc_bringup V3 통합 Launch 및 자동 준비 상태 기반 단계 전환 및 정상 종료 서비스 추가.
- V3 미사용 패키지/템플릿과 구형 설명·시험 정리. 공유 IDL, 원본 추종·비전 알고리즘 및 실기 설정 보존.
- 새 시험 기록은 V3_TEST_RECORD.md 사용. 아래 변경 이력은 이전 버전의 역사 기록.

## kim_integrated_ws — V3 재현 문서 및 진단 개선

- 원본 세 WS의 src/models/reference, mission.sh, 기존 ROS IDL/계약 및 지도/파라미터 보존.
- README와 별도 V3 실행/ROS 구조도, 실기 기록 양식 추가. 기존 2단계 계약 문서의 적용 범위 명시.
- 실행과 분리된 preflight, graph 조회, 원본 manifest 검사 추가. 새로운 안전 게이트나 추종 알고리즘은 추가하지 않음.
- 실물 재시험 결과는 V3_TEST_RECORD.md에 별도 기록.


## 실물 연결 환경 및 기본 지도 (ROS 계약 v0.3 유지)
- 개인 PC 연결 가이드에서 Domain 2, Fast DDS, Discovery ID 2/11811, /robot2, 실시간 기준만 팀 프로필로 선별. 실제 IP 및 개인 경로는 로컬 설정에 유지.
- 원본 robot2_map_v2 YAML/PGM과 SHA256 설치. MAP_PATH를 기본 지도 경로로 제공하며 웹캠 map_id와 일치. 실제 좌표 정합 및 지도 운영 시험은 필요.
- 실물 프로필은 조회/설정 전용, fake/contract와 분리. 자동 도킹·주행·real/sim 활성화·인터페이스 변경 없음.

## 외부 웹캠 SLAM map 직접 교정 (ROS 계약 v0.3 유지)
- 팀원 제출 ZIP의 YOLO·4점 Homography를 통합. 웹캠 임시 로컬 설정/도구/행렬을 제거하고 map 직접 변환으로 단일화. 기존 모델 blob과 OAK-D/관제/Navigation 계약 유지.
- 지도·카메라·해상도·교정 영역이 포함된 JSON, 승인 파일 SHA256 및 독립 검증 근거가 필요하다. 승인/검출/투영 실패 시 무효 관측. 실제 지도/장비 검증과 제어권 활성화는 미완료.
- 이전 임시 로컬 교정 단계는 Git 이력으로만 보존하며 새 SLAM 교정으로 대체한다.

## 통합 기준 v0.4 — ROS 계약 v0.3 유지
- 변경 범위: Mini_Project만. 팀원 핵심 알고리즘/IDL/논리 엔드포인트 및 fake/contract 안전 경계 보존.
- 외부 웹캠 기존 가중치를 `weights/webcam/yolo8n_best.pt`로 동일 blob 이동, 공용 vision_params 및 불필요한 빈 디렉터리 표시 삭제. 새 webcam/oakd YAML, 노드 파라미터 선언 및 package share 설치/contract launch 연결.
- 외부 카메라의 장치 번호 하드코딩 제거(드라이버 책임), 모델 파일명 경로 정리, CPU 시작 설정. 실제 추론은 미구현.
- Detection Alert/Monitor/Dock/Undock은 Phase 1 연동 계획, 추종은 Phase 2. 신규 ROS 타입 또는 실제 기능 구현은 하지 않음.
- 추가 가중치 정책, 팀별 산출물 및 설정/ROS smoke 검증 기준 정리.

## v0.3 — Mini_Project (검토용)
- 기준: Mini_Project_A2 @ ec6c2e50ff30be9ed9737d47970e0fc59ea08275; 원본 브랜치 유지.
- PC 중심형: 두 카메라 비전, 관제, SLAM/AMCL/Nav2, 접근 계산은 PC. 로봇은 센서·구동.
- 외부 관측 → GLOBAL Nav2 Goal → 정지 → ACQUIRE → PRECISE Nav2 Goal → 정지 → VERIFY.
- 추종 Action/노드/후보 속도/모드를 제거; ObserveLocal 서비스(ACQUIRE/VERIFY) 및 ComputeApproach.phase 추가.
- Goal별 motion_id를 MissionStatus/MotionPermit에 추가; 정지 barrier 및 신규 관측 검증.
- fake/contract, JSON/IDL, 구조도, 단위 및 ROS smoke 규격 동기화. 현장 수치 미확정, 실물/sim 비활성.
- v0.2 바이너리/IDL과 호환되지 않으므로 동일 v0.3 SHA로 전체 재빌드 필요.

## v0.2 (검토용, 아직 동결/실물 검증되지 않음)
- 기본 v0.1 템플릿 + AGENTS, 파트별 개발/통합/인계 문서 및 계약 JSON.
- ComputeApproach 서비스 추가: 관제는 Nav2 Action lifecycle, 주행 패키지는 접근 자세 검증.
- MotionPermit 메시지 및 제어권 계약 추가: 실제 gate는 미구현.
- MissionStatus.requested_mode 추가: 요청과 실제 허가 구분.
- FollowTarget에 mission_id 및 final_distance_valid 추가: 오래된 작업/거리 실패 구분.
- 오류 코드, 시간, QoS, 필드 및 fail-closed 템플릿/검증 정의.
- 이전 v0.1과 IDL 호환되지 않는다. 공통 기준 SHA로 전체 재빌드 필요.
- 현재 ROS smoke 및 실제 장비 결과는 CI/현장 검증 전까지 미검증으로 표시한다.

## v0.1 (기존 패치)
- 초기 5개 핵심 패키지, Message/Action, 순수 FSM, isolated fake 상태 시험.

## ryu 추종/회피 기능 통합

- kim_integrated_ws 실행/라이프사이클 복구 기반 유지, ryu 더미 회피/ByteTrack/정렬/재탐색/Nav2 튜닝 반영.
- 선택적 ROI 시작 신호 및 기존 TargetMap 호환, 자동 dummy_costmap 실행. 실기 재시험 대기.
