# 개발 단계 및 통합 인계 기준
현재 MVP: 웹캠 1차 접근 + OAK-D 우선 Nav2 추종 및 재탐색. 정지 RC카의 고정 2차 접근은 이전 시나리오이며 더 이상 현재 미션에 포함하지 않는다.

| 담당 | 개발·인계 |
|---|---|
| 외부 비전 | TargetMap, map 교정 승인 및 독립 위치 오차 |
| OAK-D | 연속 TargetMap, RGB-D/TF 정합·거리 보정, 모델 별도 관리 |
| 관제 | V3 추종 정책, START/STOP, source 전환, goal/cancel/Spin lifecycle |
| 주행 | GLOBAL/FOLLOW 후보 검증, Nav2 재계획·장애물·정지 피드백 |
| 안전 | 단일 속도 gate, lease/watchdog, 물리 정지, 도킹 제어 경로 |
| Monitor | TargetMap/MissionStatus 표시, 작업자 Trigger |
| 통합 | ROS 계약, preview, CI, Gazebo/실물 승인 및 증거 |

1. 단위 정책 및 인계 테스트 → 2. 격리 ROS preview → 3. 실제 Action/Costmap/안전 경로 연동 → 4. Gazebo 및 실물 승인 시험.
현 수치는 팀 V3 개발값. 속도/정지거리·센서 정합·TF/시간·도킹·실제 장애물 시험은 승인 필요. [V3 인계](FOLLOW_INTEGRATION.md).
