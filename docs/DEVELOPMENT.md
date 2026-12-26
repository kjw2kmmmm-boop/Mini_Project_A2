# 담당자별 모듈 개발 — v0.5
![모듈 개발](images/module_workflow.svg)
- 외부 비전: webcam_yolo_node, TargetMap(map), 교정 승인 유지.
- OAK-D: oakd_tracking_node / oakd_measurement, 별도 모델 및 oakd_tracking.yaml, 관측 시각 TF → 연속 TargetMap.
- 관제: follow_policy + follow_preview_node, START/STOP 및 source 선택, 목표 갱신·상실 탐색. 실제 Action 관리는 후속 검증.
- 주행: approach_goal + follow_candidate_node; geometry 후보만, 실제 검증과 Nav2 Action/Spin은 별도 연동.
- 안전: velocity_mux_node는 fail-closed scaffold, 실제 단일 gate/lease/robot timeout 승인 전 운동 금지.
- 현재는 단위→격리 preview→실제 연동 승인 순서. 타 패키지 직접 import 금지; ROS 인터페이스 사용.
- 각 담당자는 독립 기능, 모델/교정 SHA, 환경/명령/성공·실패 증거를 [인계 양식](HANDOFF_TEMPLATE.md)에 기록.
- 실행과 미확정 사항: [V3 통합 인계](FOLLOW_INTEGRATION.md), [시험](TEST_PLAN.md), [실물 프로필](REAL_ROBOT_ENV.md).
