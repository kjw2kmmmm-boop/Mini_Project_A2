# 모델 가중치 관리

| 카메라 | 경로 | 상태 |
|---|---|---|
| 외부 고정 웹캠 | `webcam/yolo8n_best.pt` | 기존 Mini_Project 모델을 동일 Git blob으로 이동. 추론 성능/클래스 검증은 비전 담당자 제출 대상 |
| TurtleBot4 OAK-D | `models/best.pt` (workspace root) | 팀원 V3 원본, rc_mini_v3에서 사용 |

외부 웹캠 모델 Git blob SHA: `9fb03cf332dbc41547ae15c7f7942f99a63693c5` (6,498,666 bytes).
가중치의 학습 데이터, 클래스, 학습 버전, 검출 성능, 사용 권한은 확인 후 인계 양식에 기록한다.
현재 파일은 이미 팀 브랜치에 올라온 모델이므로 보존한다. 추가 가중치는 별도 승인 전 Git에 올리지 않는다.
`setup.py`는 이 모델만 설치하며, 경로는 `share/rc_vision/weights/webcam/yolo8n_best.pt`이다.
독립 USB webcam_yolo_node는 이 모델을 로드해 추론한다. 실제 모델 성능은 현장 검증 대상이다. 외부 모델과 OAK-D 모델을 자동으로 혼용하지 않는다.
