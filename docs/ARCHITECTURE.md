# PC 중심 시스템 아키텍처 — v0.5
![System architecture](images/system_architecture.svg)
USER PC: 외부 웹캠 YOLO/map 교정 + OAK-D RGB-D YOLO/TF, Mission Control, 안전 접근 계산, AMCL/Nav2, RViz 및 Monitor.
TurtleBot4: Raspberry Pi 센서/ROS 전송, OAK-D/LiDAR/odom/TF, Create 3 구동/기본 안전.
웹캠 1차 접근 후 OAK-D 우선 추종; 웹캠 fallback, 두 센서 상실 후 재탐색. Nav2 NavigateToPose/Spin 사용 계획; 직접 추종 속도 발행 없음.
![ROS 구조](images/ros_communication.svg)
실제 안전 경로, Action/Costmap 검증, 도킹은 별도 현장 승인. 현재 preview는 후보/상태만 출력하고 실제 이동 금지.
[ROS 계약](INTERFACES.md) · [인계](FOLLOW_INTEGRATION.md)
