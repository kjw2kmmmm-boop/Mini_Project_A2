# 목표 시스템 구조

```mermaid
flowchart TD
    B[rc_bringup] --> C[rc_control]
    W[rc_vision webcam] -->|TargetMap| C
    C -->|ComputeApproach service| A[rc_navigation approach planner]
    C -->|NavigateToPose action| N[Nav2]
    C -->|FollowTarget action| F[rc_navigation follower]
    O[rc_vision OAK-D] -->|TargetRelative| F
    O -->|TargetRelative| C
    N -->|nav candidate| G[exclusive velocity gate]
    F -->|follow candidate| G
    C -->|MotionPermit| G
    G --> S[collision monitoring / watchdog]
    S -->|single cmd_vel| R[TurtleBot4]
```

- 관제는 하나의 미션 ID와 고수준 FSM, Action goal lifecycle 및 이동 허가를 소유한다.
- 비전은 관측만 발행한다. 주행 패키지는 지점 계산/지도 및 추종 Action 구현 담당.
- rc_interfaces는 공통 IDL만 제공하며 다른 기능 패키지를 import하지 않는다.
- Nav2/추종 후보 명령과 실제 로봇 속도는 분리. physical shutdown, 안전 센서 및 gate는 실제 검증 필수.
- rc_bringup은 환경에 따른 노드/namespace/remap과 설정을 관리한다.

## 현재 구현과 미구현
현재: 인터페이스 v0.2 초안, 순수 FSM 및 fake 상태 시나리오, 격리 fail-closed ROS 템플릿,
정적 계약 검사와 ROS transport smoke 코드. 실제 센서/로봇 호출은 없다.
미구현: calibration, 비전 모델/Depth, 실제 ComputeApproach와 Nav2 client, 추종 제어,
motion permit producer 및 velocity gate/collision monitoring, real/sim Launch.
Fake 모드는 /rc_car/fake/*만 사용하고 속도를 발행하지 않는다.
