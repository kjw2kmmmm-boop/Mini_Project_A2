# Mini_Project_A2: TurtleBot4 RC Car Detection & Tracking

![Mission Flowchart](./docs/flowchart.png)

![ROS2](https://img.shields.io/badge/ROS2-Humble-blue) ![Python](https://img.shields.io/badge/Python-3.10-yellow) ![YOLOv8](https://img.shields.io/badge/YOLO-Ultralytics-green) ![TurtleBot4](https://img.shields.io/badge/Robot-TurtleBot4-orange)

두산 로키(Doosan Rokey) 부트캠프 미니 프로젝트 저장소입니다.
외부 웹캠으로 사각지대의 RC Car를 탐지하여 출발하고, Nav2 장애물 회피 주행 후 자체 카메라(OAK-D)로 RC Car를 재탐지하여 접근 및 추종합니다.

---

## 1. System Architecture & Flow

```mermaid
flowchart TD
    subgraph External [1. 외부 감시 영역]
        W[외부 웹캠] -->|사각지대 RC Car 탐지| W_NODE(webcam_yolo_node)
    end

    subgraph Control [2. 메인 제어 및 자율주행]
        W_NODE -->|/rc_car/global_goal| FSM{mission_fsm_node}
        FSM -->|목표 좌표 전송| NAV2[Nav2 자율주행 & 장애물 회피]
    end

    subgraph Robot [3. TurtleBot4 로컬 인식 및 추종]
        NAV2 -->|목표 부근 도달 / 시야 확보| OAK[OAK-D 자체 카메라]
        OAK -->|RC Car 재탐지| R_NODE(oakd_yolo_node)
        R_NODE -->|/rc_car/local_target| FOLLOW[follower_node]
        FOLLOW -->|/cmd_vel 접근 및 추종| BASE((TurtleBot4 구동))
    end
```

---

## 2. Repository Structure

```text
Mini_Project_A2/                  # ROS 2 Workspace Root
├── README.md
├── .gitignore
└── src/
    ├── rc_vision/                # [비전 패키지] YOLO 기반 객체 탐지
    │   ├── config/               # 카메라 캘리브레이션 및 YOLO 파라미터 (.yaml)
    │   ├── launch/               # 비전 노드 통합 실행 (.launch.py)
    │   ├── weights/              # 학습된 YOLO 가중치 파일 (best.pt)
    │   ├── rc_vision/            # 파이썬 노드 소스 코드 (웹캠 / OAK-D 탐지)
    │   ├── package.xml
    │   └── setup.py
    │
    └── rc_navigation/            # [주행 패키지] 자율주행 및 추종 제어
        ├── config/               # Nav2 및 제어 파라미터 (.yaml)
        ├── launch/               # 전체 미션 브링업 실행 (.launch.py)
        ├── maps/                 # SLAM 작성 맵 파일 (.yaml, .pgm)
        ├── rc_navigation/        # 파이썬 노드 소스 코드 (FSM 상태제어 / 추종)
        ├── package.xml
        └── setup.py
```

---

## 3. Quick Start (Ubuntu ROS 2)

```bash
git clone [https://github.com/kjw2kmmmm-boop/Mini_Project_A2.git](https://github.com/kjw2kmmmm-boop/Mini_Project_A2.git)
cd Mini_Project_A2
colcon build --symlink-install
source install/setup.bash
```
