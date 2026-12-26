# TurtleBot4 작업 인수인계 (2026-12-24)

다른 컴퓨터의 Claude Code에서 "HANDOFF.md 읽고 이어서 도와줘"라고 하면 됩니다.

## 환경
- ROS 2 Jazzy, 워크스페이스 `~/turtlebot4_ws`, 실습 패키지 `src/day3`
- 실제 로봇: 네임스페이스 `/robot2`, `ROS_DOMAIN_ID=2`, discovery server 사용
- 지도: `src/map/robot2_map_v2.yaml`
- `ultralytics`는 `~/venvs/rokey_venv`에만 설치됨 (시스템 python에는 없음)

## 진단: nav_through_poses가 바로 끝나던 문제
- 증상: 4개 지점 주행이 1.5~1.85초 만에 `Goal succeeded` 후 도킹
- 원인(로그와 코드로 진단, 재주행 검증은 안 함): 도착 판정은 경로의 끝점만 봄.
  당시 최종 지점 (0.5, 0)/(0.6, 0)이 첫 지점 (1.5, -0.21)으로 가는 길목에 있어
  허용 오차(0.25 m, 0.25 rad)에 바로 들어옴
- 권장 수정: `3_1_b_nav_through_poses.py`의 `startThroughPoses`를
  `startFollowWaypoints`로 변경. Claude는 이 파일을 수정하지 않음
- 이후 이 파일의 좌표가 (1.0,-0.5), (1.0,-1.0), (1.5,0.0), (0.5,-1.0)으로 바뀌어 있었음.
  새 좌표의 주행 결과는 확인하지 않음

## day3 코드의 시뮬레이션 가능 여부 (코드 확인만 함, 실행 안 함)
- 가능해 보임: `sim_depth_checker`, `sim_depth_to_3d`, `sim_depth_to_nav_goal`(Nav2 필요)
- 수정 필요: `sim_nav_to_person` (38번 줄 모델 경로의 `$HOME`이 치환되지 않음, ultralytics 필요)
- `3_1_*`: 가상/실제 공용. 좌표가 가상 맵에 맞는지 확인 필요
- `3_3_*`: 실제 로봇 카메라 토픽용이라 그대로는 시뮬레이션 불가
- `nav_to_pose`: setup.py에는 있지만 소스 파일 없음

## 가상 실험 (실제 로봇과 분리)
- 새 터미널마다 `source ~/turtlebot4_ws/sim_env.sh` (도메인 50, localhost 전용)
- 터미널 1: `sim-start` / 터미널 2: `ros2 run day3 sim_depth_checker`
- 확인됨: 이 설정에서 `/robot2` 토픽이 보이지 않음
- 미확인: 시뮬레이터 실제 실행
- 주의: 가상 실험에 `-r __ns:=/robot2`를 붙이지 말 것. `pkill`/`killall`로 ROS를 끄지 말 것
- 실제 로봇용 localization은 사용자의 별도 실험용이므로 끄지 말 것

## 다른 컴퓨터에서 필요한 것
- ROS 2 Jazzy, TurtleBot4 시뮬레이터 패키지, `~/turtlebot4_ws/src` 코드와 빌드
- `sim_env.sh`를 `~/turtlebot4_ws/`에 복사

## 이 묶음에 들어 있는 것
- `ros_logs/`: 2026-12-24 18:17~18:35 주행의 원본 로그
  - `bt_navigator_8433_*`, `controller_server_8428_*`: 목표 시작/성공 시각
  - `python3_*`: 주행 스크립트 실행별 로그 (8761, 8877 단일 목표 / 9043, 9174, 9219, 9331, 9541 4개 지점 / 9430 중간에 끝남)
  - `amcl_8333_*`: 초기 위치 설정
- `day3/`: 묶은 시점의 실습 코드 (로그 당시와 좌표가 다름)
- `map/`, `config/`: robot2 지도, Nav2/localization 설정
