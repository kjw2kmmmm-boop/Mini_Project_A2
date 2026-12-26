# rc_mini_v3: 미니프로젝트 v3 (RC Follower)

v2(`~/mini_project_v2_ws`)는 그대로 두고 만든 버전이다. 노드는 `rc_follower` 하나다.

| 단계 | 하는 일 |
|---|---|
| 1차 | 웹캠(김건영님 `rc_vision_node`)의 `/rc_car/global_goal`에 RC카 위치가 오면 undock → Nav2로 RC카 앞까지 간다 |
| 2차 | RC카가 웹캠과 OAK-D 모두에서 사라지면 마지막으로 본 곳 앞까지 가고, 제자리에서 한 바퀴 돌며 OAK-D로 찾는다. 찾으면 따라가고, 다시 놓치면 또 돈다. 한 바퀴 돌아도 못 찾으면 멈춰 웹캠을 기다린다 |

- **우선순위**: 웹캠 위치로 출발하고, OAK-D가 2 m 안에서 RC카를 확인하면 OAK-D 위치를 쓴다. OAK-D가 놓치면 웹캠 위치, 둘 다 없으면 2차 찾기다.
- **놓침의 기준**: 위치가 `lost_timeout_sec`(2초) 넘게 안 들어오면 놓친 것으로 본다. 웹캠이 `detected=false`를 보내거나 토픽이 끊겨도 마찬가지다. 한두 프레임 놓친 것으로는 찾기를 시작하지 않는다.
- **끝내기**: 따라가기는 Ctrl+C 전까지 계속한다. Ctrl+C를 누르면 멈춘 뒤 도크로 돌아가 도킹한다. 돌아가는 중에 한 번 더 누르면 그 자리에 멈춘다.

## v2에서 바뀐 것

- **웹캠 입력**: v2의 자체 웹캠 노드(`detection_alert`)를 뺐다. 대신 팀 웹캠 노드의 `rc_interfaces/TargetMap`을 받는다. `detected`와 `position_valid`가 모두 참일 때만 위치로 쓴다.
- **2차 찾기**: 강사님 클래스(TurtleBot4Navigator)에 이미 있는 `spin()`(Nav2 Spin)을 쓴다. 판단은 `helpers.search_step` 함수 하나에 모았다.
- **가상(Gazebo) 실행**: 가상 OAK-D에는 compressed 토픽이 없어서 `rgb_compressed: false`로 raw를 받는다. 가상 값은 `config/rc_follower_sim.yaml`에 따로 둔다.
- **이름 정리**: 노드는 `rc_follower`다. 파라미터 `target_topic`은 `webcam_topic`, `target_timeout_sec`는 `lost_timeout_sec`로 바꿨다.

## 1. 옮기기와 빌드 (GPU PC)

```bash
# [GPU PC] zip 을 받은 폴더에서. 홈에 이미 mini_project_v3_ws 가 있으면 풀기 전에 확인한다
unzip mini_project_v3_ws.zip -d ~     # → ~/mini_project_v3_ws (src, models/best.pt, sim_env.sh)
```

`~/mini_project_v3_ws/src`에는 다음 두 패키지가 있다.

- `rc_mini_v3`
- `rc_interfaces`: 팀 저장소 Mini_Project 브랜치(7a8fc31)에서 수정 없이 복사한 것이다. 그 PC의 같은 워크스페이스에 팀 저장소가 이미 있으면 이 사본은 지운다. 같은 이름의 패키지가 둘이면 빌드가 멈춘다.

```bash
# [GPU PC] rokey_venv 와 ROS 를 평소처럼 켠 터미널
cd ~/mini_project_v3_ws
colcon build        # --symlink-install 은 쓰지 않는다 (v2 README 와 같은 이유: venv 의 ultralytics 를 못 찾음)
source install/setup.bash
python3 -m pytest src/rc_mini_v3/test -q
```

- **OAK-D 모델**: zip에 `models/best.pt`(OAKD_ROS_Depth_Test 의 모델, 수정 없음)를 같이 넣었다. 실행할 때 `-p model_path:=$HOME/mini_project_v3_ws/models/best.pt`로 준다.
- **설정 파일**: yaml은 src 폴더의 파일을 바로 읽는다. yaml만 고쳤으면 다시 빌드하지 않아도 되고, 코드(.py)를 고쳤으면 다시 빌드한다.

## 2. 가상(Gazebo)에서 시험

가상 환경은 zip에 같이 넣은 `~/mini_project_v3_ws/sim_env.sh`(handoff 사본, 수정 없음)를 쓴다. 도메인 50에서 이 PC 안에서만 통신해서 실제 로봇과 분리된다.

가상에는 웹캠이 없어서 웹캠 토픽은 명령으로 직접 보낸다. 가상 창고에는 RC카도 없어서 OAK-D로는 찾지 못한다. 그래서 가상에서는 다음 흐름까지 시험할 수 있다.

- 1차 이동
- 사라짐 → 마지막으로 본 곳 → 한 바퀴 회전 → 멈춤
- 다시 보임 → 이동

```bash
# [GPU PC] 터미널 1 (가상 모드)
source ~/mini_project_v3_ws/sim_env.sh
sim-start
```

```bash
# [GPU PC] 터미널 2 (가상 모드): 가짜 웹캠. RC카가 보이는 상태
source ~/mini_project_v3_ws/sim_env.sh && source ~/mini_project_v3_ws/install/setup.bash
ros2 topic pub -r 5 /rc_car/global_goal rc_interfaces/msg/TargetMap \
  "{header: {frame_id: map}, detected: true, position_valid: true, confidence: 0.9, position: {x: 2.0, y: 1.0}}"
```

- x, y는 RViz의 Publish Point로 지도에서 빈 곳을 찍어 확인한 좌표로 바꾼다.
- 웹캠에서 "사라지게" 하려면 Ctrl+C로 끄고 아래를 보낸다. 다시 보이게 하려면 위 명령을 다시 보낸다.

```bash
ros2 topic pub -r 5 /rc_car/global_goal rc_interfaces/msg/TargetMap "{header: {frame_id: map}, detected: false, position_valid: false}"
```

```bash
# [GPU PC] 터미널 3 (가상 모드, rokey_venv): sim yaml 을 뒤에 둔다 (뒤 파일이 덮어씀)
source ~/mini_project_v3_ws/sim_env.sh && source ~/mini_project_v3_ws/install/setup.bash
ros2 run rc_mini_v3 rc_follower --ros-args \
  --params-file ~/mini_project_v3_ws/src/rc_mini_v3/config/rc_follower.yaml \
  --params-file ~/mini_project_v3_ws/src/rc_mini_v3/config/rc_follower_sim.yaml \
  -p model_path:=$HOME/mini_project_v3_ws/models/best.pt
```

- **로그 순서**: `[1/4]` 웹캠 대기 → `[2/4]` undock → `[3/4]` 초기 위치, Nav2 대기 → Enter → `[4/4]` 따라가기
- **사라짐을 보냈을 때**: "사라졌습니다 → 찾기 시작" → (마지막으로 본 곳 앞으로) → "360° 돌며 찾습니다" → "한 바퀴 돌아도 못 찾아 멈춥니다"
- **초기 위치**: 가상 초기 위치 `[-0.4, 0.0] SOUTH`는 계산값이다. 처음 한 번 RViz로 확인한다.
- **주의**: 가상 실험에는 `-r __ns:=/robot2`를 붙이지 않는다(handoff 메모).

## 3. 실제 로봇 robot2

로봇은 dock에 둔 채로 시작한다. undock은 노드가 직접 한다.

**웹캠 보정 승인이 먼저다.** 팀 웹캠 노드는 아래 두 가지가 갖춰져야 위치(`position_valid=true`)를 낸다(코드로 확인).
- `webcam_params.yaml`의 `camera_id`가 고정 번호(0 이상)여야 한다.
- `approved_calibration_sha256`에 4점 보정 SHA256이 들어가 있어야 한다.

```bash
# [GPU PC] 모니터 1: 로봇 접속 → 접속한 뒤 [로봇]에서 top
ssh ubuntu@192.168.107.102
# [GPU PC] 모니터 2: 네트워크
ping 192.168.107.102
# [GPU PC] 터미널 1: localization
ros2 launch turtlebot4_navigation localization.launch.py namespace:=/robot2 map:=<robot2_map_v2.yaml>
# [GPU PC] 터미널 2: RViz
ros2 launch turtlebot4_viz view_navigation.launch.py namespace:=/robot2
# [GPU PC] 터미널 3: 웹캠 (팀 저장소 docs/WEBCAM_MAP.md 명령. camera_id 는 실제 번호로)
ros2 run rc_vision webcam_yolo_node --ros-args \
  --params-file "$(ros2 pkg prefix --share rc_vision)/config/webcam_params.yaml" -p camera_id:=3
# [GPU PC] 터미널 4: rc_follower (이름공간과 TF 리맵은 강사 3_3 실행법과 같음)
ros2 run rc_mini_v3 rc_follower --ros-args -r __ns:=/robot2 \
  -r /tf:=/robot2/tf -r /tf_static:=/robot2/tf_static \
  --params-file ~/mini_project_v3_ws/src/rc_mini_v3/config/rc_follower.yaml -p model_path:=$HOME/mini_project_v3_ws/models/best.pt
# [GPU PC] 터미널 5: Nav2. 터미널 4 로그에 [3/4] 가 뜬 뒤에 켠다
ros2 launch turtlebot4_navigation nav2.launch.py namespace:=/robot2
```

- **Nav2를 [3/4] 뒤에 켜는 이유**: dock 중에는 라이다가 꺼져 있어서 지도 좌표(map → base_link)가 생기지 않는다. 그래서 Nav2가 다 켜지지 않는다.
- **초기 위치**: `initial_pose_xy`와 `initial_direction`은 undock 직후 로봇 자리다. RViz에서 보고 정한다. 방향 이름은 dock 기준이다.
- **실제 주행**: 강사님·조교 확인 뒤에 한다.

## 확인한 것 / 못 한 것

- **이 PC에서 확인함**
  - 빌드
  - 단위 시험 9개
  - 실제 로봇과 분리된 도메인에서 아래 순서
    - `detected=false`로는 출발하지 않음
    - 유효한 위치가 오면 undock 호출
    - Ctrl+C로 목표 취소
- **아직 확인 못 함**
  - 가상(Gazebo) 실행: 이 PC에는 GPU가 없다.
  - 실제 undock, Nav2 이동, 회전 탐색, OAK-D로 찾아서 따라가기
