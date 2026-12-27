# 팀원 웹캠 PC 전용 분산 실행

메인 PC는 USB 웹캠을 직접 연결하거나 웹캠 노드를 실행하지 않는다. 팀원 PC의 기존 성공한 웹캠 WS(객체 인식·교정·ROI 이벤트)를 그대로 사용한다. 메인에서 `rc_vision`은 COLCON_IGNORE로 빌드 제외하며 사용자 IDL도 실기 실행 의존성이 아니다.

## 팀원 웹캠 PC

- 실제 웹캠, 해당 PC의 모델, 기존 교정 및 ROI 이벤트 노드를 실행한다.
- ROS_DOMAIN_ID=2, rmw_fastrtps_cpp, 팀 공식 Discovery Server 설정을 메인과 일치시킨다. 두 PC의 시간 동기 및 map=robot2_map_v2 기준 좌표(m)를 확인한다.
- 이전 trial의 latched start를 팀 발행자에서 초기화한 후 새 ROI 진입 시 `start`를 보낸다. String 이벤트 자체는 시간 정보가 없다.
- 세 토픽은 namespace 없이 아래와 같이 발행한다. 더미 검출이 없더라도 publisher는 발견 가능해야 하며, 더미 위치를 가짜로 발행하지 않는다.

| 토픽 | 타입 | QoS |
|---|---|---|
| /rc_vision/rc_car_point | geometry_msgs/msg/PointStamped | Reliable / Volatile |
| /rc_event/started | std_msgs/msg/String | Reliable / Transient Local |
| /rc_vision/dummy_point | geometry_msgs/msg/PointStamped | Reliable / Volatile |

PointStamped는 frame_id=map, 실제 촬영/관측의 유효 stamp, 유한한 x/y(m)를 포함한다. 메인 follower는 RC 좌표의 stamp와 수신 나이가 기본 1.2초 이내인지 확인한다.
`/rc_car/global_goal`과 `/rc_vision/target_point`는 팀 측 진단에 필요하면 유지하지만 메인 주행 입력이 아니다.

## 메인 PC

같은 venv로 non-symlink 빌드 (`colcon build --packages-up-to rc_bringup`), 새 터미널에서 venv만 활성화한 뒤:

```bash
bash scripts/integrated_preflight.sh main
bash scripts/integrated_preflight.sh real
```

두 번째 명령은 세 토픽의 발행자 각각 정확히 하나와 타입/QoS를 검사한다. `graph` 모드는 상세 조회이다. 실제 발행 호스트, 카메라 교정 정확도, 좌표·stamp freshness, 이벤트 의미 및 안전은 graph만으로 보증하지 않는다.

팀 공식 실기 ROS 환경의 별도 셸에서 `ros2 topic info /rc_vision/rc_car_point -v`, `ros2 topic echo /rc_vision/rc_car_point --once`, `ros2 topic echo /rc_event/started --qos-durability transient_local --qos-reliability reliable`, `ros2 topic info /rc_vision/dummy_point -v`로 실제 입력을 확인한다. 실제 시험에서 임의 start를 발행하지 않는다.

수동 실행은 [INTEGRATION.md](../INTEGRATION.md), 자동 실행은 [QUICK_RUN.md](QUICK_RUN.md)를 따른다.
메인에는 CAMERA_ID, CALIBRATION_FILE, CALIBRATION_SHA256, 웹캠 YOLO 모델이 필요 없다.

## 참고 어댑터 보존

저장소의 `src/rc_vision`, 교정 도구 및 웹캠 모델은 팀 측 참고 자료로 보존했다. 기존 팀 WS를 사용하는 경우 수정하거나 별도 빌드할 필요 없다.
정말 필요한 경우에만 **별도 팀원 웹캠 PC checkout**에서 `src/rc_vision/COLCON_IGNORE`를 제거하고 `colcon build --packages-up-to rc_vision rc_navigation`으로 빌드한다.
교정은 [WEBCAM_MAP.md](WEBCAM_MAP.md)를 참조하며, 승인 카메라 번호·JSON 절대경로·SHA256을 해당 PC에서 설정한 뒤 `bash scripts/run_webcam.sh`를 실행한다. 이 참고 어댑터는 ROI 이벤트를 자체 생성하지 않으므로 팀 ROI 노드가 별도로 필요하다.
메인 PC에서 이 경로를 활성화하지 않는다.

## 통합 검증 기준

`ryu`의 20c4705a 및 개선 브랜치 0fbfd2b 기준으로 PointStamped와 ROI String 수신, Enter 제거, 더미 장애물 변환, ryu Nav2 튜닝을 확인했다. 이 정리에서는 follower, first_approach, dummy_costmap, follower YAML 및 Nav2 YAML을 변경하지 않는다. 양 브랜치 Nav2 YAML blob은 동일하다. 1차 접근 0.9m 고정 반경의 후보·footprint·LOS·ComputePathToPose 검증과 이동 대상에 대한 재계획도 유지한다.
실기 현장에서는 팀원 PC의 map/stamp, ROI 새 이벤트, 더미 좌표 및 costmap 잔류, 실제 추종/정지/재탐색을 확인해야 한다. 더미 costmap의 marking-only 설정은 기존 그대로이며 TTL 만료가 지도 셀의 즉시 clearing을 뜻하지 않는다.
