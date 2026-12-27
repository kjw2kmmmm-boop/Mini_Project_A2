# V3 ROS 2 인터페이스

실기 통신의 전체 설명과 파라미터는 [V3_RUNTIME.md](V3_RUNTIME.md) 참조.
실기 제어는 표준 PointStamped와 String을 사용한다. 사용자 IDL TargetMap은 로컬 웹캠 진단 출력 및 호환성을 위해 보존한다.
아래는 소스/설정 기준 예상 통신이며 실제 타입, QoS, 발행자 및 제어권을 현장에서 확인한다.

| Endpoint | Type | 발행/서버 → 구독/클라이언트 |
|---|---|---|
| `/rc_car/global_goal` | `rc_interfaces/msg/TargetMap` | rc_vision/webcam_yolo_node → 진단 (follower 미구독) |
| `/rc_vision/rc_car_point` | `geometry_msgs/msg/PointStamped` | 팀 웹캠 또는 rc_vision/webcam_yolo_node → rc_follower (RELIABLE/VOLATILE) |
| `/rc_vision/dummy_point` | `geometry_msgs/msg/PointStamped` | rc_vision/webcam_yolo_node → rc_follower/dummy_costmap |
| `/robot2/yolo_obstacles` | `sensor_msgs/msg/PointCloud2` | dummy_costmap → Nav2 global/local obstacle layers |
| `/rc_event/started` | `std_msgs/msg/String` | 팀 ROI 발행자 → follower (Reliable/Transient Local, 실기 필수) |
| `/rc_vision/target_point` | `geometry_msgs/msg/PointStamped` | rc_vision/webcam_yolo_node → diagnostic |
| `/robot2/oakd/rgb/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | TurtleBot4 → rc_follower |
| `/robot2/oakd/stereo/image_raw` | `sensor_msgs/msg/Image` | TurtleBot4 → rc_follower |
| `/robot2/oakd/rgb/camera_info` | `sensor_msgs/msg/CameraInfo` | TurtleBot4 → rc_follower |
| `/robot2/scan` | `sensor_msgs/msg/LaserScan` | TurtleBot4 → AMCL/Nav2 |
| `/robot2/odom` | `nav_msgs/msg/Odometry` | TurtleBot4 → AMCL/Nav2 |
| `/robot2/tf` | `tf2_msgs/msg/TFMessage` | TurtleBot4/AMCL → PC |
| `/robot2/tf_static` | `tf2_msgs/msg/TFMessage` | TurtleBot4 → PC |
| `/robot2/map` | `nav_msgs/msg/OccupancyGrid` | Map Server → PC |
| `/robot2/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | AMCL → PC |
| `/robot2/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Navigator/RViz → AMCL |
| `/robot2/cmd_vel_nav` | `geometry_msgs/msg/TwistStamped` | Nav2 → velocity_smoother |
| `/robot2/cmd_vel_smoothed` | `geometry_msgs/msg/TwistStamped` | velocity_smoother → collision_monitor |
| `/robot2/cmd_vel` | `geometry_msgs/msg/TwistStamped` | collision_monitor → Create 3 bridge |
| `/robot2/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2/robot → rc_follower |
| `/robot2/spin` | `nav2_msgs/action/Spin` | Nav2/robot → rc_follower |
| `/robot2/dock` | `irobot_create_msgs/action/Dock` | Nav2/robot → rc_follower |
| `/robot2/undock` | `irobot_create_msgs/action/Undock` | Nav2/robot → rc_follower |
| `/robot2/rc_follower/finish` | `std_srvs/srv/Trigger` | Launch 모드 Follower 정상 복귀 요청 (비상정지 아님) |

[기계 판독 계약](contracts.json) · [실행 가이드](../INTEGRATION.md).
