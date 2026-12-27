# V3 ROS 2 인터페이스

실기 통신의 전체 설명과 파라미터는 [V3_RUNTIME.md](V3_RUNTIME.md) 참조.
프로젝트의 활성 사용자 메시지는 `rc_interfaces/msg/TargetMap`이다. 다른 기존 IDL은 호환성을 위해 그대로 유지하나 V3에서 사용하지 않는다.
아래는 소스/설정 기준 예상 통신이며 실제 타입, QoS, 발행자 및 제어권을 현장에서 확인한다.

| Endpoint | Type | 발행/서버 → 구독/클라이언트 |
|---|---|---|
| `/rc_car/global_goal` | `rc_interfaces/msg/TargetMap` | rc_vision/webcam_yolo_node → rc_mini_v3/rc_follower |
| `/rc_vision/rc_car_point` | `geometry_msgs/msg/PointStamped` | rc_vision/webcam_yolo_node → diagnostic |
| `/rc_vision/dummy_point` | `geometry_msgs/msg/PointStamped` | rc_vision/webcam_yolo_node → rc_follower/dummy_costmap |
| `/robot2/yolo_obstacles` | `sensor_msgs/msg/PointCloud2` | dummy_costmap → Nav2 global/local obstacle layers |
| `/rc_event/started` | `std_msgs/msg/String` | optional external ROI publisher → follower (Reliable/Transient Local, enabled only with require_start_event) |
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
