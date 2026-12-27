"""RC Follower (미니프로젝트 v3): RC카를 찾아가고 따라가는 AMR 노드. 실행 위치: PC (실제 로봇·가상 모두).

1차: 웹캠(김건영님 rc_vision_node)의 /rc_car/global_goal 에 RC카 위치가 오면 undock → Nav2로 RC카 앞까지 간다.
2차: RC카가 웹캠과 OAK-D 모두에서 사라지면, 마지막으로 본 곳 앞까지 간 뒤 제자리에서 한 바퀴 돌며 OAK-D로 찾는다.
     찾으면 따라가고, 다시 놓치면 또 돈다. 한 바퀴 돌아도 못 찾으면 멈춰 웹캠을 기다린다. Ctrl+C 전까지 계속.

강사 코드를 뼈대로 했다.
- 시작 순서: day3 숙제와 3_1_a 순서 (이벤트 → undock → 초기 위치 → Nav2 대기). TurtleBot4Navigator를 그대로 쓴다.
  dock 중에는 OAK-D와 라이다가 꺼져 있어(TurtleBot4 power_saver) undock 뒤에야 영상과 scan이 들어온다.
- OAK-D: 3_3_c, 3_3_d 방식 (RGB + depth 시간 맞춤, K로 3D 계산, TF로 map 변환)
- 따라가기: 3_2_d 방식 (RC카를 볼 때마다 Nav2 목표 갱신)
- 회전 탐색: TurtleBot4Navigator(BasicNavigator) 에 이미 있는 spin() (Nav2 Spin 동작)
우리 것으로 더한 것
- 목표를 RC카 자리 대신 stop_distance_m 앞에 둔다 (라이다가 낮은 RC카를 못 봄)
- 가까우면 멈추고, 멀어지면 다시 따라간다
- Ctrl+C 때 Nav2 목표를 취소한다 (로봇 정지)

실행: README.md (실제 로봇은 config/rc_follower.yaml, 가상은 config/rc_follower_sim.yaml)
구독: webcam_topic (rc_interfaces/TargetMap, map), OAK-D rgb / depth / camera_info (이름공간 기준 상대 이름)
"""
import math
import os
import threading
import time

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
import tf2_geometry_msgs  # noqa: F401  tf_buffer.transform 이 PointStamped 를 다룰 수 있게 등록한다
from tf2_ros import Buffer, TransformException, TransformListener
from nav2_simple_commander.robot_navigator import TaskResult
from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Directions, TurtleBot4Navigator
from ultralytics import YOLO

from rc_mini_v3.helpers import (approach_pose, approach_step, best_box, box_depth_m, goal_changed,
                                pixel_to_camera, search_spin_rad, search_step)

WINDOW = 'RC Follower (OAK-D)'


class RcFollower(Node):
    """웹캠 신호로 출발하고, OAK-D(없으면 웹캠)로 본 RC카 앞까지 Nav2 목표를 갱신한다."""

    def __init__(self):
        super().__init__('rc_follower')
        param = self._param
        model_path = os.path.expanduser(param('model_path', ''))
        if not os.path.isfile(model_path):
            raise RuntimeError(f'model_path 파일이 없습니다: "{model_path}" (config/rc_follower.yaml 확인)')
        self.model = YOLO(model_path)
        self.target_class = param('target_class', 'rc_car')
        self.confidence_min = param('confidence_min', 0.5)
        self.map_frame = param('map_frame', 'map')
        self.base_frame = param('base_frame', 'base_link')
        self.initial_xy = list(param('initial_pose_xy', [0.0, 0.0]))
        direction = param('initial_direction', 'NORTH')
        if direction not in TurtleBot4Directions.__members__:
            raise RuntimeError(f'initial_direction "{direction}" 은 없는 이름입니다. '
                               f'가능: {list(TurtleBot4Directions.__members__)}')
        self.initial_direction = TurtleBot4Directions[direction]
        self.wait_enter_before_go = param('wait_enter_before_go', True)
        self.stop_distance_m = param('stop_distance_m', 0.7)
        self.resume_margin_m = param('resume_margin_m', 0.3)
        self.goal_update_min_m = param('goal_update_min_m', 0.3)
        self.goal_update_period_sec = param('goal_update_period_sec', 1.0)
        self.detect_period_sec = param('detect_period_sec', 0.5)
        self.lost_timeout_sec = param('lost_timeout_sec', 2.0)
        self.roi_fraction = param('roi_fraction', 0.3)
        self.depth_min_m = param('depth_min_m', 0.2)
        self.depth_max_m = param('depth_max_m', 5.0)
        # [12-24 추가] OAK-D 위치를 믿는 최대 거리 (보정식을 적용한 뒤의 값, m)
        self.oakd_max_range_m = param('oakd_max_range_m', 2.0)
        self.depth_scale = param('depth_scale', 0.832)
        self.depth_offset_m = param('depth_offset_m', 0.097)
        self.search_spin_rad = param('search_spin_rad', 6.28)
        self.search_time_sec = param('search_time_sec', 20.0)
        self.dummy_ttl_sec = param('dummy_ttl_sec', 3.0)
        self.dummy_clearance_m = param('dummy_clearance_m', 0.65)
        self.show_window = param('show_window', True)

        self.navigator = TurtleBot4Navigator()
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.k = None          # 카메라 내부값 3x3
        self.info_w = None     # CameraInfo 원본 가로폭 (compressed 해상도 보정용)
        self.latest_rgb = None    # (rgb, 받은 시각 s)
        self.latest_depth = None  # (depth_m, depth frame_id, 받은 시각 s)
        self.last_overlay = None  # (box, label, 갱신 시각 s)
        self.started = False   # /rc_event/started 출발 신호 수신 여부
        self.webcam = None     # ((x, y), 받은 시각 s)  웹캠이 본 RC카
        self.oakd = None       # ((x, y), 받은 시각 s)  OAK-D가 본 RC카
        self.dummies = []      # [(x, y, 받은 시각 s)]  웹캠이 본 더미 장애물
        self.last_oakd_px = None  # (박스 중심 x, 이미지 가로폭, 받은 시각 s)
        self.holding = False   # RC카 가까이에서 멈춰 기다리는 중
        self.last_goal = None  # 마지막으로 보낸 목표 (x, y, yaw). None = 진행 중인 목표 없음
        self.goal_finished = False
        self.last_send_sec = -math.inf
        self.align_busy = False          # 미세 중앙 정렬 spin 진행 중 여부
        self.align_done_sec = -math.inf  # 마지막 정렬 spin 이 완전히 끝난 시각
        self.search_state = None  # 2차 탐색 단계 (helpers.search_step). None = 탐색 중 아님
        self.spin_start_sec = -math.inf  # spin 시작 시각 (도리도리 방지용)

        self.start_event_topic = param('start_event_topic', '/rc_event/started')
        event_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(String, self.start_event_topic, self.on_start_event, event_qos)
        self.create_subscription(PointStamped, param('webcam_topic', '/rc_vision/rc_car_point'), self.on_target, 10)
        self.create_subscription(PointStamped, param('dummy_topic', '/rc_vision/dummy_point'), self.on_dummy, 20)
        self.create_subscription(CameraInfo, param('camera_info_topic', 'oakd/rgb/camera_info'),
                                 self.on_info, qos_profile_sensor_data)
        # 실제 로봇은 raw 가 Wi-Fi 로 밀려서(12-23) compressed, 가상(Gazebo 다리)은 compressed 가 없어서 raw
        # RGB 와 Depth 를 따로 구독해 Depth(raw) 지연/누락이 RGB 화면을 멈추게 하지 않도록 한다
        self.rgb_compressed = param('rgb_compressed', True)
        self.create_subscription(CompressedImage if self.rgb_compressed else Image,
                                 param('rgb_topic', 'oakd/rgb/image_raw/compressed'),
                                 self.on_rgb, qos_profile_sensor_data)
        self.create_subscription(Image, param('depth_topic', 'oakd/stereo/image_raw'),
                                 self.on_depth, qos_profile_sensor_data)

    def _param(self, name, default):
        """파라미터를 선언하고 값을 돌려준다."""
        return self.declare_parameter(name, default).value

    def now_sec(self):
        return self.get_clock().now().nanoseconds / 1e9

    # ---------- 구독 콜백 ----------
    def on_start_event(self, msg):
        """웹캠 ROI 진입 출발 이벤트 (/rc_event/started, std_msgs/String)."""
        value = msg.data.strip().lower()
        if value in ('start', 'started', 'go', 'true', '1'):
            if not self.started:
                self.get_logger().info(f'웹캠 출발 신호 수신 ({self.start_event_topic}: "{msg.data}")')
            self.started = True
        elif value in ('stop', 'false', '0', ''):
            self.started = False
        else:
            self.get_logger().info(f'웹캠 이벤트 수신 ({self.start_event_topic}: "{msg.data}")')

    def on_target(self, msg):
        """웹캠 관측 (/rc_vision/rc_car_point, PointStamped, map)."""
        if msg.header.frame_id != self.map_frame:
            self.get_logger().warn(f'웹캠 좌표 frame "{msg.header.frame_id}" 이 {self.map_frame} 이 아니라 버립니다',
                                   throttle_duration_sec=5.0)
            return
        x, y = float(msg.point.x), float(msg.point.y)
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        self.webcam = ((x, y), self.now_sec())

    def on_dummy(self, msg):
        if msg.header.frame_id != self.map_frame:
            return
        x, y = float(msg.point.x), float(msg.point.y)
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        now = self.now_sec()
        for i, (ox, oy, _) in enumerate(self.dummies):
            if math.hypot(x - ox, y - oy) < 0.15:
                self.dummies[i] = (x, y, now)
                return
        self.dummies.append((x, y, now))

    def active_dummies(self, now_sec):
        self.dummies = [(x, y, t) for x, y, t in self.dummies if now_sec - t <= self.dummy_ttl_sec]
        return [(x, y) for x, y, _ in self.dummies]

    def on_info(self, msg):
        if self.k is None:
            self.get_logger().info(f'OAK-D 내부값 받음 ({msg.width}x{msg.height})')
        self.k = np.array(msg.k).reshape(3, 3)
        self.info_w = msg.width

    def on_rgb(self, rgb_msg):
        if self.rgb_compressed:
            rgb = cv2.imdecode(np.frombuffer(rgb_msg.data, np.uint8), cv2.IMREAD_COLOR)
        else:
            rgb = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
        if rgb is None:
            return
        self.latest_rgb = (rgb, self.now_sec())

    def on_depth(self, depth_msg):
        depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough').astype(np.float32)
        if depth_msg.encoding == '16UC1':  # 실제 로봇은 mm, 시뮬(32FC1)은 이미 m
            depth /= 1000.0
        self.latest_depth = (depth, depth_msg.header.frame_id, self.now_sec())

    # ---------- 전체 순서 ----------
    def run(self):
        """강사 3_1_a 순서: dock 확인 → (출발 신호) → undock → 초기 위치 → Nav2 대기 → 접근."""
        nav = self.navigator
        if not nav.getDockedStatus():
            self.get_logger().info('dock 에 있지 않아 먼저 dock 합니다 (강사 3_1_a 와 같음)')
            nav.dock()
        self.get_logger().info(f'[1/4] 웹캠 출발 신호({self.start_event_topic})와 RC카 위치를 기다립니다 (dock 중에는 OAK-D·라이다가 꺼져 있음)')
        while rclpy.ok() and not (self.started and self.webcam is not None):
            time.sleep(0.1)

        x, y = self.webcam[0]
        self.get_logger().info(f'[2/4] 출발 신호 수신 + 웹캠 RC카 위치 ({x:.2f}, {y:.2f}) → undock')
        nav.undock()
        self.get_logger().info(f'[3/4] 초기 위치 {self.initial_xy} {self.initial_direction.name}'
                               ' (방향은 dock 기준) 설정, Nav2 를 기다립니다')
        nav.setInitialPose(nav.getPoseStamped(self.initial_xy, self.initial_direction))
        nav.waitUntilNav2Active()
        if self.wait_enter_before_go:
            input('RViz 에서 로봇 위치가 맞는지 확인하고 Enter 를 누르면 출발합니다 (그만두기 Ctrl+C) ')

        self.get_logger().info('[4/4] RC카 따라가기 시작 (1차: 웹캠 위치, 2차: 놓치면 회전해서 OAK-D 로 찾기)')
        last_detect_sec = -math.inf
        while rclpy.ok():
            now_sec = self.now_sec()
            # 회전 탐색 중에는 RC카가 화면에 들어오자마자 잡도록 YOLO 주기를 줄인다
            detect_period = min(self.detect_period_sec, 0.15) if self.search_state == 'spinning' else self.detect_period_sec
            if now_sec - last_detect_sec >= detect_period:
                last_detect_sec = now_sec
                self.detect_oakd(now_sec)
            self.approach(now_sec)
            if self.show_window and self.latest_rgb is not None:
                view = self.latest_rgb[0].copy()
                overlay = self.last_overlay
                if overlay is not None and now_sec - overlay[2] <= self.detect_period_sec * 2.0:
                    box, label, _ = overlay
                    cv2.rectangle(view, box[:2], box[2:4], (0, 0, 255), 2)
                    if label:
                        cv2.putText(view, label, (box[0], box[1] - 5),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
                cv2.imshow(WINDOW, view)
                cv2.waitKey(1)
            time.sleep(0.03)

    # ---------- OAK-D 로 RC카 찾기 ----------
    def detect_oakd(self, now_sec):
        """최근 RGB-D 에서 RC카를 찾아 map 좌표를 self.oakd 에 넣는다."""
        rgb_entry = self.latest_rgb
        if rgb_entry is None or self.k is None or now_sec - rgb_entry[1] > self.lost_timeout_sec:
            return
        rgb, received_sec = rgb_entry
        box = best_box(self.model.track(rgb, persist=True, tracker='bytetrack.yaml', verbose=False)[0], self.target_class, self.confidence_min)
        if box is None:
            self.last_overlay = None
            return
        self.last_oakd_px = ((box[0] + box[2]) / 2.0, rgb.shape[1], received_sec)
        depth_entry = self.latest_depth
        if depth_entry is None or now_sec - depth_entry[2] > self.lost_timeout_sec:
            self.last_overlay = (box, 'no depth', now_sec)
            return
        depth_m, frame_id, _ = depth_entry
        # depth 영상 크기가 RGB 와 다르면 박스를 depth 크기에 맞춘다
        scale_u, scale_v = depth_m.shape[1] / rgb.shape[1], depth_m.shape[0] / rgb.shape[0]
        depth_box = (box[0] * scale_u, box[1] * scale_v, box[2] * scale_u, box[3] * scale_v)
        z = box_depth_m(depth_m, depth_box, self.roi_fraction, self.depth_min_m, self.depth_max_m)
        if z is None:
            self.last_overlay = (box, 'no depth', now_sec)
            return
        z = self.depth_scale * z + self.depth_offset_m  # 12-23 줄자 측정으로 구한 보정식
        # [12-24 추가] 2 m 보다 멀면 이번 OAK-D 위치를 저장하지 않고 끝낸다.
        # 이유: 위 보정식은 0.75~2.0 m 에서만 측정했다. 12-24 주행에서 웹캠 기준 3.7 m 를 1.6 m 로 계산하는 등
        #       먼 거리가 크게 틀려서 Nav2 목표가 계속 바뀌었다.
        if z > self.oakd_max_range_m:
            self.last_overlay = (box, f'{box[4]:.2f} z={z:.2f}m (>max)', now_sec)
            return

        point = PointStamped()
        point.header.frame_id = frame_id
        point.header.stamp = Time().to_msg()  # 강사 코드처럼 가장 최근 TF 사용
        point.point.x, point.point.y, point.point.z = pixel_to_camera(
            (box[0] + box[2]) / 2, (box[1] + box[3]) / 2, z, self.k)
        try:
            map_point = self.tf_buffer.transform(point, self.map_frame).point
        except TransformException as error:
            self.get_logger().warn(f'카메라 → {self.map_frame} TF 실패: {error}', throttle_duration_sec=2.0)
            self.last_overlay = (box, f'{box[4]:.2f} z={z:.2f}m (no TF)', now_sec)
            return
        self.oakd = ((map_point.x, map_point.y), received_sec)
        self.last_overlay = (box, f'{box[4]:.2f} z={z:.2f}m map=({map_point.x:.2f}, {map_point.y:.2f})', now_sec)

    # ---------- 접근 ----------
    def car_xy(self, now_sec):
        """OAK-D 가 본 위치를 먼저, 없으면 웹캠 위치. lost_timeout_sec 보다 오래된 것은 안 쓴다."""
        # [12-24 수정] RC카를 이끄는 순서: 웹캠으로 출발 → OAK-D 가 확인하면 OAK-D 가 주도한다.
        # - 출발할 때: RC카가 멀어 OAK-D 위치가 없다 (detect_oakd 가 2 m 밖은 저장하지 않음) → 웹캠 위치로 간다
        # - 가는 중 OAK-D 가 2 m 안에서 RC카를 확인: 웹캠에도 보이더라도 OAK-D 위치를 쓴다
        #   이유: 가까이 가면 로봇이 웹캠을 가려서 웹캠이 RC카를 못 본다 (12-24 주행에서 확인)
        # - OAK-D 가 lost_timeout_sec 넘게 놓침: 웹캠에 보이면 웹캠 위치로 다시 간다
        # - 둘 다 없으면: None → approach() 가 2차 찾기(마지막으로 본 곳 → 한 바퀴)를 시작한다
        for seen in (self.oakd, self.webcam):
            if seen is not None and now_sec - seen[1] <= self.lost_timeout_sec:
                return seen[0]
        return None

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException as error:
            self.get_logger().warn(f'로봇 위치 TF 없음: {error}', throttle_duration_sec=2.0)
            return None
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def robot_xy(self):
        pose = self.robot_pose()
        return None if pose is None else pose[:2]

    def approach(self, now_sec):
        """RC카 앞 목표를 보내거나 갱신하고, 가까우면 멈춘다."""
        if self.align_busy and self.navigator.isTaskComplete():
            self.align_busy = False
            self.align_done_sec = now_sec
        if self.last_goal is not None and not self.goal_finished and self.navigator.isTaskComplete():
            self.goal_finished = True
            self.get_logger().info(f'Nav2 목표 끝: {self.navigator.getResult()}')
            # [12-24 추가] 이동에 실패하면 지난 목표를 지워서 아래에서 같은 목표를 다시 보내게 한다.
            # 이유: 목표점이 goal_update_min_m 넘게 바뀌어야 새로 보내므로, RC카가 가만히 있으면 실패한 채로 멈춰 있었다.
            if self.navigator.getResult() == TaskResult.FAILED:
                self.last_goal = None
        car = self.car_xy(now_sec)
        # spin 탐색 중에는 OAK-D 가 새로 잡거나(spin 시작 이후), 웹캠 좌표가 2m 밖일 때만 회전을 중단한다.
        # 이유: 가까운 거리에서 웹캠 좌표가 간헐적으로 들어와 spin 을 취소하고 반대쪽으로 틀어버리는 도리도리 방지.
        if self.search_state == 'spinning' and not self.navigator.isTaskComplete():
            oakd_found = self.last_oakd_px is not None and self.last_oakd_px[2] > self.spin_start_sec
            if not oakd_found:
                pose_now = self.robot_pose()
                far_webcam = (car is not None and pose_now is not None
                              and math.dist(pose_now[:2], car) > self.oakd_max_range_m)
                if not far_webcam:
                    return
        if car is None:
            # OAK-D 화면에 RC카가 잡혀 있으면(2 m 밖이거나 depth 순간 실패) 360° 탐색 회전을 중단하고 RC카를 중앙에 맞춘다
            if self.last_oakd_px is not None and now_sec - self.last_oakd_px[2] <= self.lost_timeout_sec:
                if self.search_state == 'spinning' and not self.navigator.isTaskComplete():
                    self.navigator.cancelTask()
                    self.last_send_sec = -math.inf
                self.search_state = None
                self.face_oakd_pixel(now_sec)
                self.get_logger().info('OAK-D 화면에 RC카가 보여 탐색 회전을 멈추고 주시합니다', throttle_duration_sec=2.0)
                return
            self.search()
            return
        if self.search_state is not None:
            if self.search_state == 'spinning' and not self.navigator.isTaskComplete():
                self.navigator.cancelTask()  # 회전을 멈춰야 Nav2 이동/회전 목표를 보낼 수 있다
            self.get_logger().info('RC카를 다시 찾았습니다 → 주시 및 따라갑니다')
            self.search_state, self.last_goal, self.last_send_sec = None, None, -math.inf
        pose = self.robot_pose()
        if pose is None:
            return
        robot, robot_yaw = pose[:2], pose[2]
        dummies = self.active_dummies(now_sec)
        holding, goal = approach_step(robot, car, self.holding, self.stop_distance_m, self.resume_margin_m,
                                      obstacles=dummies, obstacle_clearance_m=self.dummy_clearance_m)
        if holding and not self.holding:
            self.cancel_goal(f'RC카와 {self.stop_distance_m} m 안이라 멈춥니다')
        elif self.holding and not holding:
            if not self.navigator.isTaskComplete():
                self.navigator.cancelTask()
            self.get_logger().info('RC카가 멀어져 다시 따라갑니다')
        self.holding = holding
        # 멈춰 있거나(holding) 목표에 방금 도착해 정지한 상태(goal_finished)에서는
        # 인식한 RC카를 카메라 중앙에 두도록 제자리 회전(spin)으로 정밀 정렬한다.
        need_move = (goal is not None and goal_changed(goal, self.last_goal, self.goal_update_min_m)
                     and now_sec - self.last_send_sec >= self.goal_update_period_sec)
        if need_move:
            self.align_busy = False
            self.navigator.goToPose(self.navigator.getPoseStamped(goal[:2], math.degrees(goal[2])))
            self.last_goal, self.last_send_sec, self.goal_finished = goal, now_sec, False
        elif (holding or self.goal_finished) and self.navigator.isTaskComplete():
            if self.last_oakd_px is not None and now_sec - self.last_oakd_px[2] <= self.lost_timeout_sec:
                self.face_oakd_pixel(now_sec)
            elif now_sec - self.align_done_sec >= 0.8 and now_sec - self.last_send_sec >= 1.0:
                yaw = math.atan2(car[1] - robot[1], car[0] - robot[0])
                angle_err = math.remainder(yaw - robot_yaw, math.tau)
                if abs(angle_err) > 0.14:
                    self.navigator.spin(spin_dist=float(angle_err * 0.7), time_allowance=8)
                    self.align_busy = True
                    self.last_send_sec = now_sec

    def face_oakd_pixel(self, now_sec):
        """OAK-D 화면에서 인식한 RC카가 카메라 중앙에 오도록 제자리 회전(spin)으로 맞춘다."""
        if self.last_oakd_px is None or self.k is None or not self.navigator.isTaskComplete():
            return
        px_x, img_w, px_sec = self.last_oakd_px
        # 이전 회전이 완전히 끝나고 정지한 뒤(0.8초 이후) 새로 찍힌 프레임만 사용한다
        if px_sec <= self.align_done_sec + 0.8 or now_sec - self.last_send_sec < 1.2:
            return
        scale = (img_w / self.info_w) if self.info_w else 1.0
        fx = float(self.k[0][0]) * scale
        cx = float(self.k[0][2]) * scale if self.info_w else img_w / 2.0
        if fx <= 0.0:
            return
        # 이미지 왼쪽(px_x < cx)이면 반시계(+), 오른쪽이면 시계(-)
        angle_err = -math.atan2(px_x - cx, fx)
        if abs(angle_err) <= 0.20:  # 약 ±11.5°(화면 중앙 영역) 이내면 정렬 완료로 완전 정지
            return
        # 실측 로그상 Nav2 Spin 은 Wi-Fi odom 지연+관성으로 명령 각도의 약 2배를 회전하므로
        # 보정 게인을 0.35 로 낮추고 1회 최대 0.15 rad 로 제한해 오버슈트(도리도리)를 방지한다
        spin_dist = max(-0.15, min(0.15, float(angle_err * 0.35)))
        self.navigator.spin(spin_dist=spin_dist, time_allowance=5)
        self.align_busy = True
        self.last_send_sec = now_sec

    def search(self):
        """2차: 웹캠·OAK-D 모두에서 사라지면 마지막으로 본 곳 앞까지 가고, 제자리에서 한 바퀴 돌며 찾는다."""
        if self.search_state is None:
            self.get_logger().warn('RC카가 웹캠과 OAK-D 에서 사라졌습니다 → 찾기 시작')
            self.search_state, self.holding, self.last_goal = 'start', False, None
        pose = self.robot_pose()
        if pose is None:
            return
        robot = pose[:2]
        seen = [s for s in (self.oakd, self.webcam) if s is not None]
        if not seen:
            return
        last_xy = max(seen, key=lambda s: s[1])[0]  # 가장 최근에 본 곳
        far = math.dist(robot, last_xy) > self.stop_distance_m + self.resume_margin_m
        action, self.search_state = search_step(self.search_state, self.navigator.isTaskComplete(), far)
        if action == 'goto':
            self.get_logger().info(f'마지막으로 본 곳 ({last_xy[0]:.2f}, {last_xy[1]:.2f}) 앞으로 갑니다')
            goal = approach_pose(robot, last_xy, self.stop_distance_m,
                                 obstacles=self.active_dummies(self.now_sec()),
                                 obstacle_clearance_m=self.dummy_clearance_m)
            self.navigator.goToPose(self.navigator.getPoseStamped(goal[:2], math.degrees(goal[2])))
        elif action == 'spin':
            now_sec = self.now_sec()
            # 최근 OAK-D 픽셀 기록이 있으면 웹캠 타임스탬프와 무관하게 OAK-D 에서 빠진 방향을 1순위로 사용한다
            use_px = (self.last_oakd_px is not None
                      and now_sec - self.last_oakd_px[2] <= self.lost_timeout_sec + 1.5)
            px_x, img_w = self.last_oakd_px[:2] if use_px else (None, None)
            spin_rad = search_spin_rad(pose, last_xy, self.search_spin_rad, px_x, img_w)
            direction = '왼쪽' if spin_rad >= 0 else '오른쪽'
            self.get_logger().info(f'제자리에서 {direction}으로 {math.degrees(abs(spin_rad)):.0f}° 돌며 OAK-D 로 찾습니다')
            self.spin_start_sec = now_sec
            self.navigator.spin(spin_dist=spin_rad, time_allowance=int(self.search_time_sec))
        elif self.search_state == 'waiting':
            self.get_logger().warn('한 바퀴 돌아도 못 찾아 멈춥니다. 웹캠에서 RC카 위치를 기다립니다',
                                   throttle_duration_sec=10.0)

    def cancel_goal(self, reason):
        """진행 중인 Nav2 목표가 있으면 취소한다 (로봇 정지)."""
        self.get_logger().warn(reason)
        if self.last_goal is not None and not self.navigator.isTaskComplete():
            self.navigator.cancelTask()
        self.last_goal = None


def main(args=None):
    # Ctrl+C 때 ROS 가 먼저 꺼지면 finally 에서 Nav2 목표를 취소할 수 없어서, 신호 처리를 우리가 한다
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = RcFollower()
    # 구독 콜백(영상·TF)은 뒤 스레드에서 계속 처리하고, 순서 진행은 이 스레드에서 한다 (강사 3_3_c 도 executor + 스레드).
    # spin_once 는 한 번에 콜백 하나만 처리해서, 빠른 TF 를 다 못 받고 밀린다.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        node.run()
    except KeyboardInterrupt:
        # [12-24 추가] 따라가기를 Ctrl+C 로 끝내면 도크로 돌아가 도킹한다 (배터리 때문에).
        # 돌아가는 중에 Ctrl+C 를 한 번 더 누르면 아래 finally 에서 이동을 취소하고 끝난다.
        if node.last_send_sec > -math.inf:  # 목표를 보낸 적이 있을 때만 (출발 전이면 돌아갈 필요가 없다)
            nav = node.navigator
            nav.cancelTask()
            # 도크가 가까이 보여야 도킹에 성공하므로, undock 직후 자리(초기 위치)의 0.4 m 앞에서 도크를 바라보게 한다.
            # robot2 는 (0.4, 0.0) SOUTH. 12-24 에 이 자리에서 도킹 성공을 확인했다
            yaw = math.radians(node.initial_direction)
            nav.startToPose(nav.getPoseStamped([node.initial_xy[0] + 0.4 * math.cos(yaw),
                                                node.initial_xy[1] + 0.4 * math.sin(yaw)],
                                               node.initial_direction + 180))
            if nav.getResult() == TaskResult.SUCCEEDED:
                nav.dock()
    finally:
        node.get_logger().info('종료: Nav2 목표 취소')
        node.navigator.cancelTask()
        cv2.destroyAllWindows()
        executor.shutdown()
        node.navigator.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
