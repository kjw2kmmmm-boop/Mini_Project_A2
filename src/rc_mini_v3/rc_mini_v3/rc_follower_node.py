"""RC Follower (미니프로젝트 v3): RC카를 찾아가고 따라가는 AMR 노드. 실행 위치: PC (실제 로봇·가상 모두).

1차: 웹캠(김건영님 rc_vision_node)의 /rc_vision/rc_car_point 에 RC카 위치가 오면 undock → Nav2로 RC카 앞까지 간다.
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
구독: webcam_topic (geometry_msgs/PointStamped, map), OAK-D rgb / depth / camera_info (이름공간 기준 상대 이름)
"""
import math
import os
import threading
import time

import cv2
from cv_bridge import CvBridge
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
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
                                depth_to_metres, pixel_to_camera, search_spin_rad, search_step)

from rc_mini_v3.auto_readiness import AutoReadiness, fresh, stamp_sec
from rc_mini_v3.first_approach import WebcamApproach
from std_srvs.srv import Trigger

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
        self.wait_enter_before_go = param('wait_enter_before_go', False)
        # Default false: preserve the original manual/sim terminal workflow.
        self.launch_managed = param('launch_managed', False)
        self.manual_real = param('manual_real', False)
        self.strict_real = self.launch_managed or self.manual_real
        self.normal_finish_requested = False
        self.finish_requested = threading.Event()
        self.following = False
        self.webcam_live = False
        self.camera_info_stamp = None
        # Header/scalar snapshots only; diagnostics never authorize motion.
        self.diag_target = None
        self.diag_rgb = None
        self.diag_depth = None
        self.diag_pair = None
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
        self.require_start_event = param('require_start_event', True)
        if self.strict_real and not self.require_start_event:
            raise ValueError('Real V3 requires /rc_event/started')
        self.start_event_topic = param('start_event_topic', '/rc_event/started')
        self.started = False
        self.dummies = []
        self.last_oakd_px = None
        self.info_w = None
        self.last_processed_frame = None
        self.align_busy = False
        self.align_done_sec = -math.inf
        self.spin_start_sec = -math.inf
        self.show_window = param('show_window', True)

        self.navigator = TurtleBot4Navigator()
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.k = None          # 카메라 내부값 3x3
        self.frame = None      # (rgb, depth_m, depth frame_id, 받은 시각 s)
        self.webcam = None     # ((x, y), 받은 시각 s)  웹캠이 본 RC카
        self.oakd = None       # ((x, y), 받은 시각 s)  OAK-D가 본 RC카
        self.view = None       # 화면에 띄울 영상
        self.holding = False   # RC카 가까이에서 멈춰 기다리는 중
        self.last_goal = None  # 마지막으로 보낸 목표 (x, y, yaw). None = 진행 중인 목표 없음
        self.goal_finished = False
        self.last_send_sec = -math.inf
        self.search_state = None  # 2차 탐색 단계 (helpers.search_step). None = 탐색 중 아님
        self.webcam_approach = WebcamApproach(self, param)
        self.approach_established = False

        if self.require_start_event:
            event_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, self.start_event_topic, self.on_start_event, event_qos)
        self.create_subscription(PointStamped, param('dummy_topic', '/rc_vision/dummy_point'), self.on_dummy, 20)
        self.create_subscription(PointStamped, param('webcam_topic', '/rc_vision/rc_car_point'), self.on_target, 10)
        self.create_subscription(CameraInfo, param('camera_info_topic', 'oakd/rgb/camera_info'),
                                 self.on_info, qos_profile_sensor_data)
        # 실제 로봇은 raw 가 Wi-Fi 로 밀려서(12-23) compressed, 가상(Gazebo 다리)은 compressed 가 없어서 raw
        self.rgb_compressed = param('rgb_compressed', True)
        rgb_sub = Subscriber(self, CompressedImage if self.rgb_compressed else Image,
                             param('rgb_topic', 'oakd/rgb/image_raw/compressed'),
                             qos_profile=qos_profile_sensor_data)
        depth_sub = Subscriber(self, Image, param('depth_topic', 'oakd/stereo/image_raw'),
                               qos_profile=qos_profile_sensor_data)
        if self.strict_real:
            rgb_sub.registerCallback(lambda msg: self.record_image_header("rgb", msg))
            depth_sub.registerCallback(lambda msg: self.record_image_header("depth", msg))
        self.sync = ApproximateTimeSynchronizer([rgb_sub, depth_sub], queue_size=10, slop=0.1)
        self.sync.registerCallback(self.on_rgbd)
        if self.strict_real:
            self.auto = AutoReadiness(self)
            self.finish_service = self.create_service(Trigger, '~/finish', self.request_finish)

    def request_finish(self, _request, response):
        # This requests existing return/dock behavior, not an emergency stop.
        response.success = self.following
        response.message = 'Normal return requested' if self.following else 'Not following'
        if self.following:
            self.finish_requested.set()
        return response

    def wait_ready(self, predicate, stage, timeout=120.0, diagnose=None):
        deadline = time.monotonic() + timeout
        next_report = -math.inf
        while rclpy.ok() and time.monotonic() < deadline:
            if predicate():
                self.get_logger().info('AUTO PASS: ' + stage)
                return True
            now = time.monotonic()
            if now >= next_report:
                self.get_logger().info(f'AUTO waiting: {stage}; {max(0., deadline-now):.0f}s remaining')
                if diagnose is not None:
                    diagnose()
                next_report = now + 5.0
            time.sleep(0.1)
        self.get_logger().error('AUTO timeout: ' + stage + '; no next stage')
        if diagnose is not None:
            diagnose()
        return False

    def record_image_header(self, kind, msg):
        # Use the existing message_filters subscriptions, not additional DDS readers.
        setattr(self, 'diag_' + kind, (stamp_sec(msg.header.stamp), time.monotonic()))

    def _param(self, name, default):
        """파라미터를 선언하고 값을 돌려준다."""
        return self.declare_parameter(name, default).value

    def now_sec(self):
        return self.get_clock().now().nanoseconds / 1e9

    # ---------- 구독 콜백 ----------
    # 출발 허가 래치: stop 문자열은 래치 해제이며 물리 비상정지 명령이 아니다.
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

    # 외부 웹캠 PC의 좌표를 그대로 map 기준으로 수신한다. 별도 로컬 캘리브레이션 없음.
    def on_target(self, msg):
        """Team PointStamped: only finite map points; real modes require fresh source stamp."""
        self.webcam_live = False
        self.diag_target = (msg, time.monotonic())
        stamp = stamp_sec(msg.header.stamp)
        x, y = float(msg.point.x), float(msg.point.y)
        if msg.header.frame_id != self.map_frame or not (math.isfinite(x) and math.isfinite(y)):
            return
        now = self.now_sec()
        if self.strict_real and not (stamp > 0.0 and fresh(now, stamp, self.lost_timeout_sec)):
            return
        self.webcam = ((x, y), stamp if self.strict_real else now)
        self.webcam_live = True

    def on_dummy(self, msg):
        if self.strict_real and not fresh(self.now_sec(), stamp_sec(msg.header.stamp), self.dummy_ttl_sec):
            return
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

    # CameraInfo.K는 3×3 내부 파라미터 행렬. 실제 모드에서는 유한한 양의 초점거리 필요.
    def on_info(self, msg):
        if self.k is None:
            self.get_logger().info(f'OAK-D 내부값 받음 ({msg.width}x{msg.height})')
        self.k = np.array(msg.k).reshape(3, 3)
        self.info_w = msg.width
        if self.strict_real:
            self.camera_info_stamp = stamp_sec(msg.header.stamp)
            if not np.all(np.isfinite(self.k)) or self.k[0, 0] <= 0 or self.k[1, 1] <= 0:
                self.k = None

    # 로봇의 DepthAI 드라이버가 발행한 RGB와 Depth의 원본 시각을
    # 검사하고, 복호화 및 거리 변환을 통과한 쌍만 추론 루프에 넘긴다.
    def on_rgbd(self, rgb_msg, depth_msg):
        if self.strict_real:
            rgb_stamp, depth_stamp = stamp_sec(rgb_msg.header.stamp), stamp_sec(depth_msg.header.stamp)
            self.diag_pair = (rgb_stamp, depth_stamp, time.monotonic(), "received")
            if not (fresh(self.now_sec(), rgb_stamp, 2.0) and fresh(self.now_sec(), depth_stamp, 2.0)):
                self.diag_pair = (rgb_stamp, depth_stamp, time.monotonic(), "stale/future stamp")
                return
        if self.rgb_compressed:
            rgb = cv2.imdecode(np.frombuffer(rgb_msg.data, np.uint8), cv2.IMREAD_COLOR)
        else:
            rgb = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
        if rgb is None:
            if self.strict_real:
                self.diag_pair = (rgb_stamp, depth_stamp, time.monotonic(), "RGB decode failed")
            return
        depth = depth_to_metres(
            self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough'),
            depth_msg.encoding)
        if self.strict_real and not np.any(np.isfinite(depth) & (depth > 0)):
            self.diag_pair = (rgb_stamp, depth_stamp, time.monotonic(), "no positive finite depth")
            return
        self.frame = (rgb, depth, depth_msg.header.frame_id,
                      min(rgb_stamp, depth_stamp) if self.strict_real else self.now_sec())
        if self.strict_real:
            self.diag_pair = (rgb_stamp, depth_stamp, time.monotonic(), "accepted")

    # ---------- 전체 순서 ----------
    def run(self):
        """강사 3_1_a 순서: dock 확인 → (출발 신호) → undock → 초기 위치 → Nav2 대기 → 접근."""
        # 원본 TurtleBot4Navigator API를 사용한다. V3의 이벤트/undock/AMCL 순서를 유지한다.
        nav = self.navigator
        strict = self.launch_managed or getattr(self, 'manual_real', False)
        self.get_logger().info('[1/4] Waiting for fresh RC point + /rc_event/started')
        if strict:
            if not self.wait_ready(lambda: self.auto.pre_undock() and (not self.require_start_event or self.started), 'dock + map/AMCL + fresh RC point + start event + undock server',
                                   120.0, lambda: self.auto.log_diagnostics('pre_undock')):
                return
        else:
            if not nav.getDockedStatus():
                self.get_logger().info('dock 에 있지 않아 먼저 dock 합니다 (강사 3_1_a 와 같음)')
                nav.dock()
            self.get_logger().info('[1/4] 웹캠에서 RC카 위치를 기다립니다 (dock 중에는 OAK-D·라이다가 꺼져 있음)')
            while rclpy.ok() and (self.webcam is None or self.now_sec() - self.webcam[1] > self.lost_timeout_sec or (self.require_start_event and not self.started)):
                time.sleep(0.1)
            if not rclpy.ok():
                return
        x, y = self.webcam[0]
        self.get_logger().info(f'[2/4] 웹캠 RC카 위치 ({x:.2f}, {y:.2f}) 받음 → undock')
        nav.undock()
        if strict:
            if (getattr(nav, 'undock_status', None) != GoalStatus.STATUS_SUCCEEDED
                    or not self.wait_ready(lambda: self.auto.docked(False), 'undock result + fresh dock status', 15.0,
                                                lambda: self.auto.log_diagnostics('undock'))):
                self.get_logger().error('Undock not confirmed; Nav2 not requested')
                return
        self.get_logger().info(f'[3/4] 초기 위치 {self.initial_xy} {self.initial_direction.name}'
                               ' (방향은 dock 기준) 설정, Nav2 를 기다립니다')
        expected = nav.getPoseStamped(self.initial_xy, self.initial_direction)
        if strict:
            self.auto.samples.pop("amcl", None)
        nav.setInitialPose(expected)
        if strict:
            if self.launch_managed:
                # launch가 이 정확한 stdout 행을 받으면 지연된 Nav2를 한 번 실행한다.
                print('ROKEY_V3_NAV2_READY', flush=True)
                ready = lambda: self.auto.ready(expected)
            else:
                # Independent terminal starts vendor Nav2 with autostart=true.
                # Readiness is checked without issuing a second lifecycle STARTUP.
                ready = lambda: self.auto.ready(expected, managed_startup=False)
            if not self.wait_ready(lambda: ready() and (not self.require_start_event or self.started),
                                   'Nav2 lifecycle + AMCL/TF + scan/odom/RGB-D + fresh target + velocity path',
                                   120.0, lambda: self.auto.log_diagnostics('ready', expected)):
                return
            self.following = True
        else:
            nav.waitUntilNav2Active()
            if self.wait_enter_before_go:
                input('RViz 에서 로봇 위치가 맞는지 확인하고 Enter 를 누르면 출발합니다 (그만두기 Ctrl+C) ')

        self.get_logger().info('[4/4] RC카 따라가기 시작 (1차: 웹캠 위치, 2차: 놓치면 회전해서 OAK-D 로 찾기)')
        last_detect_sec = -math.inf
        while rclpy.ok():
            if strict:
                if not self.auto.running_ok():
                    self.get_logger().error('AUTO readiness lost; cancelling without docking')
                    self.following = False
                    return
                if self.finish_requested.is_set():
                    self.following = False
                    self.normal_finish_requested = True
                    raise KeyboardInterrupt
            now_sec = self.now_sec()
            detect_period = min(self.detect_period_sec, 0.15) if self.search_state == 'spinning' else self.detect_period_sec
            if now_sec - last_detect_sec >= detect_period:
                last_detect_sec = now_sec
                self.detect_oakd(now_sec)
            self.approach(now_sec)
            if self.show_window and self.view is not None:
                cv2.imshow(WINDOW, self.view)
                cv2.waitKey(1)
            time.sleep(0.05)

    # ---------- OAK-D 로 RC카 찾기 ----------
    def detect_oakd(self, now_sec):
        """최근 RGB-D 한 쌍에서 RC카를 찾아 map 좌표를 self.oakd 에 넣는다."""
        if self.frame is None or self.k is None or now_sec - self.frame[3] > self.lost_timeout_sec:
            return
        frame = self.frame
        # 동일 프레임에서 YOLO/ByteTrack을 반복 실행하지 않는다.
        if frame is self.last_processed_frame:
            return
        self.last_processed_frame = frame
        rgb, depth_m, frame_id, received_sec = frame
        self.view = rgb.copy()
        box = best_box(self.model.track(rgb, persist=True, tracker='bytetrack.yaml', verbose=False)[0], self.target_class, self.confidence_min)
        if box is None:
            return
        self.last_oakd_px = ((box[0] + box[2]) / 2.0, rgb.shape[1], received_sec)
        cv2.rectangle(self.view, box[:2], box[2:4], (0, 0, 255), 2)
        # depth 영상 크기가 RGB 와 다르면 박스를 depth 크기에 맞춘다
        scale_u, scale_v = depth_m.shape[1] / rgb.shape[1], depth_m.shape[0] / rgb.shape[0]
        depth_box = (box[0] * scale_u, box[1] * scale_v, box[2] * scale_u, box[3] * scale_v)
        z = box_depth_m(depth_m, depth_box, self.roi_fraction, self.depth_min_m, self.depth_max_m)
        if z is None:
            cv2.putText(self.view, 'no depth', (box[0], box[1] - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            return
        z = self.depth_scale * z + self.depth_offset_m  # 12-23 줄자 측정으로 구한 보정식
        # [12-24 추가] 2 m 보다 멀면 이번 OAK-D 위치를 저장하지 않고 끝낸다.
        # 이유: 위 보정식은 0.75~2.0 m 에서만 측정했다. 12-24 주행에서 웹캠 기준 3.7 m 를 1.6 m 로 계산하는 등
        #       먼 거리가 크게 틀려서 Nav2 목표가 계속 바뀌었다.
        if z > self.oakd_max_range_m:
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
            return
        self.oakd = ((map_point.x, map_point.y), received_sec)
        cv2.putText(self.view, f'{box[4]:.2f} z={z:.2f}m map=({map_point.x:.2f}, {map_point.y:.2f})',
                    (box[0], box[1] - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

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
        """센서 우선순위, 거리 히스테리시스, 경로 승인 후 Nav2 목표를 갱신한다."""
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
        using_oakd = self.oakd is not None and now_sec - self.oakd[1] <= self.lost_timeout_sec
        if using_oakd or car is None:
            self.webcam_approach.reset()
        if using_oakd:
            self.approach_established = True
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
            # Do not bypass a never-validated initial approach via last-seen search.
            if not self.approach_established:
                if not self.navigator.isTaskComplete():
                    self.navigator.cancelTask()
                self.last_goal = None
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
            if not using_oakd:
                self.webcam_approach.reset()
                self.cancel_goal('Webcam approach: robot pose unavailable')
            return
        robot, robot_yaw = pose[:2], pose[2]
        dummies = self.active_dummies(now_sec)
        holding, goal = approach_step(robot, car, self.holding, self.stop_distance_m, self.resume_margin_m,
                                      obstacles=dummies, obstacle_clearance_m=self.dummy_clearance_m)
        if holding:
            self.webcam_approach.reset()
            self.approach_established = True
        elif not using_oakd:
            # Only webcam-driven approach changes. Keep a valid approved goal until
            # the target moves beyond the existing threshold or geometry changes.
            gate = self.webcam_approach
            if gate.retain(now_sec, self.last_goal, car, dummies, self.goal_update_min_m):
                goal = self.last_goal
            else:
                if self.last_goal is not None:
                    if not self.navigator.isTaskComplete():
                        self.navigator.cancelTask()
                    self.last_goal = None
                    gate.reset()
                if self.align_busy:
                    if not self.navigator.isTaskComplete():
                        self.navigator.cancelTask()
                    self.align_busy = False
                # Wait for any old search/navigation/align action to stop before
                # using the same planner server for an independent probe.
                if not self.navigator.isTaskComplete():
                    self.navigator.cancelTask()
                    return
                # Nav2 compute-path is asynchronous; no goal sent until it succeeds.
                if now_sec - self.last_send_sec < self.goal_update_period_sec:
                    return
                goal = gate.select(now_sec, robot, car, dummies)
                if goal is None:
                    self.get_logger().info(f'Webcam approach: {gate.reason}',
                                           throttle_duration_sec=2.0)
                    return
                self.get_logger().info(f'Webcam approach validated: ({goal[0]:.2f}, {goal[1]:.2f})')
        if not holding and goal is None:
            if not self.navigator.isTaskComplete():
                self.navigator.cancelTask()
            self.last_goal = None
            self.get_logger().warn('No dummy-clear approach pose; waiting', throttle_duration_sec=2.0)
            return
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
            if self.align_busy and not self.navigator.isTaskComplete():
                self.navigator.cancelTask()
            self.align_busy = False
            accepted = self.navigator.goToPose(self.navigator.getPoseStamped(goal[:2], math.degrees(goal[2])))
            if not using_oakd and accepted is False:
                self.webcam_approach.reset()
                self.last_goal, self.last_send_sec = None, now_sec
                self.get_logger().warn('Webcam approach: NavigateToPose rejected; retrying')
                return
            self.last_goal, self.last_send_sec, self.goal_finished = goal, now_sec, False
            self.approach_established = True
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
            if goal is None:
                self.search_state = 'start'
                self.get_logger().warn('No dummy-clear search pose; waiting', throttle_duration_sec=2.0)
                return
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

    # 속도를 직접 publish하지 않고 Navigator의 작업 취소 경로를 사용한다.
    def cancel_goal(self, reason):
        """진행 중인 Nav2 목표가 있으면 취소한다 (로봇 정지)."""
        self.get_logger().warn(reason)
        if not self.navigator.isTaskComplete():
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
        if node.last_send_sec > -math.inf and (not node.launch_managed or node.normal_finish_requested):  # 목표를 보낸 적이 있을 때만 (출발 전이면 돌아갈 필요가 없다)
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
        node.following = False
        node.get_logger().info('종료: Nav2 목표 취소')
        node.webcam_approach.reset()
        node.navigator.cancelTask()
        cv2.destroyAllWindows()
        executor.shutdown()
        node.navigator.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
