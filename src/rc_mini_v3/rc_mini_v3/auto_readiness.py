"""실물 자동/터미널 실행의 준비상태 검사. 직접 속도를 발행하거나 안전을 인증하지 않는다."""
import math
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from irobot_create_msgs.msg import DockStatus
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.qos import (QoSProfile, DurabilityPolicy, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty, Trigger
from tf2_ros import TransformException


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def fresh(now, stamp, max_age, future_slack=0.2):
    # 원본 ROS timestamp의 지연과 미래 시각 오차를 함께 제한한다.
    return math.isfinite(stamp) and -future_slack <= now - stamp <= max_age


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def angle_error(a, b):
    return abs(math.atan2(math.sin(a-b), math.cos(a-b)))


def free_cell(grid, xy):
    if not grid or not all(math.isfinite(v) for v in xy):
        return False
    info = grid.info
    if info.resolution <= 0:
        return False
    dx, dy = xy[0] - info.origin.position.x, xy[1] - info.origin.position.y
    a = yaw(info.origin.orientation)
    # 회전된 SLAM 지도 원점도 처리하며 동일한 sin/cos를 재사용한다.
    c, s = math.cos(a), math.sin(a)
    col = math.floor((c*dx + s*dy)/info.resolution)
    row = math.floor((-s*dx + c*dy)/info.resolution)
    index = row*info.width + col
    return (0 <= col < info.width and 0 <= row < info.height
            and 0 <= index < len(grid.data) and grid.data[index] == 0)


class AutoReadiness:
    READ_TIMEOUT = 1.0
    READ_INTERVAL = 0.5
    STATE_TTL = 2.0
    DISCOVERY_SETTLE = 2.0
    MANAGER = 'navigation_manager_active'
    LOCAL = ('map_server', 'amcl')
    NAV = ('controller_server', 'smoother_server', 'planner_server', 'route_server',
           'behavior_server', 'velocity_smoother', 'collision_monitor',
           'bt_navigator', 'waypoint_follower', 'docking_server')

    def __init__(self, node):
        self.node = node
        self.samples = {}
        self.grid = None
        self.nomotion = node.create_client(Empty, "request_nomotion_update")
        self.nomotion_future = None
        self.last_nomotion = -math.inf
        self.states = {}
        self.pending = {}
        self.last_request = {}
        self.read_timeouts = {}
        self.manager_status = node.create_client(Trigger, 'lifecycle_manager_navigation/is_active')
        self.manager_start = node.create_client(ManageLifecycleNodes, 'lifecycle_manager_navigation/manage_nodes')
        self.stable_since = None
        self.start_sent = None
        self.start_future = None
        self.start_reply = None
        self.manager_confirmed = False
        self.clients = {name: node.create_client(GetState, name + '/get_state')
                        for name in self.LOCAL + self.NAV}
        self.subs = [
            node.create_subscription(DockStatus, 'dock_status', self._callback('dock'), qos_profile_sensor_data),
            node.create_subscription(LaserScan, 'scan', self._callback('scan'), qos_profile_sensor_data),
            node.create_subscription(Odometry, 'odom', self._callback('odom'), qos_profile_sensor_data),
            node.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._callback('amcl'), qos_profile_sensor_data),
            node.create_subscription(OccupancyGrid, 'map', self._map,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE)),
        ]

    def _callback(self, key):
        def receive(msg):
            self.samples[key] = (msg, time.monotonic())
        return receive

    def _map(self, msg):
        if msg.header.frame_id == self.node.map_frame:
            self.grid = msg

    def observation(self, key, age=2.0):
        item = self.samples.get(key)
        if item is None:
            return None
        msg, received = item
        if time.monotonic() - received > age or not fresh(self.node.now_sec(), stamp_sec(msg.header.stamp), age):
            return None
        return msg

    def docked(self, expected):
        msg = self.observation('dock', 3.0)
        return msg is not None and msg.is_docked == expected

    @staticmethod
    def _discard(client, future):
        # rclpy may already have removed the request on completion.
        try:
            client.remove_pending_request(future)
        except KeyError:
            pass
        future.cancel()

    # 읽기 전용 서비스의 응답 지연을 제한하고, 오래된 상태를 무한 신뢰하지 않는다.
    def _poll_read(self, name, client, request, extract, now):
        entry = self.pending.get(name)
        if entry is not None:
            future, sent = entry
            if now - sent > self.READ_TIMEOUT:
                self.pending.pop(name)
                self._discard(client, future)
                self.read_timeouts[name] = self.read_timeouts.get(name, 0) + 1
            elif future.done():
                self.pending.pop(name)
                try:
                    # Use request time as a conservative bound on sample age.
                    self.states[name] = (extract(future.result()), sent)
                except Exception:
                    self.states.pop(name, None)
        if (name not in self.pending and client.service_is_ready()
                and now - self.last_request.get(name, -math.inf) >= self.READ_INTERVAL):
            self.last_request[name] = now
            try:
                self.pending[name] = (client.call_async(request()), now)
            except RuntimeError:
                # Discovery can change between service_is_ready and call_async.
                self.states.pop(name, None)

    def _has_state(self, name, value, now):
        item = self.states.get(name)
        return item is not None and item[0] == value and now - item[1] <= self.STATE_TTL

    def lifecycle(self, names):
        now = time.monotonic()
        for name in names:
            self._poll_read(name, self.clients[name], GetState.Request,
                            lambda response: response.current_state.id, now)
        return all(self._has_state(name, State.PRIMARY_STATE_ACTIVE, now) for name in names)

    def nav_startup_ready(self):
        """공식 lifecycle manager에 조회 확인 후 STARTUP을 한 번만 요청한다."""
        # BasicNavigator.lifecycleStartup()과 같은 공식 서비스를 사용하되
        # DDS 응답 유실 시 재발행/무기한 대기를 피하는 V3 정책은 보존한다.
        now = time.monotonic()
        all_active = all(self._has_state(n, State.PRIMARY_STATE_ACTIVE, now) for n in self.NAV)
        if self.start_sent is None or all_active:
            self._poll_read(self.MANAGER, self.manager_status, Trigger.Request,
                            lambda response: response.success, now)
        if self.start_sent is None:
            stable = (self.docked(False)
                      and all(self._has_state(n, State.PRIMARY_STATE_ACTIVE, now) for n in self.LOCAL)
                      and all(self._has_state(n, State.PRIMARY_STATE_UNCONFIGURED, now) for n in self.NAV)
                      and self._has_state(self.MANAGER, False, now)
                      and self.manager_start.service_is_ready())
            if not stable:
                self.stable_since = None
                return False
            if self.stable_since is None:
                self.stable_since = now
            if now - self.stable_since < self.DISCOVERY_SETTLE:
                return False
            request = ManageLifecycleNodes.Request()
            request.command = ManageLifecycleNodes.Request.STARTUP
            # Never replay a state-changing request: the manager might have acted
            # even if its response was lost. Only a full controlled restart can retry.
            self.start_sent = now
            try:
                self.start_future = self.manager_start.call_async(request)
                self.node.get_logger().info('AUTO NAV2: discovery settled; STARTUP requested once')
            except RuntimeError:
                self.start_reply = 'uncertain'
            return False
        if self.start_future is not None and self.start_future.done():
            try:
                self.start_reply = 'success' if self.start_future.result().success else 'failed'
            except Exception:
                self.start_reply = 'uncertain'
            self.start_future = None
        manager = self.states.get(self.MANAGER)
        self.manager_confirmed = (all_active and self.start_reply != 'failed'
                                  and self._has_state(self.MANAGER, True, now)
                                  and manager[1] >= self.start_sent)
        return self.manager_confirmed

    def target(self):
        target = self.node.webcam
        return (self.node.webcam_live and target is not None and fresh(self.node.now_sec(), target[1], self.node.lost_timeout_sec)
                and free_cell(self.grid, target[0]))

    # 도킹 중에는 센서 전원이 제한될 수 있어 출발 전/후 게이트를 분리한다.
    def pre_undock(self):
        return (self.docked(True) and self.lifecycle(self.LOCAL) and self.target()
                and free_cell(self.grid, self.node.initial_xy)
                and self.pre_velocity_path()
                and self.node.navigator.undock_action_client.server_is_ready())

    def sensor_ok(self):
        scan = self.observation('scan')
        odom = self.observation('odom')
        rgbd = self.node.frame
        if (scan is None or odom is None or rgbd is None
                or not fresh(self.node.now_sec(), rgbd[3], 2.0)
                or self.node.k is None or self.node.camera_info_stamp is None
                or not fresh(self.node.now_sec(), self.node.camera_info_stamp, 5.0)):
            return False
        return (any(math.isfinite(r) and scan.range_min <= r <= scan.range_max for r in scan.ranges)
                and all(math.isfinite(x) for x in (odom.pose.pose.position.x, odom.pose.pose.position.y)))

    def transform(self):
        try:
            t = self.node.tf_buffer.lookup_transform(self.node.map_frame, self.node.base_frame, Time())
        except TransformException:
            return None
        return t if fresh(self.node.now_sec(), stamp_sec(t.header.stamp), 2.0, 1.2) else None

    # 실제 초기 위치와 AMCL·TF 일치 여부, 공분산 및 지도 셀을 함께 확인한다.
    def pose_ok(self, expected):
        msg = self.observation('amcl', 5.0)
        t = self.transform()
        if (msg is None or t is None or msg.header.frame_id != self.node.map_frame
                or stamp_sec(msg.header.stamp) < stamp_sec(expected.header.stamp)):
            return False
        p, q, cov = msg.pose.pose.position, msg.pose.pose.orientation, msg.pose.covariance
        values = (p.x, p.y, q.x, q.y, q.z, q.w, t.transform.translation.x,
                  t.transform.translation.y, *[cov[i] for i in (0, 7, 35)])
        if not all(math.isfinite(v) for v in values) or not all(0 <= cov[i] <= 0.36 for i in (0, 7, 35)):
            return False
        initial = expected.pose
        return (math.hypot(p.x-initial.position.x, p.y-initial.position.y) <= 0.6
                and angle_error(yaw(q), yaw(initial.orientation)) <= math.radians(35)
                and math.hypot(t.transform.translation.x-p.x, t.transform.translation.y-p.y) <= 0.3
                and angle_error(yaw(t.transform.rotation), yaw(q)) <= math.radians(20)
                and free_cell(self.grid, (p.x, p.y)))

    def pre_velocity_path(self):
        ns = self.node.get_namespace()
        pubs = self.node.get_publishers_info_by_topic(ns + '/cmd_vel')
        return (all(p.node_namespace == ns and p.node_name == 'teleop_twist_joy_node' for p in pubs)
                and not self.node.get_publishers_info_by_topic(ns + '/cmd_vel_unstamped'))

    # Nav2 collision_monitor→Create3 bridge 경로와 허용된 발행자만 검사한다.
    def velocity_path(self):
        ns = self.node.get_namespace()
        publishers = self.node.get_publishers_info_by_topic(ns + '/cmd_vel')
        subs = self.node.get_subscriptions_info_by_topic(ns + '/cmd_vel')
        names = {(p.node_namespace, p.node_name) for p in publishers}
        allowed = {(ns, n) for n in ('collision_monitor', 'teleop_twist_joy_node', 'docking_server')}
        return ((ns, 'collision_monitor') in names and names <= allowed
                and any(s.node_namespace == ns and s.node_name == 'create3_repub' for s in subs)
                and not self.node.get_publishers_info_by_topic(ns + '/cmd_vel_unstamped'))

    def ready(self, expected, managed_startup=True):
        active = self.lifecycle(self.LOCAL + self.NAV)
        if managed_startup:
            manager_ready = self.nav_startup_ready()
        else:
            now = time.monotonic()
            self._poll_read(self.MANAGER, self.manager_status, Trigger.Request,
                            lambda response: response.success, now)
            manager_ready = self._has_state(self.MANAGER, True, now)
            self.manager_confirmed = manager_ready
        # AMCL need not publish while stationary; request a real scan update, not a fabricated pose.
        now = time.monotonic()
        if (self.nomotion_future is not None and not self.nomotion_future.done()
                and now - self.last_nomotion > 2.0):
            self._discard(self.nomotion, self.nomotion_future)
            self.nomotion_future = None
        if (self.observation('amcl', 2.0) is None and self.nomotion.service_is_ready()
                and now - self.last_nomotion >= 1.0
                and (self.nomotion_future is None or self.nomotion_future.done())):
            self.last_nomotion = now
            try:
                self.nomotion_future = self.nomotion.call_async(Empty.Request())
            except RuntimeError:
                self.nomotion_future = None
        return (active and manager_ready and self.docked(False) and self.sensor_ok() and self.pose_ok(expected)
                and self.target() and self.velocity_path()
                and self.node.navigator.nav_to_pose_client.server_is_ready()
                and self.node.navigator.spin_client.server_is_ready())

    # 주행 중에도 lifecycle·센서·TF·속도 경로를 다시 확인한다.
    def running_ok(self):
        return (self.lifecycle(self.LOCAL + self.NAV) and self.sensor_ok()
                and self.transform() is not None and self.velocity_path())

    def log_diagnostics(self, stage, expected=None):
        """Best-effort read-only report; the original gate remains the sole authority."""
        try:
            for label, passed, detail in self.diagnostic_rows(stage, expected):
                self.node.get_logger().info(
                    f'AUTO DIAG [{stage}] [{"PASS" if passed else "WAIT"}] {label}: {detail}')
        except Exception as exc:
            self.node.get_logger().warn(f'AUTO DIAG unavailable: {type(exc).__name__}: {exc}')

    def diagnostic_rows(self, stage, expected=None):
        """Snapshot of observation ages and the exact existing readiness predicates.

        No service calls or motion commands here. Snapshots may change between
        the gate and report because ROS callbacks run concurrently.
        """
        n = self.node
        now = n.now_sec()
        mono = time.monotonic()

        def age(stamp, limit, slack=0.2):
            if stamp is None:
                return False, 'no message'
            return fresh(now, stamp, limit, slack), f'age={now-stamp:+.3f}s (limit={limit}s, future={slack}s)'

        def sample(key, limit):
            item = self.samples.get(key)
            if item is None:
                return False, 'no message'
            msg, received = item
            ok, info = age(stamp_sec(msg.header.stamp), limit)
            return ok and mono-received <= limit, f'{info}, rx_age={mono-received:.3f}s'

        def lifecycle_row(names):
            pending = []
            for name in names:
                state = self.states.get(name)
                if state is None:
                    detail = ('awaiting get_state response' if name in self.pending
                              else 'not polled or service unavailable')
                elif state[0] != State.PRIMARY_STATE_ACTIVE:
                    detail = f'state={state[0]} (expected 3)'
                elif mono-state[1] > 2.0:
                    detail = f'state response stale ({mono-state[1]:.2f}s)'
                else:
                    continue
                entry = self.pending.get(name)
                if entry is not None:
                    detail += f', request_age={mono-entry[1]:.2f}s'
                detail += f', read_timeouts={getattr(self, "read_timeouts", {}).get(name, 0)}'
                pending.append(f'{name}={detail}')
            return ('Lifecycle', not pending, '; '.join(pending) or 'all requested nodes active [3]')

        def velocity_row(pre):
            ns = n.get_namespace()
            pubs = n.get_publishers_info_by_topic(ns + '/cmd_vel')
            subs = n.get_subscriptions_info_by_topic(ns + '/cmd_vel')
            unstamped = n.get_publishers_info_by_topic(ns + '/cmd_vel_unstamped')
            def names(endpoints):
                return ','.join(sorted(f'{e.node_namespace}/{e.node_name}' for e in endpoints)) or 'none'
            return ('Velocity path', self.pre_velocity_path() if pre else self.velocity_path(),
                    f'cmd_vel publishers={names(pubs)}; subscribers={names(subs)}; unstamped publishers={names(unstamped)}')

        dock = self.samples.get('dock')
        _, dock_detail = sample('dock', 3.0)
        is_docked = dock[0].is_docked if dock else None
        yield ('Dock status', self.docked(stage == 'pre_undock'),
               f'is_docked={is_docked}; {dock_detail}')
        if stage == 'undock':
            return

        yield lifecycle_row(self.LOCAL if stage == 'pre_undock' else self.LOCAL + self.NAV)
        if stage == 'ready':
            sent = getattr(self, 'start_sent', None)
            reply = getattr(self, 'start_reply', None)
            confirmed = getattr(self, 'manager_confirmed', False)
            if not getattr(n, 'launch_managed', True):
                detail = 'manual Nav2 autostart; read-only manager is_active check'
            elif sent is None:
                detail = 'waiting for fresh unconfigured states + manager service round trip + discovery settle'
            else:
                detail = f'STARTUP requested once, elapsed={mono-sent:.1f}s, reply={reply}, manager_confirmed={confirmed}'
            yield ('Nav2 managed startup', confirmed, detail)
        yield ('Map', self.grid is not None,
               'map frame received' if self.grid is not None else 'no map in expected frame')
        target = getattr(n, 'diag_target', None)
        if target is None:
            detail = 'no PointStamped received on /rc_vision/rc_car_point'
        else:
            msg, received = target
            _, stamp_detail = age(stamp_sec(msg.header.stamp), n.lost_timeout_sec)
            xy = (msg.point.x, msg.point.y)
            detail = (f'frame={msg.header.frame_id!r}, xy=({xy[0]:.3f},{xy[1]:.3f}), '
                      f'{stamp_detail}, rx_age={mono-received:.3f}s, free_cell={free_cell(self.grid, xy)}')
        yield ('Webcam PointStamped', self.target(), detail)
        yield ('ROI start event', getattr(n, 'started', False), 'String /rc_event/started (not an emergency stop)')
        if stage == 'pre_undock':
            yield ('Initial map cell', free_cell(self.grid, n.initial_xy), f'xy={n.initial_xy}')
            yield velocity_row(True)
            yield ('Undock action', n.navigator.undock_action_client.server_is_ready(), 'server discovery')
            return

        for key in ('scan', 'odom'):
            ok, detail = sample(key, 2.0)
            if ok:
                msg = self.samples[key][0]
                if key == 'scan':
                    ok = any(math.isfinite(r) and msg.range_min <= r <= msg.range_max for r in msg.ranges)
                    detail += f', valid_range={ok}'
                else:
                    ok = all(math.isfinite(x) for x in (msg.pose.pose.position.x, msg.pose.pose.position.y))
                    detail += f', finite_xy={ok}'
            yield (key.upper(), ok, detail)

        for kind in ('rgb', 'depth'):
            header = getattr(n, 'diag_' + kind, None)
            ok, detail = age(header[0] if header else None, 2.0)
            if header:
                detail += f', rx_age={mono-header[1]:.3f}s'
                ok = ok and mono-header[1] <= 2.0
            yield ('OAK-D ' + kind.upper() + ' header (diagnostic)', ok, detail)
        frame = n.frame
        ok, detail = age(frame[3] if frame is not None else None, 2.0)
        pair = getattr(n, 'diag_pair', None)
        if pair:
            detail += (f', latest sync delta={abs(pair[0]-pair[1]):.3f}s (slop=0.1s), '
                       f'pair_rx_age={mono-pair[2]:.3f}s, result={pair[3]}')
        else:
            detail += ', no synchronized callback (check RGB/depth stamps and QoS)'
        yield ('OAK-D RGB-D accepted frame', ok, detail)
        ok, detail = age(n.camera_info_stamp, 5.0)
        yield ('CameraInfo', ok and n.k is not None, f'{detail}, valid_K={n.k is not None}')

        tf = self.transform()
        if tf is None:
            try:
                raw = n.tf_buffer.lookup_transform(n.map_frame, n.base_frame, Time())
                _, detail = age(stamp_sec(raw.header.stamp), 2.0, 1.2)
            except TransformException as exc:
                detail = str(exc)
        else:
            _, detail = age(stamp_sec(tf.header.stamp), 2.0, 1.2)
        yield ('TF map->base_link', tf is not None, detail)
        if stage == 'ready':
            ok, detail = sample('amcl', 5.0)
            msg = self.samples.get('amcl')
            if msg is not None:
                msg = msg[0]
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                cov = msg.pose.covariance
                detail += (f', frame={msg.header.frame_id!r}, xy=({p.x:.3f},{p.y:.3f}), '
                           f'yaw={math.degrees(yaw(q)):.1f}deg, covariance={[cov[i] for i in (0, 7, 35)]} (max=0.36), '
                           f'after_initialpose={stamp_sec(msg.header.stamp) >= stamp_sec(expected.header.stamp)}, '
                           f'free_cell={free_cell(self.grid, (p.x,p.y))}, '
                           f'initial_delta={math.hypot(p.x-expected.pose.position.x,p.y-expected.pose.position.y):.3f}m (max=0.6), '
                           f'initial_yaw_delta={math.degrees(angle_error(yaw(q),yaw(expected.pose.orientation))):.1f}deg (max=35)')
                if tf is not None:
                    detail += (f', TF_delta={math.hypot(tf.transform.translation.x-p.x,tf.transform.translation.y-p.y):.3f}m (max=0.3), '
                               f'TF_yaw_delta={math.degrees(angle_error(yaw(tf.transform.rotation),yaw(q))):.1f}deg (max=20)')
            yield ('AMCL pose gate', self.pose_ok(expected), detail)
        yield velocity_row(False)
        if stage == 'ready':
            yield ('NavigateToPose action', n.navigator.nav_to_pose_client.server_is_ready(), 'server discovery')
            yield ('Spin action', n.navigator.spin_client.server_is_ready(), 'server discovery')
