"""Launch-only observation/readiness gate. No velocity publication or safety certification."""
import math
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from irobot_create_msgs.msg import DockStatus
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import (QoSProfile, DurabilityPolicy, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from tf2_ros import TransformException


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def fresh(now, stamp, max_age, future_slack=0.2):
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
    col = math.floor((math.cos(a)*dx + math.sin(a)*dy)/info.resolution)
    row = math.floor((-math.sin(a)*dx + math.cos(a)*dy)/info.resolution)
    index = row*info.width + col
    return (0 <= col < info.width and 0 <= row < info.height
            and 0 <= index < len(grid.data) and grid.data[index] == 0)


class AutoReadiness:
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

    def lifecycle(self, names):
        now = time.monotonic()
        for name in names:
            client = self.clients[name]
            future = self.pending.get(name)
            if future is not None and future.done():
                try:
                    self.states[name] = (future.result().current_state.id, now)
                except Exception:
                    self.states.pop(name, None)
                self.pending.pop(name, None)
            if name not in self.pending and client.service_is_ready():
                previous = self.states.get(name)
                if previous is None or now - previous[1] >= 0.5:
                    self.pending[name] = client.call_async(GetState.Request())
        return all(name in self.states and self.states[name][0] == State.PRIMARY_STATE_ACTIVE
                   and now - self.states[name][1] <= 2.0 for name in names)

    def target(self):
        target = self.node.webcam
        return (self.node.webcam_live and target is not None and fresh(self.node.now_sec(), target[1], self.node.lost_timeout_sec)
                and free_cell(self.grid, target[0]))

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

    def velocity_path(self):
        ns = self.node.get_namespace()
        publishers = self.node.get_publishers_info_by_topic(ns + '/cmd_vel')
        subs = self.node.get_subscriptions_info_by_topic(ns + '/cmd_vel')
        names = {(p.node_namespace, p.node_name) for p in publishers}
        allowed = {(ns, n) for n in ('collision_monitor', 'teleop_twist_joy_node', 'docking_server')}
        return ((ns, 'collision_monitor') in names and names <= allowed
                and any(s.node_namespace == ns and s.node_name == 'create3_repub' for s in subs)
                and not self.node.get_publishers_info_by_topic(ns + '/cmd_vel_unstamped'))

    def ready(self, expected):
        active = self.lifecycle(self.LOCAL + self.NAV)
        # AMCL need not publish while stationary; request a real scan update, not a fabricated pose.
        now = time.monotonic()
        if (self.observation('amcl', 2.0) is None and self.nomotion.service_is_ready()
                and now - self.last_nomotion >= 1.0
                and (self.nomotion_future is None or self.nomotion_future.done())):
            self.nomotion_future = self.nomotion.call_async(Empty.Request())
            self.last_nomotion = now
        return (active and self.docked(False) and self.sensor_ok() and self.pose_ok(expected)
                and self.target() and self.velocity_path()
                and self.node.navigator.nav_to_pose_client.server_is_ready()
                and self.node.navigator.spin_client.server_is_ready())

    def running_ok(self):
        return (self.lifecycle(self.LOCAL + self.NAV) and self.sensor_ok()
                and self.transform() is not None and self.velocity_path())
