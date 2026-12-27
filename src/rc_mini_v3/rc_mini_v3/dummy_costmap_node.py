"""Convert /rc_vision/dummy_point (PointStamped) into PointCloud2 for Nav2 costmaps."""
import math
import struct

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField


def make_cloud_xyz32(stamp, frame_id, points):
    """Pack (x, y, z) tuples into a sensor_msgs/PointCloud2."""
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = len(points)
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * len(points)
    msg.is_dense = True
    # little-endian float32 × 3 = 12 bytes/point. Nav2가 해석하는 기존 wire layout 유지.
    msg.data = b"".join(struct.pack("<3f", x, y, z) for x, y, z in points)
    return msg


class DummyCostmapNode(Node):
    """웹캠의 더미 좌표를 Nav2 장애물 레이어 입력으로 변환한다."""

    # 8방향 단위원: 각 타이머/더미마다 삼각함수를 재평가할 필요가 없다.
    RING_DIRECTIONS = tuple((math.cos(k * math.pi / 4.0), math.sin(k * math.pi / 4.0))
                            for k in range(8))
    def __init__(self):
        super().__init__("dummy_costmap")
        self.dummy_topic = self.declare_parameter("dummy_topic", "/rc_vision/dummy_point").value
        self.output_topic = self.declare_parameter("output_topic", "/robot2/yolo_obstacles").value
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.radius_m = float(self.declare_parameter("radius_m", 0.15).value)
        self.ttl_sec = float(self.declare_parameter("ttl_sec", 1.5).value)
        self.height_m = float(self.declare_parameter("height_m", 0.15).value)
        publish_hz = float(self.declare_parameter("publish_hz", 2.0).value)

        self.obstacles = []  # [(x, y, seen_sec)]
        self.pub = self.create_publisher(PointCloud2, self.output_topic, 10)
        self.create_subscription(PointStamped, self.dummy_topic, self.on_dummy, 20)
        self.create_timer(1.0 / max(publish_hz, 0.5), self.on_timer)
        self.get_logger().info(f"{self.dummy_topic} -> {self.output_topic} (radius={self.radius_m}m)")

    def _now_sec(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_dummy(self, msg):
        if msg.header.frame_id != self.map_frame:
            return
        x, y = float(msg.point.x), float(msg.point.y)
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        now = self._now_sec()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if not math.isfinite(stamp) or stamp <= 0.0 or not -0.2 <= now - stamp <= self.ttl_sec:
            return
        # 15 cm 이내 같은 더미는 최신 좌표로 갱신
        for i, (ox, oy, _) in enumerate(self.obstacles):
            if math.hypot(x - ox, y - oy) < 0.15:
                self.obstacles[i] = (x, y, now)
                return
        self.obstacles.append((x, y, now))

    def on_timer(self):
        now = self._now_sec()
        self.obstacles = [(x, y, t) for x, y, t in self.obstacles if now - t <= self.ttl_sec]
        if not self.obstacles:
            return
        pts = []
        # 만료되지 않은 더미마다 중심점 + 반경 위 8점을 기존 순서대로 생성한다.
        for x, y, _ in self.obstacles:
            pts.append((x, y, self.height_m))
            for c, s in self.RING_DIRECTIONS:
                pts.append((x + self.radius_m * c,
                            y + self.radius_m * s,
                            self.height_m))
        self.pub.publish(make_cloud_xyz32(self.get_clock().now().to_msg(), self.map_frame, pts))


def main(args=None):
    rclpy.init(args=args)
    node = DummyCostmapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
