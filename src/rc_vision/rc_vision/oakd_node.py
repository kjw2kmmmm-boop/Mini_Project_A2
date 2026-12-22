"""Fail-closed ROS adapter template; RGB/depth/TF matching is not implemented."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from rc_interfaces.msg import TargetRelative

class OakdNode(Node):
    def __init__(self):
        super().__init__('oakd_template')
        self.declare_parameter('image_topic', '')
        topic = self.get_parameter('image_topic').value
        if not topic:
            raise ValueError('Set image_topic explicitly')
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.pub = self.create_publisher(TargetRelative, '/rc_car/fake/local_target', qos)
        self.sub = self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
        self.get_logger().warn('Template: publishes invalid observations only; no motion')

    def on_image(self, image):
        msg = TargetRelative()
        msg.header.stamp = image.header.stamp
        msg.header.frame_id = 'base_link'
        # TODO: detection + synchronized range + TF; never pretend depth exists.
        msg.detected = False
        msg.distance_valid = False
        msg.confidence = 0.0
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = OakdNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
