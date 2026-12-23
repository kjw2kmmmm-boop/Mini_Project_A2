"""Fail-closed ROS adapter template; no real detector or calibration yet."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from rc_interfaces.msg import TargetMap

class WebcamNode(Node):
    def __init__(self):
        super().__init__('webcam_template')
        # Parameter interface only: no model load, camera open, or inference in the template.
        self.declare_parameter('image_topic', '')
        self.declare_parameter('model_weights', 'weights/webcam/yolo8n_best.pt')
        self.declare_parameter('conf_threshold', 0.8)
        self.declare_parameter('imgsz', 640)
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('calibration_file', '')
        topic = self.get_parameter('image_topic').value
        if not topic:
            raise ValueError('Set image_topic explicitly; camera topic may not be assumed')
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.pub = self.create_publisher(TargetMap, '/rc_car/fake/global_goal', qos)
        self.sub = self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
        self.get_logger().warn('Template: publishes invalid observations only; no motion')

    def on_image(self, image):
        msg = TargetMap()
        msg.header.stamp = image.header.stamp
        msg.header.frame_id = 'map'
        # TODO: detector + calibrated pixel->map; valid ONLY on verified values.
        msg.detected = False
        msg.position_valid = False
        msg.confidence = 0.0
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WebcamNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
