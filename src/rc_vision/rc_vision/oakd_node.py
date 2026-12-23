"""PC-side one-shot local perception adapter (fail-closed scaffold).

Production: synchronized RGB + aligned depth + CameraInfo, model and stamped
camera->base TF. Never issue motor commands or infer a valid result from RGB alone.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from rc_interfaces.srv import ObserveLocal

class OakdNode(Node):
    def __init__(self):
        super().__init__('oakd_template')
        # Configuration placeholders; the team's RGB-D adapter will consume these.
        self.declare_parameter('image_topic', '')
        self.declare_parameter('aligned_depth_topic', '')
        self.declare_parameter('camera_info_topic', '')
        self.declare_parameter('model_weights', '')
        self.declare_parameter('conf_threshold', -1.0)
        self.declare_parameter('imgsz', 0)
        self.declare_parameter('device', 'cpu')
        topic = self.get_parameter('image_topic').value
        if not topic:
            raise ValueError('Set image_topic explicitly')
        self.latest_rgb_stamp = None
        self.sub = self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
        self.service = self.create_service(
            ObserveLocal, '/rc_car/fake/vision/observe_local', self.observe)
        self.get_logger().warn('Template: RGB stamp only; all observations fail closed')

    def on_image(self, image):
        self.latest_rgb_stamp = image.header.stamp

    def observe(self, request, response):
        response.mission_id = request.mission_id
        response.phase = request.phase
        response.target.header.frame_id = 'base_link'
        if self.latest_rgb_stamp is not None:
            # Original image time; never manufacture fresh observation time.
            response.target.header.stamp = self.latest_rgb_stamp
        response.success = False
        response.target.detected = False
        response.target.distance_valid = False
        cutoff_ns = request.not_before.sec * 1_000_000_000 + request.not_before.nanosec
        if not request.mission_id or request.phase not in ('ACQUIRE', 'VERIFY') or cutoff_ns <= 0:
            response.error_code = 'INVALID_INPUT'
            response.message = 'Require mission_id, ACQUIRE/VERIFY and positive not_before stamp'
            return response
        sample = self.latest_rgb_stamp
        if sample is None or sample.sec * 1_000_000_000 + sample.nanosec < cutoff_ns:
            response.error_code = 'STALE_DATA'
            response.message = 'No RGB sample at or after the requested time'
            return response
        response.error_code = 'UNIMPLEMENTED'
        response.message = 'No calibrated synchronized RGB-D/TF inference; motion not allowed'
        return response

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
