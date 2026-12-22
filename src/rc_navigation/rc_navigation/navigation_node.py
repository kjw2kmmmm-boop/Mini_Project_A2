"""ComputeApproach ROS service template. Never sends a Nav2 goal."""
import rclpy
from rclpy.node import Node
from rc_interfaces.srv import ComputeApproach

class NavigationTemplate(Node):
    def __init__(self):
        super().__init__('navigation_template')
        self.service = self.create_service(
            ComputeApproach, '/rc_car/fake/navigation/compute_approach', self.compute)
        self.get_logger().warn('Template: no Costmap validation; rejects all requests')

    def compute(self, _request, response):
        # TODO: validate target and robot_pose, convert candidate to safe
        # pose using actual map/TF/Costmap/footprint, then return success.
        response.success = False
        response.error_code = 'UNIMPLEMENTED'
        response.message = 'No validated approach goal; motion not allowed'
        return response

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = NavigationTemplate()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
