"""Fail-closed FollowTarget Action template; all Goals rejected."""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rc_interfaces.action import FollowTarget

class FollowerTemplate(Node):
    def __init__(self):
        super().__init__('follower_template')
        self.server = ActionServer(
            self, FollowTarget, '/rc_car/fake/follow_target',
            execute_callback=self.execute,
            goal_callback=self.goal,
            cancel_callback=self.cancel)
        self.get_logger().warn('Template: rejects all Goals; no velocity publisher')

    def goal(self, _request):
        # TODO: single execution slot and validated goal/permit/observations.
        return GoalResponse.REJECT

    def cancel(self, _handle):
        return CancelResponse.ACCEPT

    def execute(self, handle):
        # Defensive fallback if acceptance logic is changed incorrectly.
        result = FollowTarget.Result()
        if handle.is_cancel_requested:
            handle.canceled()
            result.error_code = 'CANCELLED'
        else:
            handle.abort()
            result.error_code = 'UNIMPLEMENTED'
        result.success = False
        result.final_distance_valid = False
        result.message = 'No actual controller; motion not allowed'
        return result

    def destroy_node(self):
        self.server.destroy()
        return super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FollowerTemplate()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
