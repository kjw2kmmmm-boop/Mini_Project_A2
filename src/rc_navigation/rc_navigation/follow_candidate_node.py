"""Isolated geometric candidate service; intentionally not a real Costmap validator."""
import os
import math
import rclpy
from rclpy.node import Node
from rc_interfaces.srv import ComputeApproach
from .approach_goal import follow_candidate

class CandidatePreview(Node):
    def __init__(self):
        if os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE')!='LOCALHOST':
            raise RuntimeError('Preview requires LOCALHOST')
        super().__init__('follow_candidate_preview')
        self.service=self.create_service(ComputeApproach,'/rc_car/fake/preview_compute_approach',self.compute)
    def compute(self,req,res):
        try:
            if req.phase not in ('GLOBAL','FOLLOW') or not req.mission_id or not req.target.detected or not req.target.position_valid:
                raise ValueError('invalid synthetic target')
            if req.target.header.frame_id!='map' or req.robot_pose.header.frame_id!='map':
                raise ValueError('map frame required')
            x,y,yaw=follow_candidate((req.robot_pose.pose.position.x,req.robot_pose.pose.position.y),
                (req.target.position.x,req.target.position.y),req.approach_offset_m)
            res.approach_pose.header=req.robot_pose.header
            res.approach_pose.pose.position.x=x; res.approach_pose.pose.position.y=y
            res.approach_pose.pose.orientation.z=math.sin(yaw/2)
            res.approach_pose.pose.orientation.w=math.cos(yaw/2)
            # This response is *only* a preview; live ComputeApproach still rejects.
            res.success=True; res.message='FAKE candidate only, no Costmap validation'
        except ValueError as exc:
            res.success=False; res.error_code='INVALID_INPUT'; res.message=str(exc)
        return res

def main(args=None):
    rclpy.init(args=args); node=None
    try:
        node=CandidatePreview(); rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
