"""ROS isolated follower decision preview: never sends an Action or velocity.

External synthetic pose/stop/action feedback drives genuine V3 policy.
Nav2 dispatch and physical stop/permit evidence must be integrated separately.
"""
import os
import json
from math import isfinite
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseStamped
from rc_interfaces.msg import TargetMap, MissionStatus
from rc_interfaces.srv import ComputeApproach
from uuid import uuid4
from .follow_policy import FollowPolicy, Observation

class FollowPreview(Node):
    def __init__(self):
        if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
            raise RuntimeError('Preview requires LOCALHOST')
        super().__init__('follow_preview')
        def p(name,value): return self.declare_parameter(name,value).value
        self.policy=FollowPolicy(p('stop_distance_m',1.),p('resume_margin_m',.3),
            p('lost_timeout_sec',2.),p('goal_update_min_m',.3),p('goal_update_period_sec',1.),p('confidence_min',.5))
        self.started=False; self.pose=None; self.feedback=None; self.mission_id=""
        self.candidate=self.create_client(ComputeApproach,'/rc_car/fake/preview_compute_approach')
        self.goal_pub=self.create_publisher(PoseStamped,'/rc_car/fake/follow_candidate',5)
        self.epoch=0
        self.pub=self.create_publisher(String,'/rc_car/fake/follow_intent',5)
        self.status=self.create_publisher(MissionStatus,'/rc_car/fake/status',5)
        self.create_subscription(TargetMap,'/rc_car/fake/global_goal',lambda m:self.observe('webcam',m),5)
        self.create_subscription(TargetMap,'/rc_car/fake/vision/oakd_target_map',lambda m:self.observe('oakd',m),5)
        self.create_subscription(PoseStamped,'/rc_car/fake/test/robot_pose',self.on_pose,5)
        self.create_subscription(String,'/rc_car/fake/test/nav_feedback',self.on_feedback,5)
        self.create_service(Trigger,'/rc_car/fake/start',self.start)
        self.create_service(Trigger,'/rc_car/fake/stop',self.stop)
        self.create_service(Trigger,'/rc_car/fake/reset',self.reset)
        self.create_timer(.1,self.tick)
    def now(self): return self.get_clock().now().nanoseconds/1e9
    def observe(self,source,msg):
        if msg.detected and msg.position_valid and msg.header.frame_id=='map' and isfinite(msg.position.z):
            self.policy.observe(source,Observation((msg.position.x,msg.position.y),
                msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,msg.confidence),self.now())
    def on_pose(self,msg):
        if msg.header.frame_id=='map':
            self.pose=((msg.pose.position.x,msg.pose.position.y),
                       msg.header.stamp.sec+msg.header.stamp.nanosec/1e9)
        else: self.pose=None
    def on_feedback(self,msg):
        try:
            d=json.loads(msg.data)
            keys=('global_done','task_idle','stopped','safety_ok','nav_failed')
            self.feedback=({k:d[k] for k in keys},self.now()) if all(type(d[k]) is bool for k in keys) else None
        except (ValueError,KeyError,TypeError): self.feedback=None
    def start(self,req,res):
        res.success=not self.started and self.policy.state!='STOPPED'
        if res.success: self.policy.reset(); self.started=True; self.mission_id=str(uuid4()); self.epoch+=1
        res.message='Preview only; fresh pose/feedback and target required'
        return res
    def stop(self,req,res):
        self.epoch+=1; self.started=False; self.policy.state='STOPPED'; res.success=True; res.message='Preview STOP'; return res
    def reset(self,req,res):
        res.success=not self.started
        if res.success: self.policy.reset(); self.pose=None; self.feedback=None
        res.message='Preview reset'; return res
    def tick(self):
        now=self.now()
        # Require fresh synthetic evidence, even for purely diagnostic requests.
        if self.started and self.pose and self.feedback:
            from .contracts import fresh
            xy,stamp=self.pose; d,received=self.feedback
            if fresh(stamp,now,2.) and fresh(received,now,2.):
                intent=self.policy.step(now,xy,started=True,**d)
            else:
                self.policy.state='STOPPED'; self.started=False; intent=None
        else:
            intent=None
            if self.started and self.policy.state not in ('WAIT_EXTERNAL','CHECKING'):
                self.policy.state='STOPPED'; self.started=False
        if self.policy.state=='STOPPED': self.started=False
        if intent and intent.kind in ('GLOBAL','FOLLOW','SEARCH_GOTO') and self.candidate.service_is_ready():
            req=ComputeApproach.Request(); req.mission_id=self.mission_id
            req.phase='GLOBAL' if intent.kind=='GLOBAL' else 'FOLLOW'
            req.target.header.frame_id='map'
            from rclpy.time import Time
            observation=getattr(self.policy,intent.source) if intent.source else self.policy.last_seen
            req.target.header.stamp=Time(nanoseconds=int(observation.stamp*1e9)).to_msg()
            req.target.detected=True; req.target.position_valid=True
            req.target.position.x,req.target.position.y=map(float,intent.target)
            req.robot_pose.header.frame_id='map'; req.robot_pose.header.stamp=Time(nanoseconds=int(self.pose[1]*1e9)).to_msg()
            req.robot_pose.pose.position.x,req.robot_pose.pose.position.y=map(float,self.pose[0])
            req.approach_offset_m=self.policy.stop_distance
            self.epoch+=1; epoch=self.epoch
            self.candidate.call_async(req).add_done_callback(lambda future:self.on_candidate(future,epoch))
        elif intent and intent.kind in ('STOP','CANCEL','SPIN'):
            self.epoch+=1
        out=String(); out.data=json.dumps(dict(kind=intent.kind if intent else 'STOP',
            target=intent.target if intent else None,source=intent.source if intent else '',
            state=self.policy.state, motion_allowed=False))
        self.pub.publish(out)
        status=MissionStatus(); status.header.stamp=self.get_clock().now().to_msg()
        status.mission_id=self.mission_id; status.state=self.policy.state; status.requested_mode='STOP'; status.control_mode='STOP'
        status.motion_allowed=False; status.message='PREVIEW ONLY; no Action / motor commands'
        self.status.publish(status)

    def on_candidate(self,future,epoch):
        if not self.started or epoch!=self.epoch: return
        try:
            result=future.result()
            if result.success: self.goal_pub.publish(result.approach_pose)
        except Exception as exc: self.get_logger().warn(f'Preview candidate failed: {exc}')

def main(args=None):
    rclpy.init(args=args); node=None
    try:
        node=FollowPreview(); rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
