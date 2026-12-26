"""Read-only OAK-D adapter. RGB/depth must be registered, TF at capture stamp."""
import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage, CameraInfo
from geometry_msgs.msg import PointStamped
from rc_interfaces.msg import TargetMap

class OakdTracking(Node):
    def __init__(self):
        super().__init__('oakd_tracking')
        import message_filters
        import tf2_ros
        import tf2_geometry_msgs  # register PointStamped transform
        from cv_bridge import CvBridge
        from ultralytics import YOLO
        from .oakd_measurement import best_box, box_depth_m, pixel_to_camera
        import numpy as np
        import cv2
        self.np, self.cv2, self.bridge = np, cv2, CvBridge()
        self.best_box, self.box_depth, self.project = best_box, box_depth_m, pixel_to_camera
        def p(n,v): return self.declare_parameter(n,v).value
        model = p('model_path','')
        rgb = p('rgb_topic','')
        depth = p('depth_topic','')
        info = p('camera_info_topic','')
        self.compressed = p('rgb_compressed', True)
        self.approved = p('alignment_approved', False)
        self.scale, self.offset = p('depth_scale',.832), p('depth_offset_m',.097)
        self.max_range = p('oakd_max_range_m',2.)
        self.threshold = p('confidence_min',.5)
        self.target_class = p('target_class','rc_car')
        self.period = p('detect_period_sec',.5)
        if not all((model,rgb,depth,info)) or self.period <= 0:
            raise ValueError('Explicit model, RGB, aligned depth and CameraInfo required')
        self.model = YOLO(model)
        self.buffer = tf2_ros.Buffer(); self.listener = tf2_ros.TransformListener(self.buffer,self)
        self.info = None
        self.last = -math.inf
        self.pub = self.create_publisher(TargetMap,'/rc_car/vision/oakd_target_map',5)
        self.info_sub = self.create_subscription(CameraInfo,info,self.on_info,qos_profile_sensor_data)
        self.rgb_sub = message_filters.Subscriber(self,CompressedImage if self.compressed else Image,rgb,qos_profile=qos_profile_sensor_data)
        self.depth_sub = message_filters.Subscriber(self,Image,depth,qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([self.rgb_sub,self.depth_sub],8,.05)
        self.sync.registerCallback(self.on_pair)
    def on_info(self,msg):
        self.info = msg
    def on_pair(self,rgb,depth):
        now = self.get_clock().now().nanoseconds/1e9
        if now-self.last < self.period:
            return
        self.last = now
        msg = TargetMap(); msg.header.frame_id='map'; msg.header.stamp=rgb.header.stamp
        try:
            stamp=Time.from_msg(rgb.header.stamp)
            if not 0 < stamp.nanoseconds/1e9 <= now or now-stamp.nanoseconds/1e9 > 2.:
                return
            im=self.cv2.imdecode(self.np.frombuffer(rgb.data,self.np.uint8),self.cv2.IMREAD_COLOR) if self.compressed else self.bridge.imgmsg_to_cv2(rgb,'bgr8')
            if im is None: return
            box=self.best_box(self.model(im,verbose=False)[0],self.target_class,self.threshold)
            if box is None: return
            msg.detected=True; msg.confidence=float(box[4])
            if not self.approved or self.info is None: return
            info_time=Time.from_msg(self.info.header.stamp).nanoseconds/1e9
            if not 0 < info_time <= now or abs(stamp.nanoseconds/1e9-info_time) > 0.5: return
            d=self.bridge.imgmsg_to_cv2(depth,'passthrough').astype(self.np.float32)
            if depth.encoding=='16UC1': d/=1000.
            elif depth.encoding!='32FC1': return
            # Require registered pixels/optical frame rather than resizing unaligned depth.
            if d.shape != im.shape[:2] or rgb.header.frame_id != depth.header.frame_id or self.info.header.frame_id != rgb.header.frame_id or (self.info.width,self.info.height)!=(im.shape[1],im.shape[0]): return
            z=self.box_depth(d,box,.3,.2,5.)
            if z is None: return
            z=self.scale*z+self.offset
            if not 0.2 <= z <= self.max_range: return
            k=self.np.array(self.info.k).reshape(3,3)
            if not self.np.isfinite(k).all() or min(k[0,0],k[1,1])<=0: return
            xyz=self.project((box[0]+box[2])/2,(box[1]+box[3])/2,z,k)
            p=PointStamped(); p.header=rgb.header
            p.point.x,p.point.y,p.point.z=map(float,xyz)
            result=self.buffer.transform(p,'map',timeout=Duration(seconds=0.)).point
            if all(math.isfinite(v) for v in (result.x,result.y,result.z)):
                msg.position.x=float(result.x); msg.position.y=float(result.y); msg.position.z=0.
                msg.position_valid=True
        except Exception as exc:
            self.get_logger().warn(f'OAK-D observation invalid: {exc}',throttle_duration_sec=5.)
        finally:
            self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args); node=None
    try:
        node=OakdTracking(); rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
