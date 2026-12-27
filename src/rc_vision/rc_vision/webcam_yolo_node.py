#!/usr/bin/env python3
"""Webcam YOLO + SLAM Map Planar Homography Node.

Four-point pixel-to-map calibration; approved map observations only.
No velocity publisher or Nav2 client.
"""
import glob
import os
import time
from pathlib import Path
from math import isfinite
import cv2
import numpy as np
import rclpy
import torch
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PointStamped
from ultralytics import YOLO

from ament_index_python.packages import get_package_share_directory
from rc_interfaces.msg import TargetMap
from rc_vision.coordinate_transform import pixel_to_map
from rc_vision.team_detection import ranked_indices, claim_kind
from rc_vision.webcam_map_contract import (
    MAP_FRAME, calibration_approved, classify, inside_polygon, populate_target_map,
    quadrilateral, read_calibration, resolve_package_path, save_calibration,
)


def vision_package_root():
    """Use this source checkout if directly executed; otherwise package share."""
    source_root = Path(__file__).resolve().parent.parent
    if (source_root / "package.xml").is_file():
        return source_root
    return Path(get_package_share_directory("rc_vision"))


def select_compute_device(requested: str, logger):
    """기본 '0'(GPU)을 먼저 확인하고, CUDA 미지원 환경이면 'cpu'로 자동 전환합니다."""
    req = str(requested).strip().lower()
    if req == "cpu":
        logger.info("연산 장치 설정: CPU")
        return "cpu"

    if torch.cuda.is_available():
        gpu_idx = int(req) if req.isdigit() else 0
        if gpu_idx < torch.cuda.device_count():
            gpu_name = torch.cuda.get_device_name(gpu_idx)
            logger.info(f"연산 장치 자동 선택: GPU {gpu_idx} ({gpu_name})")
            return gpu_idx

    logger.info("CUDA GPU를 사용할 수 없어 'cpu'로 자동 전환합니다.")
    return "cpu"


def open_camera_auto(preferred_id: int, width: int, height: int, logger):
    """Use the explicit ID; only auto-probe if requested (-1)."""
    default_order = [4, 3, 2, 1, 0]
    if preferred_id >= 0:
        search_order = [preferred_id]
    else:
        extra = sorted(
            [int(p.replace("/dev/video", "")) for p in glob.glob("/dev/video*")
             if p.replace("/dev/video", "").isdigit() and int(p.replace("/dev/video", "")) > 4],
            reverse=True,
        )
        search_order = extra + default_order

    logger.info(f"카메라 탐색 순서: {search_order}")

    for idx in search_order:
        cap = cv2.VideoCapture(idx)
        if not cap.isOpened():
            cap.release()
            continue

        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)

        for _ in range(8):
            ret, frame = cap.read()
            if ret and frame is not None and frame.size > 0:
                name_path = f"/sys/class/video4linux/video{idx}/name"
                cam_name = open(name_path).read().strip() if os.path.isfile(name_path) else "Unknown"
                logger.info(f"카메라 연결 완료: /dev/video{idx} [{cam_name}]")
                return cap, idx
            time.sleep(0.04)

        cap.release()

    return None, -1


class WebcamYoloNode(Node):
    def __init__(self):
        super().__init__("rc_vision_node")
        defaults = {
            "camera_id": -1, "width": 640, "height": 480,
            "model_weights": "weights/webcam/yolo8n_best.pt",
            "calibration_file": "~/.ros/rc_vision/webcam_map_calibration.json",
            "calibration_output": "~/.ros/rc_vision/webcam_map_calibration.json",
            "map_id": "", "slam_world_pts": [0.0] * 8,
            "approved_calibration_sha256": "", "auto_load_calibration": True,
            "target_class_names": ["rc_car", "rccar", "rc", "car"],
            "dummy_class_names": ["dummy", "obstacle", "fake", "decoy"],
            "conf_threshold": 0.8, "imgsz": 640, "device": "cpu",
            "rc_topic": "/rc_vision/rc_car_point",
            "dummy_topic": "/rc_vision/dummy_point",
            "all_topic": "/rc_vision/target_point",
            "target_map_topic": "/rc_car/global_goal",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        params = {name: self.get_parameter(name).value for name in defaults}
        self.width, self.height = params["width"], params["height"]
        self.conf_threshold, self.imgsz = params["conf_threshold"], params["imgsz"]
        self.target_names, self.dummy_names = params["target_class_names"], params["dummy_class_names"]
        self.map_id = params["map_id"].strip()
        raw_points = params["slam_world_pts"]
        if not self.map_id or len(raw_points) != 8:
            raise ValueError("Set map_id and four ordered SLAM reference points in webcam_params.yaml")
        self.world_pts = quadrilateral(zip(raw_points[::2], raw_points[1::2]))
        if not (0 <= self.conf_threshold <= 1 and self.imgsz > 0
                and self.width > 0 and self.height > 0):
            raise ValueError("Invalid confidence, image size or camera dimensions")
        self.preferred_cam = params["camera_id"]
        if self.preferred_cam < -1:
            raise ValueError("camera_id must be -1 (diagnostic auto-probe) or a device index")
        self.approved_digest = params["approved_calibration_sha256"]
        self.auto_load = params["auto_load_calibration"]
        root = vision_package_root()
        self.model_path = resolve_package_path(root, params["model_weights"])
        self.calibration_path = resolve_package_path(root, params["calibration_file"])
        output_path = Path(params["calibration_output"]).expanduser()
        if not output_path.is_absolute() or output_path.suffix != ".json":
            raise ValueError("calibration_output must be an absolute/user-home JSON path")
        self.save_path = str(output_path.resolve())
        if Path(self.save_path).is_relative_to(root.resolve()):
            raise ValueError("Save calibration outside source/package share")
        self.device = select_compute_device(params["device"], self.get_logger())
        if not os.path.isfile(self.model_path):
            raise RuntimeError(f"YOLO weight file not found: {self.model_path}")
        self.model = YOLO(self.model_path)
        self.get_logger().info(f"Model: {self.model_path} | classes: {self.model.names}")

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.rc_pub = self.create_publisher(PointStamped, params["rc_topic"], qos)
        self.dummy_pub = self.create_publisher(PointStamped, params["dummy_topic"], qos)
        self.all_pub = self.create_publisher(PointStamped, params["all_topic"], qos)
        self.map_pub = self.create_publisher(TargetMap, params["target_map_topic"], qos)

        self.clicked_pts = []
        self.H = None
        self.polygon = None
        self.digest = ""
        self.frame_size = None
        self.capture_ok = False
        self.cap, self.camera_id = open_camera_auto(
            self.preferred_cam, self.width, self.height, self.get_logger())
        if self.cap is None:
            raise RuntimeError("No working camera found")
        self.window_name = "SLAM Map Homography (frame_id=map)"
        cv2.namedWindow(self.window_name)
        cv2.setMouseCallback(self.window_name, self.mouse_callback)
        self.get_logger().info("P1 -> P2 -> P3 -> P4; r: recalibrate, l: reload, q: quit")
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)

    def _clear_calibration(self):
        self.H, self.polygon, self.digest = None, None, ""
        self.clicked_pts.clear()

    def _identity(self):
        return dict(map_id=self.map_id, camera_id=self.camera_id,
                    image_size=self.frame_size, map_points=self.world_pts)

    def _approved(self):
        return (self.capture_ok and self.frame_size == (self.width, self.height)
                and self.H is not None and self.polygon is not None
                and calibration_approved(self.digest, self.approved_digest,
                                         self.preferred_cam >= 0))

    def _load_homography(self):
        self._clear_calibration()
        try:
            if not self.capture_ok or self.frame_size != (self.width, self.height):
                raise ValueError("Camera/resolution unavailable or mismatched")
            self.H, self.polygon, self.digest = read_calibration(self.calibration_path, **self._identity())
            self.get_logger().info(f"Map calibration loaded: SHA256={self.digest}; approved={self._approved()}")
        except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
            self._clear_calibration()
            self.get_logger().warn(f"Map calibration unavailable: {exc}")

    def mouse_callback(self, event, x, y, flags, param):
        if (event != cv2.EVENT_LBUTTONDOWN or self.H is not None
                or not self.capture_ok or self.frame_size != (self.width, self.height)
                or not (0 <= x < self.width and 0 <= y < self.height)):
            return
        self.clicked_pts.append([x, y])
        idx = len(self.clicked_pts)
        self.get_logger().info(f"P{idx}: ({x}, {y}) -> map {self.world_pts[idx-1]}")
        if idx == 4:
            try:
                src_pts = np.array(quadrilateral(self.clicked_pts), dtype=np.float32)
                candidate, _ = cv2.findHomography(src_pts, np.array(self.world_pts, dtype=np.float32))
                self.H, self.polygon, self.digest = save_calibration(
                    self.save_path, **self._identity(), pixel_points=self.clicked_pts,
                    homography=candidate)
                self.calibration_path = self.save_path
                self.get_logger().info(f"Saved {self.save_path}; SHA256={self.digest}. Verify independent points before approval.")
            except (ValueError, TypeError, OSError, cv2.error) as exc:
                self._clear_calibration()
                self.get_logger().error(f"Calibration failed: {exc}")

    def make_point_msg(self, stamp, wx, wy):
        msg = PointStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = MAP_FRAME
        msg.point.x, msg.point.y, msg.point.z = float(wx), float(wy), 0.0
        return msg

    def publish_target_map(self, stamp, confidence=None, pos=None):
        self.map_pub.publish(populate_target_map(
            TargetMap(), stamp, confidence=confidence, position=pos, approved=self._approved()))

    def publish_single_rc(self, stamp, count, positions):
        """Keep former TargetMap approval/ambiguity gate on the control point."""
        pos = positions[0] if count == 1 and len(positions) == 1 else None
        if pos is not None and self._approved():
            self.rc_pub.publish(self.make_point_msg(stamp, *pos))
        return pos

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret or frame is None or frame.size == 0:
            self.capture_ok = False
            self._clear_calibration()
            self.publish_target_map(self.get_clock().now().to_msg())
            return

        # USB capture has no hardware timestamp; preserve host receive time, not inference completion.
        stamp = self.get_clock().now().to_msg()
        actual_size = (frame.shape[1], frame.shape[0])
        first_frame = self.frame_size is None
        if self.frame_size != actual_size:
            self._clear_calibration()
        self.frame_size = actual_size
        self.capture_ok = True
        if first_frame and self.auto_load:
            self._load_homography()
        display = frame.copy()
        if self.polygon is not None:
            cv2.polylines(display, [np.array(self.polygon, dtype=np.int32)], True, (200, 150, 0), 1)
        for i, pt in enumerate(self.clicked_pts):
            cv2.circle(display, tuple(pt), 5, (0, 255, 255), -1)
            cv2.putText(display, f"P{i+1}", tuple(pt), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 255), 2)

        best_conf, rc_positions, rc_count = None, [], 0
        try:
            results = self.model.predict(frame, conf=self.conf_threshold, imgsz=self.imgsz,
                                         device=self.device, verbose=False)
            boxes = results[0].boxes if results else None
            if boxes is not None and len(boxes):
                confs = boxes.conf.cpu().numpy()
                xyxys = boxes.xyxy.cpu().numpy()
                classes = boxes.cls.cpu().numpy()
                picked = set()
                for idx in ranked_indices(confs):
                    conf = float(confs[idx])
                    if not isfinite(conf) or not self.conf_threshold <= conf <= 1:
                        continue
                    cls_id = int(classes[idx])
                    names = self.model.names
                    name = str(names.get(cls_id, cls_id) if isinstance(names, dict)
                               else names[cls_id] if 0 <= cls_id < len(names) else cls_id)
                    kind = classify(name, self.target_names, self.dummy_names)
                    if kind == "rc":
                        rc_count += 1
                        if best_conf is None:
                            best_conf = conf
                    x1, y1, x2, y2 = (float(v) for v in xyxys[idx])
                    if not all(map(isfinite, (x1, y1, x2, y2))) or not (
                            0 <= x1 < x2 <= actual_size[0] and 0 <= y1 < y2 <= actual_size[1]):
                        continue
                    # Preserve the team's bbox centre representative point; validate its
                    # floor-plane physical error before approving the calibration.
                    cx, cy = (x1+x2)/2, (y1+y2)/2
                    position = None
                    if self.H is not None and inside_polygon((cx, cy), self.polygon):
                        try:
                            position = pixel_to_map(cx, cy, self.H)
                        except ValueError:
                            pass
                    if position is not None and kind == "rc":
                        rc_positions.append(position)
                    if position is not None and self._approved() and claim_kind(kind, picked):
                        msg = self.make_point_msg(stamp, *position)
                        self.all_pub.publish(msg)
                        if kind == "dummy":
                            self.dummy_pub.publish(msg)

                    color = {"rc": (0, 255, 0), "dummy": (0, 165, 255)}.get(kind, (125, 125, 125))
                    cv2.rectangle(display, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
                    cv2.circle(display, (int(cx), int(cy)), 5, (0, 0, 255), -1)
                    label = f"{name} {conf:.2f}"
                    if position is not None:
                        label += f" MAP[{position[0]:.2f},{position[1]:.2f}]"
                    cv2.putText(display, label, (int(x1), max(int(y1)-10, 52)),
                                cv2.FONT_HERSHEY_SIMPLEX, .5, color, 2)
            # One RC Car is the project's agreed assumption. Ambiguous RC detections
            # remain detection alerts and must not become actionable goals.
            pos = self.publish_single_rc(stamp, rc_count, rc_positions)
            self.publish_target_map(stamp, best_conf, pos)
        except Exception as exc:
            self.publish_target_map(stamp)
            self.get_logger().error(f"Vision processing failed: {exc}")

        if actual_size != (self.width, self.height):
            status = "Resolution mismatch - configure actual size / recalibrate"
        elif self.H is None:
            idx = min(len(self.clicked_pts), 3)
            status = f"Click P{idx+1}: map {self.world_pts[idx]}"
        else:
            status = "MAP APPROVED" if self._approved() else "MAP CANDIDATE - position_valid=false"
        cv2.putText(display, status, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, .48, (0, 210, 255), 2)
        cv2.imshow(self.window_name, display)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            self.publish_target_map(self.get_clock().now().to_msg())
            rclpy.shutdown()
        elif key == ord("r"):
            self._clear_calibration()
            self.publish_target_map(self.get_clock().now().to_msg())
        elif key == ord("l"):
            self.publish_target_map(self.get_clock().now().to_msg())
            self._load_homography()

    def destroy_node(self):
        if hasattr(self, "cap") and self.cap is not None:
            self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WebcamYoloNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.publish_target_map(node.get_clock().now().to_msg())
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
