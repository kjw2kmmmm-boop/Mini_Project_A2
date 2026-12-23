#!/usr/bin/env python3
"""Standalone webcam-only YOLO and planar Homography diagnostic.

Coordinate frame: webcam_floor is a calibrated local FLOOR plane (metres), not
Nav2 map, odom, base_link or local_costmap. New calibration: P1 is origin;
P2 defines +X and P4 +Y, with measured reference-point distances.
The supplied homography.npy is an existing local calibration; its origin and
camera geometry need on-site verification. Never use it as a SLAM transform.

PointStamped diagnostic topics: /rc_vision/rc_car_point, dummy_point,
target_point (frame_id=webcam_floor).
/rc_car/global_goal (TargetMap): Detection Alert only. With no SLAM alignment
position_valid is ALWAYS false; the position fields are invalid placeholders.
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
from rc_vision.coordinate_transform import normalize_homography, pixel_to_floor
from rc_vision.webcam_local_contract import (
    LOCAL_FRAME, classify, populate_detection_only, resolve_package_path,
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
        # An explicitly selected calibrated camera must not silently switch devices.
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

        # ROS 2 파라미터 선언 (컨피던스 기본값 0.8)
        self.declare_parameter("camera_id", -1)
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("model_weights", "weights/webcam/yolo8n_best.pt")
        self.declare_parameter("calibration_file", "config/homography.npy")
        self.declare_parameter("calibration_output", "~/.ros/rc_vision/homography.npy")
        self.declare_parameter("floor_width_m", 1.0)
        self.declare_parameter("floor_height_m", 1.0)
        self.declare_parameter("target_class_names", ["rc_car", "rccar", "rc", "car"])
        self.declare_parameter("dummy_class_names", ["dummy", "obstacle", "fake", "decoy"])
        self.declare_parameter("conf_threshold", 0.8)
        self.declare_parameter("imgsz", 640)
        self.declare_parameter("device", "cpu")
        self.declare_parameter("auto_load_calibration", True)
        self.declare_parameter("rc_topic", "/rc_vision/rc_car_point")
        self.declare_parameter("dummy_topic", "/rc_vision/dummy_point")
        self.declare_parameter("all_topic", "/rc_vision/target_point")
        self.declare_parameter("target_map_topic", "/rc_car/global_goal")

        preferred_cam = int(self.get_parameter("camera_id").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        model_weights = str(self.get_parameter("model_weights").value)
        calibration_file = str(self.get_parameter("calibration_file").value)
        calibration_output = str(self.get_parameter("calibration_output").value)
        self.target_names = list(self.get_parameter("target_class_names").value)
        self.dummy_names = list(self.get_parameter("dummy_class_names").value)
        width_m = float(self.get_parameter("floor_width_m").value)
        height_m = float(self.get_parameter("floor_height_m").value)
        if not all(isfinite(x) and x > 0 for x in (width_m, height_m)):
            raise RuntimeError("floor_width_m and floor_height_m must be positive measured distances")
        self.conf_threshold = float(self.get_parameter("conf_threshold").value)
        self.imgsz = int(self.get_parameter("imgsz").value)
        device_param = str(self.get_parameter("device").value)
        auto_load = bool(self.get_parameter("auto_load_calibration").value)
        if not (0 <= self.conf_threshold <= 1 and self.imgsz > 0 and self.width > 0 and self.height > 0):
            raise RuntimeError("Invalid confidence, image size or camera dimensions")

        rc_topic = str(self.get_parameter("rc_topic").value)
        dummy_topic = str(self.get_parameter("dummy_topic").value)
        all_topic = str(self.get_parameter("all_topic").value)
        target_map_topic = str(self.get_parameter("target_map_topic").value)

        # 1. 연산 장치 및 모델 로드
        self.device = select_compute_device(device_param, self.get_logger())
        root = vision_package_root()
        self.model_path = resolve_package_path(root, model_weights)
        self.calibration_path = resolve_package_path(root, calibration_file)
        # Save only to the explicit writable output; never overwrite the packaged asset.
        output_path = Path(calibration_output).expanduser()
        if not output_path.is_absolute():
            raise RuntimeError("calibration_output must be an explicit absolute/user-home path")
        self.save_path = str(output_path.resolve())
        if Path(root).resolve() in Path(self.save_path).parents or Path(self.save_path).suffix != ".npy":
            raise RuntimeError("calibration_output must be a .npy file outside the package directory")

        if not self.model_path or not os.path.isfile(self.model_path):
            self.get_logger().error(f"지정 모델 파일을 찾을 수 없습니다: {self.model_path}")
            raise RuntimeError("YOLO weight file not found")

        self.model = YOLO(self.model_path)
        self.get_logger().info(
            f"모델 로드 완료: {os.path.basename(self.model_path)} | "
            f"클래스 목록: {self.model.names} | conf >= {self.conf_threshold}"
        )

        # 2. 팀 규격 호환 QoS (RELIABLE + VOLATILE) 퍼블리셔 생성
        qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.rc_pub = self.create_publisher(PointStamped, rc_topic, qos)
        self.dummy_pub = self.create_publisher(PointStamped, dummy_topic, qos)
        self.all_pub = self.create_publisher(PointStamped, all_topic, qos)

        self.map_pub = self.create_publisher(TargetMap, target_map_topic, qos)
        self.get_logger().warn(
            f"LOCAL ONLY ({LOCAL_FRAME}): {target_map_topic} is Detection Alert only, position_valid=false"
        )

        self.get_logger().info(
            f"좌표 토픽 활성화 -> RC카: {rc_topic} | 더미: {dummy_topic} | 전체: {all_topic}"
        )

        # Newly calibrated local plane: P1 origin, P2 +X, P4 +Y.
        self.world_pts = np.array([
            [0.0, 0.0], [width_m, 0.0], [width_m, height_m], [0.0, height_m],
        ], dtype=np.float32)

        self.guide_msgs = [
            "Step 1/4: Click P1 [Origin (0,0)] - Inner stick intersection",
            f"Step 2/4: Click P2 [{width_m:g},0] - +X reference",
            f"Step 3/4: Click P3 [{width_m:g},{height_m:g}] - Opposite corner",
            f"Step 4/4: Click P4 [0,{height_m:g}] - +Y reference",
        ]

        self.clicked_pts = []
        self.H = None
        self.frame_size = None

        # Load only the selected local calibration. Existing H has no map alignment.
        if auto_load and os.path.isfile(self.calibration_path):
            self._load_homography(startup=True)

        # 4. 카메라 자동 연결
        self.cap, self.camera_id = open_camera_auto(
            preferred_cam, self.width, self.height, self.get_logger()
        )
        if self.cap is None:
            self.get_logger().error("카메라를 열 수 없습니다. USB 연결 또는 치즈 앱 종료 여부를 확인해 주세요.")
            raise RuntimeError("No working camera found")

        self.get_logger().warn("Local H must match selected camera, resolution and pose; verify physical reference points.")
        self.window_name = "LOCAL webcam_floor (m) - no SLAM map"
        cv2.namedWindow(self.window_name)
        cv2.setMouseCallback(self.window_name, self.mouse_callback)

        if self.H is None:
            self.get_logger().info(
                "기준점 4개를 순서대로 클릭하세요. ('l': 저장된 행렬 불러오기, 'r': 초기화, 'q': 종료)"
            )
        else:
            self.get_logger().info(
                "자동 로드 완료: YOLO 탐지 중 ('r': 다시 점 찍기, 'l': 재로드, 'q': 종료)"
            )

        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)

    def _load_homography(self, startup: bool = False) -> bool:
        self.H = None
        self.clicked_pts.clear()
        try:
            if self.frame_size is not None and self.frame_size != (self.width, self.height):
                raise ValueError("Frame size differs from requested calibration size; set actual width/height first")
            loaded_h = np.load(self.calibration_path, allow_pickle=False)
            self.H = normalize_homography(loaded_h)
            prefix = "자동 로드" if startup else "재로드"
            self.get_logger().warn(
                f"{prefix}: {self.calibration_path}; {LOCAL_FRAME} ONLY, 원점/카메라/해상도 실측 확인 필요"
            )
            return True
        except (OSError, ValueError, TypeError) as exc:
            self.get_logger().warn(f"로컬 호모그래피 로드 실패: {exc}")
            return False

    @staticmethod
    def pixel_to_meter(px: float, py: float, H) -> tuple[float, float]:
        return pixel_to_floor(px, py, H)

    def mouse_callback(self, event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN:
            return

        if self.H is None and len(self.clicked_pts) < 4:
            self.clicked_pts.append([x, y])
            idx = len(self.clicked_pts)
            w_pt = self.world_pts[idx - 1]
            self.get_logger().info(f"P{idx} 입력: 픽셀({x}, {y}) -> 기준({w_pt[0]:.1f}m, {w_pt[1]:.1f}m)")

            if len(self.clicked_pts) == 4:
                src_pts = np.array(self.clicked_pts, dtype=np.float32)
                try:
                    if not cv2.isContourConvex(src_pts.reshape(-1, 1, 2)):
                        raise ValueError("기준점을 순서대로 볼록한 사각형으로 선택하세요")
                    candidate, _ = cv2.findHomography(src_pts, self.world_pts)
                    self.H = normalize_homography(candidate)
                    os.makedirs(os.path.dirname(self.save_path), exist_ok=True)
                    np.save(self.save_path, np.asarray(self.H), allow_pickle=False)
                    self.calibration_path = self.save_path
                    self.get_logger().info(f"LOCAL P1 캘리브레이션 저장: {self.save_path}")
                except (ValueError, OSError, cv2.error) as exc:
                    self.H = None
                    self.clicked_pts.clear()
                    self.get_logger().error(f"로컬 캘리브레이션 실패: {exc}")

    def make_point_msg(self, stamp, wx: float, wy: float) -> PointStamped:
        msg = PointStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = LOCAL_FRAME
        msg.point.x = wx
        msg.point.y = wy
        msg.point.z = 0.0
        return msg

    def publish_target_map(self, stamp, confidence=None):
        """Detection Alert only: SLAM map is not available; never copy local x/y."""
        self.map_pub.publish(populate_detection_only(TargetMap(), stamp, confidence))

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret or frame is None or frame.size == 0:
            self.publish_target_map(self.get_clock().now().to_msg())
            return

        # Direct USB capture has no hardware stamp; this is host receipt time.
        now_msg = self.get_clock().now().to_msg()
        actual_size = (frame.shape[1], frame.shape[0])
        if self.frame_size is None:
            self.frame_size = actual_size
            if actual_size != (self.width, self.height):
                self.H = None
                self.clicked_pts.clear()
                self.get_logger().warn(f"Requested resolution differs from received {actual_size}; new calibration required")
        elif actual_size != self.frame_size:
            self.frame_size = actual_size
            self.H = None
            self.clicked_pts.clear()
            self.get_logger().warn("Camera resolution changed; new local calibration required")
        display = frame.copy()

        info_tag = f"{LOCAL_FRAME} | /dev/video{self.camera_id} | conf>={self.conf_threshold}"
        cv2.putText(display, info_tag, (self.width - 285, self.height - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(display, info_tag, (self.width - 285, self.height - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, (210, 210, 210), 1, cv2.LINE_AA)

        # [1단계] 캘리브레이션 전
        if self.H is None:
            self.publish_target_map(now_msg)
            for i, pt in enumerate(self.clicked_pts):
                color = (0, 255, 255) if i == 0 else (0, 0, 255)
                label = "P1(0,0)" if i == 0 else f"P{i + 1}"
                cv2.circle(display, tuple(pt), 6, color, -1)
                cv2.putText(display, label, (pt[0] + 8, pt[1] - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)

            guide = self.guide_msgs[min(len(self.clicked_pts), 3)]
            cv2.putText(display, guide, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(display, guide, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2, cv2.LINE_AA)

        # [2단계] 다중 객체(RC카 + 더미) 동시 검출 및 토픽 발행
        else:
            if len(self.clicked_pts) == 4:
                pts_poly = np.array(self.clicked_pts, dtype=np.int32).reshape((-1, 1, 2))
                cv2.polylines(display, [pts_poly], isClosed=True, color=(200, 150, 0), thickness=1)

            try:
                results = self.model.predict(
                    frame, conf=self.conf_threshold, imgsz=self.imgsz,
                    device=self.device, verbose=False,
                )
                boxes = results[0].boxes if results else None
            except Exception as exc:
                self.publish_target_map(now_msg)
                self.get_logger().error(f"YOLO inference failed: {exc}")
                return

            if boxes is not None and len(boxes) > 0:
                confs = boxes.conf.cpu().numpy()
                xyxys = boxes.xyxy.cpu().numpy()
                clss = boxes.cls.cpu().numpy().astype(int)

                best_confidence = None
                summary_list = []

                for idx in np.argsort(-confs):
                    conf = float(confs[idx])
                    x1, y1, x2, y2 = xyxys[idx]
                    cls_id = int(clss[idx])
                    names = self.model.names
                    cls_name = str(names.get(cls_id, cls_id) if isinstance(names, dict)
                                   else names[cls_id] if 0 <= cls_id < len(names) else cls_id)

                    if not isfinite(conf) or not self.conf_threshold <= conf <= 1:
                        continue
                    cls_kind = classify(cls_name, self.target_names, self.dummy_names)
                    # Detection confidence is independent of projection validity.
                    if cls_kind == "rc" and best_confidence is None:
                        best_confidence = conf
                    if not all(isfinite(float(v)) for v in (x1, y1, x2, y2)) or x2 <= x1 or y2 <= y1:
                        continue
                    cx = float((x1 + x2) / 2.0)
                    cy = float((y1 + y2) / 2.0)
                    # Preserve the team's bbox-center representative point for local tests.
                    if not (0 <= cx < actual_size[0] and 0 <= cy < actual_size[1]):
                        continue
                    if len(self.clicked_pts) == 4:
                        polygon = np.asarray(self.clicked_pts, dtype=np.float32)
                        if cv2.pointPolygonTest(polygon, (cx, cy), False) < 0:
                            continue
                    try:
                        wx, wy = self.pixel_to_meter(cx, cy, self.H)
                    except ValueError:
                        continue

                    box_color = {"rc": (0, 255, 0), "dummy": (0, 165, 255)}.get(cls_kind, (125, 125, 125))
                    pt_msg = self.make_point_msg(now_msg, wx, wy)
                    self.all_pub.publish(pt_msg)
                    if cls_kind == "dummy":
                        self.dummy_pub.publish(pt_msg)
                    elif cls_kind == "rc":
                        self.rc_pub.publish(pt_msg)

                    cv2.rectangle(display, (int(x1), int(y1)), (int(x2), int(y2)), box_color, 2)
                    cv2.circle(display, (int(cx), int(cy)), 6, (0, 0, 255), -1)

                    label = f"{cls_name}({conf:.2f}) LOCAL[{wx:.2f}m,{wy:.2f}m]"
                    ty = max(int(y1) - 10, 52)
                    cv2.putText(display, label, (int(x1), ty),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.putText(display, label, (int(x1), ty),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, box_color, 2, cv2.LINE_AA)

                    summary_list.append(f"{cls_name}:({wx:.2f},{wy:.2f})")

                self.publish_target_map(now_msg, best_confidence)

                status = f"DETECTED [{len(boxes)}] " + " | ".join(summary_list[:3])
                status_color = (0, 255, 0)
            else:
                self.publish_target_map(now_msg)
                status = f"YOLO Running (conf>={self.conf_threshold}) | No target ('r': Recalibrate, 'q': Quit)"
                status_color = (0, 220, 255)

            cv2.putText(display, status, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(display, status, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.58, status_color, 2, cv2.LINE_AA)

        cv2.imshow(self.window_name, display)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            self.publish_target_map(self.get_clock().now().to_msg())
            self.get_logger().info("노드를 종료합니다.")
            rclpy.shutdown()
        elif key == ord("r"):
            self.clicked_pts.clear()
            self.H = None
            self.publish_target_map(self.get_clock().now().to_msg())
            self.get_logger().info("LOCAL 캘리브레이션 초기화: 기준점 4개를 다시 클릭해 주세요.")
        elif key == ord("l"):
            self.publish_target_map(self.get_clock().now().to_msg())
            self._load_homography(startup=False)

    def destroy_node(self):
        if hasattr(self, "cap") and self.cap is not None and self.cap.isOpened():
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
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()