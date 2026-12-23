#!/usr/bin/env python3
"""ROS 2 Integrated Webcam Calibration + Multi-Object YOLO Coordinate Publisher.

동작 순서:
  1. 시작 시 homography.npy(3x3)가 있으면 자동 로드 -> 바로 YOLO 탐지 및 토픽 발행
  2. 없으면 4점 클릭 캘리브레이션 모드 진입 (P1 막대 교차점 = (0, 0) 원점)
     - P1 (0.0, 0.0): 두 막대가 만나는 안쪽 교차점 (원점)
     - P2 (1.0, 0.0): 가로 막대 오른쪽 끝
     - P3 (1.0, 1.0): 뒤쪽 벽과 우측 벽 모서리
     - P4 (0.0, 1.0): 세로 막대 위쪽 끝
  3. conf_threshold 기본값 0.8로 RC카와 더미 동시 검출
  4. 바운딩 박스 중심점((x1+x2)/2, (y1+y2)/2)을 호모그래피로 바닥 좌표(m) 변환 후 발행:
     - /rc_vision/rc_car_point (geometry_msgs/PointStamped)
     - /rc_vision/dummy_point  (geometry_msgs/PointStamped)
     - /rc_vision/target_point (geometry_msgs/PointStamped)
     - /rc_car/global_goal     (rc_interfaces/TargetMap)
"""
import glob
import os
import time
import cv2
import numpy as np
import rclpy
import torch
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PointStamped
from ultralytics import YOLO

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:
    get_package_share_directory = None

try:
    from rc_interfaces.msg import TargetMap
    HAS_TARGET_MAP = True
except ImportError:
    TargetMap = None
    HAS_TARGET_MAP = False


def resolve_vision_paths(model_name: str) -> tuple[str, str]:
    """실행 방식에 관계없이 weights(.pt)와 config(homography.npy) 경로를 탐색합니다."""
    current_dir = os.path.dirname(os.path.abspath(__file__))
    candidates_base = [
        os.path.abspath(os.path.join(current_dir, "..")),
        os.path.expanduser("~/Mini_Project_A2/src/rc_vision"),
    ]
    if get_package_share_directory is not None:
        try:
            candidates_base.append(get_package_share_directory("rc_vision"))
        except Exception:
            pass

    ws_config = os.path.expanduser("~/Mini_Project_A2/src/rc_vision/config")
    if os.path.isdir(ws_config):
        homography_path = os.path.join(ws_config, "homography.npy")
    else:
        homography_path = os.path.join(candidates_base[0], "config", "homography.npy")

    model_path = ""
    for base in candidates_base:
        weights_dir = os.path.join(base, "weights")
        exact = os.path.join(weights_dir, model_name)
        if os.path.isfile(exact):
            model_path = exact
            break
        pt_list = sorted(glob.glob(os.path.join(weights_dir, "*.pt")))
        if pt_list:
            model_path = pt_list[0]
            break

    return model_path, homography_path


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
    """기본 [4, 3, 2, 1, 0] 순서로 실제 프레임이 나오는 카메라를 자동 연결합니다."""
    default_order = [4, 3, 2, 1, 0]
    if preferred_id >= 0:
        search_order = [preferred_id] + [i for i in default_order if i != preferred_id]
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
        self.declare_parameter("model_name", "yolo8n_best.pt")
        self.declare_parameter("conf_threshold", 0.8)
        self.declare_parameter("imgsz", 640)
        self.declare_parameter("device", "0")
        self.declare_parameter("auto_load_calibration", True)
        self.declare_parameter("rc_topic", "/rc_vision/rc_car_point")
        self.declare_parameter("dummy_topic", "/rc_vision/dummy_point")
        self.declare_parameter("all_topic", "/rc_vision/target_point")
        self.declare_parameter("target_map_topic", "/rc_car/global_goal")

        preferred_cam = int(self.get_parameter("camera_id").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        model_name = str(self.get_parameter("model_name").value)
        self.conf_threshold = float(self.get_parameter("conf_threshold").value)
        self.imgsz = int(self.get_parameter("imgsz").value)
        device_param = str(self.get_parameter("device").value)
        auto_load = bool(self.get_parameter("auto_load_calibration").value)

        rc_topic = str(self.get_parameter("rc_topic").value)
        dummy_topic = str(self.get_parameter("dummy_topic").value)
        all_topic = str(self.get_parameter("all_topic").value)
        target_map_topic = str(self.get_parameter("target_map_topic").value)

        # 1. 연산 장치 및 모델 로드
        self.device = select_compute_device(device_param, self.get_logger())
        self.model_path, self.save_path = resolve_vision_paths(model_name)
        os.makedirs(os.path.dirname(self.save_path), exist_ok=True)

        if not self.model_path or not os.path.isfile(self.model_path):
            self.get_logger().error("weights 폴더에서 YOLO .pt 가중치 파일을 찾을 수 없습니다.")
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

        self.map_pub = None
        if HAS_TARGET_MAP:
            self.map_pub = self.create_publisher(TargetMap, target_map_topic, qos)
            self.get_logger().info(f"TargetMap 퍼블리셔 활성화: {target_map_topic}")

        self.get_logger().info(
            f"좌표 토픽 활성화 -> RC카: {rc_topic} | 더미: {dummy_topic} | 전체: {all_topic}"
        )

        # 3. 1m x 1m 바닥 기준점 (P1 막대 교차점 = 원점)
        self.world_pts = np.array([
            [0.0, 0.0],  # P1: 두 막대가 만나는 안쪽 교차점 (원점)
            [1.0, 0.0],  # P2: 가로 막대 오른쪽 끝
            [1.0, 1.0],  # P3: 우측 상단 벽 구석
            [0.0, 1.0],  # P4: 세로 막대 위쪽 끝
        ], dtype=np.float32)

        self.guide_msgs = [
            "Step 1/4: Click P1 [Origin (0,0)] - Inner stick intersection",
            "Step 2/4: Click P2 [(1,0)] - Right end of horizontal stick",
            "Step 3/4: Click P3 [(1,1)] - Top-right wall corner",
            "Step 4/4: Click P4 [(0,1)] - Top end of vertical stick",
        ]

        self.clicked_pts = []
        self.H = None

        # 저장된 homography.npy 자동 로드
        if auto_load and os.path.isfile(self.save_path):
            self._load_homography(startup=True)

        # 4. 카메라 자동 연결
        self.cap, self.camera_id = open_camera_auto(
            preferred_cam, self.width, self.height, self.get_logger()
        )
        if self.cap is None:
            self.get_logger().error("카메라를 열 수 없습니다. USB 연결 또는 치즈 앱 종료 여부를 확인해 주세요.")
            raise RuntimeError("No working camera found")

        self.window_name = "Calibration -> Multi-Object YOLO Tracker"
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
        try:
            loaded_h = np.load(self.save_path)
            if isinstance(loaded_h, np.ndarray) and loaded_h.shape == (3, 3):
                self.H = loaded_h.astype(np.float64)
                prefix = "자동 로드 완료" if startup else "저장된 호모그래피 로드 완료"
                self.get_logger().info(f"{prefix} ({self.save_path}) -> YOLO 탐지 시작")
                return True
            self.get_logger().warn(f"homography.npy 형식이 (3,3)이 아닙니다: {self.save_path}")
        except Exception as exc:
            self.get_logger().warn(f"homography.npy 로드 실패 ({exc}): {self.save_path}")
        return False

    @staticmethod
    def pixel_to_meter(px: float, py: float, H: np.ndarray) -> tuple[float, float]:
        pt = np.array([[[px, py]]], dtype=np.float32)
        world_pt = cv2.perspectiveTransform(pt, H)[0][0]
        return float(world_pt[0]), float(world_pt[1])

    @staticmethod
    def is_dummy_class(cls_name: str, cls_id: int, total_classes: int) -> bool:
        """클래스명에 'dummy' 등이 포함되어 있는지 판별합니다."""
        lower = cls_name.lower()
        if any(k in lower for k in ("dummy", "obstacle", "fake", "decoy")):
            return True
        if any(k in lower for k in ("rc", "car", "target", "robot")):
            return False
        return total_classes > 1 and cls_id == 1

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
                self.H, _ = cv2.findHomography(src_pts, self.world_pts)
                np.save(self.save_path, self.H)
                self.get_logger().info(f"캘리브레이션 저장 완료 ({self.save_path}) -> 동시 검출 및 토픽 발행 시작!")

    def make_point_msg(self, stamp, wx: float, wy: float) -> PointStamped:
        msg = PointStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = "map"
        msg.point.x = wx
        msg.point.y = wy
        msg.point.z = 0.0
        return msg

    def publish_target_map(self, stamp, detected: bool, wx: float = 0.0, wy: float = 0.0, conf: float = 0.0):
        """팀 인터페이스 규격(TargetMap) 메시지 발행."""
        if self.map_pub is None:
            return

        map_msg = TargetMap()
        map_msg.header.stamp = stamp
        map_msg.header.frame_id = "map"
        map_msg.detected = bool(detected)
        map_msg.position_valid = bool(detected)
        map_msg.confidence = float(conf) if detected else 0.0

        if detected:
            if hasattr(map_msg, "x") and hasattr(map_msg, "y"):
                map_msg.x = wx
                map_msg.y = wy
            elif hasattr(map_msg, "map_x") and hasattr(map_msg, "map_y"):
                map_msg.map_x = wx
                map_msg.map_y = wy
            elif hasattr(map_msg, "point"):
                map_msg.point.x = wx
                map_msg.point.y = wy
            elif hasattr(map_msg, "position"):
                map_msg.position.x = wx
                map_msg.position.y = wy
            elif hasattr(map_msg, "pose"):
                if hasattr(map_msg.pose, "position"):
                    map_msg.pose.position.x = wx
                    map_msg.pose.position.y = wy
                elif hasattr(map_msg.pose, "x"):
                    map_msg.pose.x = wx
                    map_msg.pose.y = wy

        self.map_pub.publish(map_msg)

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret or frame is None:
            return

        now_msg = self.get_clock().now().to_msg()
        display = frame.copy()

        info_tag = f"/dev/video{self.camera_id} | dev:{self.device} | conf>={self.conf_threshold}"
        cv2.putText(display, info_tag, (self.width - 285, self.height - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(display, info_tag, (self.width - 285, self.height - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, (210, 210, 210), 1, cv2.LINE_AA)

        # [1단계] 캘리브레이션 전
        if self.H is None:
            for i, pt in enumerate(self.clicked_pts):
                color = (0, 255, 255) if i == 0 else (0, 0, 255)
                label = "P1(0,0)" if i == 0 else f"P{i + 1}"
                cv2.circle(display, tuple(pt), 6, color, -1)
                cv2.putText(display, label, (pt[0] + 8, pt[1] - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)

            guide = self.guide_msgs[len(self.clicked_pts)]
            cv2.putText(display, guide, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(display, guide, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2, cv2.LINE_AA)

        # [2단계] 다중 객체(RC카 + 더미) 동시 검출 및 토픽 발행
        else:
            if len(self.clicked_pts) == 4:
                pts_poly = np.array(self.clicked_pts, dtype=np.int32).reshape((-1, 1, 2))
                cv2.polylines(display, [pts_poly], isClosed=True, color=(200, 150, 0), thickness=1)

            results = self.model.predict(
                frame,
                conf=self.conf_threshold,
                imgsz=self.imgsz,
                device=self.device,
                verbose=False,
            )
            boxes = results[0].boxes
            total_classes = len(self.model.names)

            if boxes is not None and len(boxes) > 0:
                confs = boxes.conf.cpu().numpy()
                xyxys = boxes.xyxy.cpu().numpy()
                clss = boxes.cls.cpu().numpy().astype(int)

                best_target = None
                summary_list = []

                for idx in np.argsort(-confs):
                    conf = float(confs[idx])
                    x1, y1, x2, y2 = xyxys[idx]
                    cls_id = int(clss[idx])
                    cls_name = str(self.model.names.get(cls_id, cls_id))

                    cx = float((x1 + x2) / 2.0)
                    cy = float((y1 + y2) / 2.0)
                    wx, wy = self.pixel_to_meter(cx, cy, self.H)

                    is_dummy = self.is_dummy_class(cls_name, cls_id, total_classes)
                    box_color = (0, 165, 255) if is_dummy else (0, 255, 0)

                    pt_msg = self.make_point_msg(now_msg, wx, wy)
                    self.all_pub.publish(pt_msg)
                    if is_dummy:
                        self.dummy_pub.publish(pt_msg)
                    else:
                        self.rc_pub.publish(pt_msg)
                        if best_target is None:
                            best_target = (wx, wy, conf)

                    cv2.rectangle(display, (int(x1), int(y1)), (int(x2), int(y2)), box_color, 2)
                    cv2.circle(display, (int(cx), int(cy)), 6, (0, 0, 255), -1)

                    label = f"{cls_name}({conf:.2f}) [{wx:.2f}m, {wy:.2f}m]"
                    ty = max(int(y1) - 10, 52)
                    cv2.putText(display, label, (int(x1), ty),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.putText(display, label, (int(x1), ty),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, box_color, 2, cv2.LINE_AA)

                    summary_list.append(f"{cls_name}:({wx:.2f},{wy:.2f})")

                if best_target is not None:
                    self.publish_target_map(
                        now_msg, detected=True, wx=best_target[0], wy=best_target[1], conf=best_target[2]
                    )
                else:
                    self.publish_target_map(now_msg, detected=False)

                status = f"DETECTED [{len(boxes)}] " + " | ".join(summary_list[:3])
                status_color = (0, 255, 0)
            else:
                self.publish_target_map(now_msg, detected=False)
                status = f"YOLO Running (conf>={self.conf_threshold}) | No target ('r': Recalibrate, 'q': Quit)"
                status_color = (0, 220, 255)

            cv2.putText(display, status, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(display, status, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.58, status_color, 2, cv2.LINE_AA)

        cv2.imshow(self.window_name, display)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            self.get_logger().info("노드를 종료합니다.")
            rclpy.shutdown()
        elif key == ord("r"):
            self.clicked_pts.clear()
            self.H = None
            self.get_logger().info("캘리브레이션 초기화: 기준점 4개를 다시 클릭해 주세요.")
        elif key == ord("l"):
            if os.path.isfile(self.save_path):
                self._load_homography(startup=False)
            else:
                self.get_logger().warn(f"저장된 행렬 파일이 없습니다: {self.save_path}")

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
    except (KeyboardInterrupt, RuntimeError):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()