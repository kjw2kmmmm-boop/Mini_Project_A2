#!/usr/bin/env python3
"""Local files, imports and calibration identity only. Never creates ROS nodes."""
import hashlib
import importlib.util
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def interpreter_for(entry):
    """Support conventional setuptools Python shebangs; reject unknown wrappers."""
    with entry.open("rb") as stream:
        line = stream.readline(4096).decode("utf-8").strip()
    if line.startswith("#!/usr/bin/env "):
        name = line.removeprefix("#!/usr/bin/env ")
        if re.fullmatch(r"python(?:3(?:\.\d+)?)?", name):
            resolved = shutil.which(name)
            if resolved:
                return resolved
    if re.fullmatch(r"#!\s*/[^\s]+/python(?:3(?:\.\d+)?)?", line):
        interpreter = line[2:].strip()
        if os.access(interpreter, os.X_OK):
            return interpreter
    raise ValueError(f"Unsupported or missing Python interpreter for {entry}; inspect shebang manually.")


def prefix(package, share=False):
    args = ["ros2", "pkg", "prefix"]
    if share:
        args.append("--share")
    return Path(subprocess.check_output(args + [package], text=True, timeout=15).strip())


def inside(path, directory):
    if not path.resolve().is_relative_to(directory.resolve()):
        raise ValueError(f"Outside current workspace install: {path}")


def check(mode="local"):
    # Avoid using a realpath comparison on Python executables: venv/python3 may
    # symlink the system binary but loads different Python modules.
    import cv2
    import numpy
    import torch
    import ultralytics
    import rclpy  # noqa: F401
    from cv_bridge import CvBridge
    from rc_interfaces.msg import TargetMap  # noqa: F401 (legacy diagnostic publisher)
    from geometry_msgs.msg import PointStamped  # noqa: F401
    from std_msgs.msg import String  # noqa: F401
    if mode != "webcam":
        from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Navigator  # noqa: F401
    CvBridge().cv2_to_imgmsg(numpy.zeros((2, 2, 3), dtype=numpy.uint8), encoding="bgr8")
    print(f"Python={sys.executable}; prefix={sys.prefix}; version={sys.version.split()[0]}")
    print(f"numpy={numpy.__version__}; OpenCV={cv2.__version__}; torch={torch.__version__}; "
          f"ultralytics={ultralytics.__version__}; CUDA_available={torch.cuda.is_available()}")
    print("PASS: selected Python ROS/IDL/CvBridge/YOLO imports (no inference or GUI test)")
    entries = []
    if mode != "external":
        entries.append(("rc_vision", "webcam_yolo_node", "webcam_yolo_node"))
    if mode != "webcam":
        entries.append(("rc_mini_v3", "rc_follower", "rc_follower_node"))
        entries.append(("rc_mini_v3", "dummy_costmap", "dummy_costmap_node"))
    for pkg, executable, module in entries:
        entry = prefix(pkg) / "lib" / pkg / executable
        inside(entry, ROOT / "install")
        interpreter = interpreter_for(entry)
        code = "import sys; print(sys.prefix)"
        actual_prefix = subprocess.check_output([interpreter, "-c", code], text=True, timeout=15).strip()
        if Path(actual_prefix).resolve() != Path(sys.prefix).resolve():
            raise ValueError(f"{executable} uses {interpreter} (prefix {actual_prefix}), "
                             f"not selected Python prefix {sys.prefix}; rebuild in agreed venv.")
        print(f"PASS: {executable} interpreter={interpreter}")
        spec = importlib.util.find_spec(f"{pkg}.{module}")
        if not spec or not spec.origin:
            raise ValueError(f"Cannot locate installed {pkg}.{module}")
        installed = Path(spec.origin)
        inside(installed, ROOT / "install")
        source = ROOT / "src" / pkg / pkg / f"{module}.py"
        if digest(installed) != digest(source):
            raise ValueError(f"Installed {module} differs from source; rebuild before running.")
        print(f"PASS: installed {module} matches source")
    if mode != "webcam":
        for module in ('auto_readiness', 'first_approach'):
            helper = importlib.util.find_spec(f'rc_mini_v3.{module}')
            if not helper or not helper.origin:
                raise ValueError(f'Missing installed {module}; rebuild rc_mini_v3')
            installed = Path(helper.origin)
            inside(installed, ROOT / 'install')
            if digest(installed) != digest(ROOT / 'src/rc_mini_v3/rc_mini_v3' / f'{module}.py'):
                raise ValueError(f'Installed {module} differs from source')
    models = []
    if mode != "webcam":
        models.append(ROOT / "models/best.pt")
    if mode != "external":
        models.append(ROOT / "src/rc_vision/weights/webcam/yolo8n_best.pt")
    for model in models:
        if model.stat().st_size == 0 or (model.stat().st_size < 1024 and model.read_bytes().startswith(b"version https://git-lfs")):
            raise ValueError(f"Empty model or Git LFS pointer: {model}")
        print(f"PASS: {model.name} SHA256={digest(model)}")
    graph = importlib.util.find_spec("rc_vision.webcam_graph")
    if not graph or not graph.origin:
        raise ValueError("Missing installed webcam_graph; rebuild rc_vision")
    inside(Path(graph.origin), ROOT / "install")
    if digest(Path(graph.origin)) != digest(ROOT / "src/rc_vision/rc_vision/webcam_graph.py"):
        raise ValueError("Installed webcam_graph differs from source")
    if mode != "external":
        installed_model = prefix("rc_vision", share=True) / "weights/webcam/yolo8n_best.pt"
        if digest(installed_model) != digest(ROOT / "src/rc_vision/weights/webcam/yolo8n_best.pt"):
            raise ValueError("Installed webcam model differs from source")
        installed_config = prefix("rc_vision", share=True) / "config/webcam_params.yaml"
        if digest(installed_config) != digest(ROOT / "src/rc_vision/config/webcam_params.yaml"):
            raise ValueError("Installed webcam parameters differ from source")
        for module in ("webcam_map_contract", "coordinate_transform", "team_detection"):
            spec = importlib.util.find_spec(f"rc_vision.{module}")
            if not spec or not spec.origin:
                raise ValueError(f"Missing installed {module}")
            inside(Path(spec.origin), ROOT / "install")
            if digest(Path(spec.origin)) != digest(ROOT / f"src/rc_vision/rc_vision/{module}.py"):
                raise ValueError(f"Installed {module} differs from source")
    source_maps = ROOT / "src/rc_navigation/maps"
    installed_maps = prefix("rc_navigation", share=True) / "maps"
    for name in ("robot2_map_v2.yaml", "robot2_map_v2.pgm", "robot2_map_v2.sha256"):
        if digest(source_maps / name) != digest(installed_maps / name):
            raise ValueError(f"Installed map asset differs from source: {name}")
    for line in (source_maps / "robot2_map_v2.sha256").read_text().splitlines():
        expected, name = line.split()
        if name not in {"robot2_map_v2.yaml", "robot2_map_v2.pgm"} or digest(source_maps / name) != expected:
            raise ValueError(f"Map checksum mismatch: {name}")
    print("PASS: installed/source default map bytes match")
    for filename in (["src/rc_vision/config/webcam_params.yaml"] if mode == "webcam" else
                     ["src/rc_mini_v3/config/rc_follower.yaml", "src/rc_vision/config/webcam_params.yaml"]):
        print(f"Config {filename} SHA256={digest(ROOT / filename)}")


def check_calibration():
    import yaml
    from rc_vision.webcam_map_contract import read_calibration
    camera = os.environ.get("CAMERA_ID", "")
    approved = os.environ.get("CALIBRATION_SHA256", "")
    filename = os.environ.get("CALIBRATION_FILE", "")
    if not re.fullmatch(r"[0-9]+", camera) or not re.fullmatch(r"[0-9a-fA-F]{64}", approved) or not filename:
        raise ValueError("Set CAMERA_ID, CALIBRATION_FILE and independently approved CALIBRATION_SHA256.")
    cfg = yaml.safe_load((ROOT / "src/rc_vision/config/webcam_params.yaml").read_text())["rc_vision_node"]["ros__parameters"]
    points = cfg["slam_world_pts"]
    _, _, actual = read_calibration(Path(filename), map_id=cfg["map_id"],
                                    camera_id=int(camera), image_size=(cfg["width"], cfg["height"]),
                                    map_points=list(zip(points[::2], points[1::2])))
    if actual != approved.lower():
        raise ValueError("Calibration SHA256 differs from independently approved digest")
    print(f"PASS: calibration file identity and approved SHA256 match; camera_id={camera}")
    print("Physical placement, measured accuracy and live image are NOT verified.")


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in ("local", "real", "external", "webcam"):
        print("Use integrated_runtime_check.py local|real|external|webcam", file=sys.stderr)
        return 2
    try:
        check(sys.argv[1])
        if sys.argv[1] in ("real", "webcam"):
            check_calibration()
    except Exception as exc:
        print(f"FAIL: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1
    print("PASS: file/import preflight only. No models loaded, ROS nodes or robot movement started.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
