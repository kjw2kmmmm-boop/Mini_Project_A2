#!/usr/bin/env python3
"""Main-PC runtime files/imports only. No USB webcam, calibration or ROS node."""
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


def check_imports():
    # Avoid comparing realpath of venv Python; it may symlink the system interpreter.
    import cv2
    import numpy
    import torch
    import ultralytics
    import rclpy  # noqa: F401
    from cv_bridge import CvBridge
    from geometry_msgs.msg import PointStamped  # noqa: F401
    from std_msgs.msg import String  # noqa: F401
    CvBridge().cv2_to_imgmsg(numpy.zeros((2, 2, 3), dtype=numpy.uint8), encoding="bgr8")
    print(f"Python={sys.executable}; prefix={sys.prefix}; version={sys.version.split()[0]}")
    print(f"numpy={numpy.__version__}; OpenCV={cv2.__version__}; torch={torch.__version__}; "
          f"ultralytics={ultralytics.__version__}; CUDA_available={torch.cuda.is_available()}")


def check_module(pkg, module):
    spec = importlib.util.find_spec(f"{pkg}.{module}")
    if not spec or not spec.origin:
        raise ValueError(f"Missing installed {pkg}.{module}; rebuild {pkg}")
    installed = Path(spec.origin)
    inside(installed, ROOT / "install")
    source = ROOT / "src" / pkg / pkg / f"{module}.py"
    if digest(installed) != digest(source):
        raise ValueError(f"Installed {module} differs from source; rebuild before running.")
    print(f"PASS: installed {module} matches source")


def check_entry(pkg, executable, module):
    entry = prefix(pkg) / "lib" / pkg / executable
    inside(entry, ROOT / "install")
    interpreter = interpreter_for(entry)
    actual_prefix = subprocess.check_output(
        [interpreter, "-c", "import sys; print(sys.prefix)"], text=True, timeout=15).strip()
    if Path(actual_prefix).resolve() != Path(sys.prefix).resolve():
        raise ValueError(f"{executable} uses {interpreter} (prefix {actual_prefix}), "
                         f"not selected Python prefix {sys.prefix}; rebuild in agreed venv.")
    print(f"PASS: {executable} interpreter={interpreter}")
    check_module(pkg, module)


def check_model(model):
    if model.stat().st_size == 0 or (model.stat().st_size < 1024 and model.read_bytes().startswith(b"version https://git-lfs")):
        raise ValueError(f"Empty model or Git LFS pointer: {model}")
    print(f"PASS: {model.name} SHA256={digest(model)}")


def check_map():
    source_maps = ROOT / "src/rc_navigation/maps"
    installed_maps = prefix("rc_navigation", share=True) / "maps"
    inside(installed_maps, ROOT / "install")
    for name in ("robot2_map_v2.yaml", "robot2_map_v2.pgm", "robot2_map_v2.sha256"):
        if digest(source_maps / name) != digest(installed_maps / name):
            raise ValueError(f"Installed map asset differs from source: {name}")
    for line in (source_maps / "robot2_map_v2.sha256").read_text().splitlines():
        expected, name = line.split()
        if name not in {"robot2_map_v2.yaml", "robot2_map_v2.pgm"} or digest(source_maps / name) != expected:
            raise ValueError(f"Map checksum mismatch: {name}")
    print("PASS: installed/source default map bytes match")


def check():
    check_imports()
    from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Navigator  # noqa: F401
    check_entry("rc_mini_v3", "rc_follower", "rc_follower_node")
    check_entry("rc_mini_v3", "dummy_costmap", "dummy_costmap_node")
    for module in ("auto_readiness", "first_approach", "helpers", "remote_webcam_graph"):
        check_module("rc_mini_v3", module)
    check_model(ROOT / "models/best.pt")
    check_map()
    filename = ROOT / "src/rc_mini_v3/config/rc_follower.yaml"
    print(f"Config {filename.name} SHA256={digest(filename)}")


def main():
    if len(sys.argv) != 2 or sys.argv[1] != "main":
        print("Use integrated_runtime_check.py main", file=sys.stderr)
        return 2
    try:
        check()
    except Exception as exc:
        print(f"FAIL: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1
    print("PASS: main-PC file/import preflight only; no camera, inference, ROS nodes or motion.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
