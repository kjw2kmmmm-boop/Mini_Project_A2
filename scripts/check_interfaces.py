#!/usr/bin/env python3
"""Static V3 IDL, package, endpoint and motion-publisher checks; no ROS."""
import ast
import json
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def idl_sections(text):
    sections = [[]]
    for line in text.splitlines():
        line = line.split('#', 1)[0].strip()
        if line == '---':
            sections.append([])
        elif line:
            sections[-1].append(' '.join(line.split()))
    return sections


def check():
    errors = []
    def require(condition, message):
        if not condition:
            errors.append(message)

    contract = json.loads((ROOT/'docs/contracts.json').read_text())
    base = ROOT/'src/rc_interfaces'
    found = {str(p.relative_to(base)) for p in base.rglob('*')
             if p.suffix in ('.msg', '.srv', '.action')}
    require(found == set(contract['idl']), f'IDL list mismatch: {found ^ set(contract["idl"])}')
    cmake = (base/'CMakeLists.txt').read_text()
    for rel, expected in contract['idl'].items():
        p = base/rel
        require(p.is_file() and idl_sections(p.read_text()) == expected, f'IDL drift: {rel}')
        require(f'"{rel}"' in cmake, f'IDL not generated: {rel}')
    require(contract['active_project_idl'] == [], 'Active V3 IDL drift')
    names = [e['name'] for e in contract['endpoints']]
    require(len(names) == len(set(names)), 'Duplicate endpoints')
    docs = (ROOT/'docs/INTERFACES.md').read_text()
    for e in contract['endpoints']:
        require(e['name'] in docs and e['type'] in docs, f'Missing endpoint documentation: {e["name"]}')
    require(all(name in names for name in ('/rc_vision/rc_car_point','/rc_event/started','/rc_vision/dummy_point','/robot2/navigate_to_pose')), 'Missing V3 endpoint')
    vision = ROOT/'src/rc_vision'
    follower = ROOT/'src/rc_mini_v3'
    for filename, expected in (
        (vision/'config/webcam_params.yaml', ['"/rc_car/global_goal"', 'robot2_map_v2']),
        (follower/'config/rc_follower.yaml', ['"/rc_vision/rc_car_point"', 'require_start_event: true', 'oakd/rgb/image_raw/compressed',
                                             'oakd/stereo/image_raw', 'oakd/rgb/camera_info']),
        (vision/'setup.py', ['webcam_yolo_node = rc_vision.webcam_yolo_node:main',
                             'weights/webcam/yolo8n_best.pt']),
        (follower/'setup.py', ['rc_follower = rc_mini_v3.rc_follower_node:main']),
        (ROOT/'scripts/mission.sh', ['rc_mini_v3.remote_webcam_graph',
                                     'ros2 run rc_mini_v3 rc_follower',
                                     'real:localization', 'real:rviz', 'real:nav2']),
    ):
        require(filename.is_file(), f'Missing {filename}')
        if filename.is_file():
            for literal in expected:
                require(literal in filename.read_text(), f'Configuration drift: {filename.name}: {literal}')
    require((vision/'COLCON_IGNORE').exists(), 'Main workspace must ignore reference webcam package')
    for pkg in ('rc_control', 'turtlebot4_beep'):
        require(not (ROOT/'src'/pkg/'package.xml').exists(), f'Removed package active: {pkg}')
    require((ROOT/'src/rc_bringup/launch/system.launch.py').is_file(), 'V3 Launch missing')
    for p in ('src/rc_vision/rc_vision/webcam_node.py', 'src/rc_vision/rc_vision/oakd_node.py',
              'src/rc_navigation/rc_navigation/navigation_node.py'):
        require(not (ROOT/p).exists(), f'Obsolete adapter: {p}')
    for pkg in ('rc_vision', 'rc_mini_v3', 'rc_navigation'):
        for p in (ROOT/'src'/pkg/pkg).glob('*.py'):
            for node in ast.walk(ast.parse(p.read_text())):
                if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                        and node.func.attr == 'create_publisher' and len(node.args) >= 2
                        and isinstance(node.args[1], ast.Constant)):
                    topic = node.args[1].value
                    if isinstance(topic, str):
                        require(not ('cmd_vel' in topic), f'Direct velocity publisher: {p}:{node.lineno}')
    for name in ('v3_system_architecture', 'v3_ros_communication', 'v3_mission_flow'):
        try:
            ET.parse(ROOT/'docs/images'/f'{name}.svg')
        except (ET.ParseError, OSError):
            errors.append(f'Invalid/missing {name}.svg')
    for document in [ROOT/'README.md', ROOT/'INTEGRATION.md', *(ROOT/'docs').glob('*.md')]:
        for link in re.findall(r'\]\(([^)]+)\)', document.read_text()):
            if not link.startswith(('https:', 'http:', '#', 'mailto:')):
                require((document.parent/link.split('#')[0]).exists(),
                        f'Broken link {document.name}: {link}')
    return errors


if __name__ == '__main__':
    errors = check()
    for error in errors:
        print('FAIL:', error)
    if errors:
        sys.exit(1)
    print('PASS: V3 IDL, configured endpoints, package cleanup, entry points and literal velocity check')
    print('NOTE: static checks are not a runtime ROS or safety certification')
