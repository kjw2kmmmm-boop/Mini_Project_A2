#!/usr/bin/env python3
"""Deterministic contract drift check; no ROS or hardware needed."""
import ast
import json
from pathlib import Path
import sys
import re
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]

def idl_sections(text):
    sections = [[]]
    for line in text.splitlines():
        line = line.split('#', 1)[0].strip()
        if not line:
            continue
        if line == '---':
            sections.append([])
        else:
            sections[-1].append(' '.join(line.split()))
    return sections

def check():
    errors = []
    def require(condition, message):
        if not condition:
            errors.append(message)
    contract = json.loads((ROOT/'docs/contracts.json').read_text())
    base = ROOT/'src/rc_interfaces'
    found = {
        str(p.relative_to(base)) for p in base.rglob('*')
        if p.suffix in ('.msg', '.srv', '.action')
    }
    require(found == set(contract['idl']), f'IDL list mismatch: {found ^ set(contract["idl"])}')
    cmake = (base/'CMakeLists.txt').read_text()
    for rel, expected in contract['idl'].items():
        file = base/rel
        require(file.exists(), f'IDL missing: {rel}')
        if file.exists():
            require(idl_sections(file.read_text()) == expected, f'IDL drift: {rel}')
        require(f'"{rel}"' in cmake, f'CMake generation missing: {rel}')
    docs = (ROOT/'docs/INTERFACES.md').read_text()
    names = [e['name'] for e in contract['endpoints']]
    require(len(names) == len(set(names)), 'Duplicate endpoint name')
    for e in contract['endpoints']:
        require(e['name'] in docs and e['type'] in docs, f'Endpoint missing from docs: {e}')
    for filename in ('AGENTS.md','README.md','CONTRIBUTING.md','docs/SCENARIO.md',
                     'docs/DEVELOPMENT.md','docs/INTEGRATION_GUIDE.md','docs/HANDOFF_TEMPLATE.md',
                     'docs/ENVIRONMENT.md','docs/TEST_PLAN.md','docs/CHANGELOG.md','docs/ROADMAP.md'):
        require((ROOT/filename).is_file(), f'Document missing: {filename}')
    # No algorithm is executed here. Check configuration layout and installed file mapping.
    vision = ROOT/'src/rc_vision'
    for name in ('webcam_params.yaml', 'oakd_params.yaml'):
        require((vision/'config'/name).is_file(), f'Missing camera-specific config: {name}')
        require(name in (ROOT/'src/rc_bringup/launch/system.launch.py').read_text(),
                f'Contract launch missing config: {name}')
    require(not (vision/'config/vision_params.yaml').exists(), 'Obsolete vision_params.yaml')
    require('weights/webcam/yolo8n_best.pt' in (vision/'setup.py').read_text(),
            'External webcam weights not registered for installation')
    # Check registered entry points and their isolated endpoint constants.
    modules = {'webcam_node':'rc_vision','oakd_node':'rc_vision',
               'navigation_node':'rc_navigation'}
    for module, pkg in modules.items():
        p = ROOT/'src'/pkg/pkg/f'{module}.py'
        require(p.is_file(), f'Module missing: {p}')
        if not p.exists():
            continue
        tree = ast.parse(p.read_text())
        strings = {n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str)}
        expected = contract['template_endpoints'][module]
        require(expected in strings, f'Template endpoint drift: {module}')
        require(f'{module} = {pkg}.{module}:main' in (ROOT/'src'/pkg/'setup.py').read_text(),
                f'Missing console script: {module}')
    # Literal-only backstop; dynamic remaps/strings and runtime safety still need review.
    for pkg in ('rc_vision','rc_navigation'):
        for p in (ROOT/'src'/pkg/pkg).glob('*.py'):
            tree = ast.parse(p.read_text())
            for node in ast.walk(tree):
                if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                    and node.func.attr == 'create_publisher' and len(node.args) >= 2):
                    topic = node.args[1]
                    if isinstance(topic, ast.Constant) and isinstance(topic.value, str):
                        name = topic.value
                        require(not (name == 'cmd_vel' or name.endswith('/cmd_vel')),
                                f'Direct final velocity publisher: {p}:{node.lineno}')
    require(contract['topic_qos']['depth'] == 5, 'Unexpected QoS depth; review contract')
    require(contract['modes'] == ['NAV', 'STOP'], 'Only NAV/STOP modes allowed')
    require(not any('follow' in e['name'].lower() for e in contract['endpoints']),
            'Obsolete follow endpoint')
    require(not (ROOT/'src/rc_navigation/rc_navigation/follower_node.py').exists(),
            'Obsolete follower executable')
    for name in ('system_architecture', 'ros_communication', 'package_structure', 'mission_flow', 'module_workflow'):
        image = ROOT/'docs/images'/f'{name}.svg'
        require(image.is_file(), f'Image missing: {name}')
        if image.is_file():
            try:
                ET.parse(image)
            except ET.ParseError:
                require(False, f'Invalid SVG: {name}')
    for document in [ROOT/'README.md', *(ROOT/'docs').glob('*.md')]:
        for link in re.findall(r'\]\(([^)]+)\)', document.read_text()):
            if not link.startswith(('https:', 'http:', '#', 'mailto:')):
                require((document.parent/link.split('#')[0]).exists(),
                        f'Broken relative link: {document.name}: {link}')
    require(contract['observe_phases'] == ['ACQUIRE', 'VERIFY'], 'Local request phases drift')
    require(contract['approach_phases'] == ['GLOBAL', 'PRECISE'], 'Approach phases drift')
    require('velocity_mux_node = rc_control.velocity_mux_node:main' in
            (ROOT/'src/rc_control/setup.py').read_text(), 'Gate scaffold executable missing')
    require(contract['real_motion_enabled'] is False, 'Real motion must remain disabled in scaffold')
    return errors

def main():
    errors = check()
    for e in errors:
        print('FAIL:', e)
    if errors:
        return 1
    print('PASS: IDL, endpoint docs, registered isolated templates, literal velocity check')
    print('NOTE: static checks are not a runtime ROS or safety certification')
    return 0

if __name__ == '__main__':
    sys.exit(main())
