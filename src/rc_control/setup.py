from setuptools import find_packages, setup

package_name = 'rc_control'
setup(
    name=package_name, version='0.0.1', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='rokey_a2', maintainer_email='todo@todo.com',
    description='Mission FSM and isolated follow preview', license='MIT',
    entry_points={'console_scripts': [
        'mission_fsm_node = rc_control.mission_fsm_node:main',
        'follow_preview_node = rc_control.follow_preview_node:main',
        'velocity_mux_node = rc_control.velocity_mux_node:main',
    ]},
)
