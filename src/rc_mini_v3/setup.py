from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'rc_mini_v3'

setup(
    name=package_name,
    version='0.3.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sohojin',
    maintainer_email='todo@todo.com',
    description='Mini project v3: RC Follower (webcam TargetMap -> Nav2, lost -> spin search with OAK-D, follow)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'rc_follower = rc_mini_v3.rc_follower_node:main',
            'dummy_costmap = rc_mini_v3.dummy_costmap_node:main',
        ],
    },
)
