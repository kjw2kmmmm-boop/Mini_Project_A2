from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'rc_navigation'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'maps'), glob('maps/*.yaml') + glob('maps/*.pgm') + glob('maps/*.png') + glob('maps/*.sha256')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey_a2',
    maintainer_email='todo@todo.com',
    description='Approach and follow candidate planning and Nav2 configuration for TurtleBot4',
    license='MIT',
    entry_points={
        'console_scripts': [
            'navigation_node = rc_navigation.navigation_node:main',
            'follow_candidate_node = rc_navigation.follow_candidate_node:main',
        ],
    },
)
