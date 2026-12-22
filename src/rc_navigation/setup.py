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
        (os.path.join('share', package_name, 'maps'), glob('maps/*.yaml') + glob('maps/*.pgm') + glob('maps/*.png')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey_a2',
    maintainer_email='todo@todo.com',
    description='Navigation and RC car following package for TurtleBot4',
    license='MIT',
    entry_points={
        'console_scripts': [
            'navigation_node = rc_navigation.navigation_node:main',
            'follower_node = rc_navigation.follower_node:main',
        ],
    },
)
