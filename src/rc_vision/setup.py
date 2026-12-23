from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'rc_vision'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
<<<<<<< HEAD
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'weights', 'webcam'),
         ['weights/webcam/yolo8n_best.pt']),
=======
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'weights'), glob('weights/*.pt')),
>>>>>>> 80eedf5 (rc_vision에 webcam_yolo_node.py << 만들어둠)
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey_a2',
    maintainer_email='todo@todo.com',
    description='YOLO detection package for webcam and TurtleBot4 OAK-D',
    license='MIT',
    entry_points={
        'console_scripts': [
            'webcam_node = rc_vision.webcam_node:main',
            'oakd_node = rc_vision.oakd_node:main',
            'webcam_yolo_node = rc_vision.webcam_yolo_node:main',
        ],
    },
)
