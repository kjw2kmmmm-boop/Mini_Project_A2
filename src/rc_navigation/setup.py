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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey_a2',
    maintainer_email='todo@todo.com',
    description='Map assets for TurtleBot4 V3',
    license='MIT',
)
