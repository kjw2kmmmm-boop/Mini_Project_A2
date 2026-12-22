from setuptools import find_packages, setup

package_name = 'turtlebot4_beep'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey_a2',
    maintainer_email='todo@todo.com',
    description='TurtleBot4 beep test package',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'beep_node = turtlebot4_beep.beep_node:main',
        ],
    },
)
