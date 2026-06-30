from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'com_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rohan',
    maintainer_email='rohan2104jadhav@example.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'drone_flight = com_bridge.drone_flight:main',
            'joystick_teleop = com_bridge.teleop_joystick:main',
            'velocity_offboard_control = com_bridge.velocity_offboard_control:main',
            # 'camera_node = com_bridge.camera_node:main',
            'teleop_keyboard = com_bridge.teleop_keyboard:main',
            'aruco_detection = com_bridge.aruco_detection:main',
            'test_flight = com_bridge.test_flight:main',
        ],
    },
)
