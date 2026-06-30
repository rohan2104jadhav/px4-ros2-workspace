#!/usr/bin/env python3

"""
PX4 Minimal Launch File
Launches PX4 SITL and MicroXRCE Agent
"""

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
import os

def generate_launch_description():
    
    # Define PX4 directory path
    px4_dir = os.path.expanduser('~/px4/PX4-Autopilot')
    # qgc_path = os.path.expanduser('~/Downloads/QGroundControl-x86_64.AppImage')
    px4_dir2 = os.path.expanduser('~/px4/microros_ws')
    return LaunchDescription([
        # 1. Launch PX4 SITL with Gazebo in a new terminal
        ExecuteProcess(
            cmd=[
                'gnome-terminal',
                '--title=PX4 SITL',
                '--',
                'bash', '-c',
                f'cd {px4_dir} && make px4_sitl gz_x500; exec bash'
            ],
            output='screen',
            name='px4_sitl'
        ),
        
        # 2. Launch MicroXRCE Agent after 3 seconds
        TimerAction(
            period=3.0,
            actions=[
                ExecuteProcess(
                    cmd=[
                        'gnome-terminal',
                        '--title=MicroXRCE Agent',
                        '--',
                        'bash', 'source install /setup.bash',   
                        f'cd {px4_dir2} && ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888; exec bash'
                    ],
                    output='screen',
                    name='microxrce_agent'
                )
            ]
        ),

        # # 3. Launch QGroundControl after 5 seconds
        # TimerAction(
        #     period=5.0,
        #     actions=[
        #         ExecuteProcess(
        #             cmd=[qgc_path],
        #             output='screen',
        #             name='qgroundcontrol'
        #         )
        #     ]
        # ),

    ])