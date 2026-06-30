import launch
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    package_name = 'com_bridge'
    
    use_sim_time_arg = DeclareLaunchArgument(
        name="use_sim_time", 
        default_value="True",
        description="Use simulated time"
    )

    controller_node = Node(
        package=package_name,
        executable='velocity_offboard_control',
        name='velocity_offboard_control',
        output='screen',
        emulate_tty=True,  # This ensures Python's print() statements are shown
    )

    joystick_teleop_node = Node(
        package=package_name,
        executable='joystick_teleop',
        name='teleop_joystick',
        output='screen',
        emulate_tty=True,  # This ensures Python's print() statements are shown
    )

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        parameters=[
            os.path.join(get_package_share_directory("com_bridge"), "config", "joy_config.yaml"),
            {"use_sim_time": LaunchConfiguration("use_sim_time")}
        ]
    )

    keyboard_teleop_node = Node(
        package=package_name,
        executable='teleop_keyboard',
        name='teleop_keyboard',
        output='screen',
        emulate_tty=True,  # This ensures Python's print() statements are shown
    )

    return launch.LaunchDescription([
        use_sim_time_arg,
        controller_node,
        keyboard_teleop_node,
        # joystick_teleop_node,
        # joy_node,
    ])