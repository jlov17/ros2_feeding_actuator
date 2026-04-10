from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """
    Launch file for TMCM6214 pump control node
    
    Usage:
        ros2 launch pump_control tmcm6214.launch.py
    """
    return LaunchDescription([
        Node(
            package='pump_control',
            executable='sr_pump',
            name='sr_pump',
            output='screen',
            additional_env={'RCUTILS_CONSOLE_OUTPUT_FORMAT': '{message}'},
        ),
        Node(
            package='pump_control',
            executable='sr_gui',
            name='sr_gui',
            output='screen',
        ),
    ])
