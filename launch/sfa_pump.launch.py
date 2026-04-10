from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pump_control',
            executable='sfa_pump',
            name='sfa_pump',
            output='screen',
            additional_env={'RCUTILS_CONSOLE_OUTPUT_FORMAT': '{message}'},
        ),
        Node(
            package='pump_control',
            executable='sfa_gui',
            name='sfa_gui',
            output='screen',
        ),
    ])
