from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # ── Wait for can0 before starting the TMCM-6214 driver ──────────────────
    # Blocks until the CANable2 slcand interface is fully up.
    wait_for_can0 = ExecuteProcess(
        cmd=['bash', '-c',
             'until ip link show can0 > /dev/null 2>&1; do sleep 0.5; done; echo "can0 is up"'],
        output='screen',
        name='wait_for_can0',
    )

    # ── SR pump: TMCM-6214 driver (starts only after can0 is up) ─────────────
    tmcm_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('adi_tmcl'),
                'launch',
                'tmcm_6214_custom.launch.py',
            )
        )
    )

    start_tmcl_after_can = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_can0,
            on_exit=[tmcm_launch],
        )
    )

    # ── SFA pump: micro-ROS agent (serial) ────────────────────────────────────
    micro_ros_agent = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'micro_ros_agent', 'micro_ros_agent',
            'serial', '--dev', '/dev/sfa_pump', '-b', '921600',
        ],
        output='screen',
        name='micro_ros_agent',
    )

    # ── SR pump application node + GUI ────────────────────────────────────────
    sr_pump = Node(
        package='pump_control',
        executable='sr_pump',
        name='sr_pump',
        output='screen',
    )

    sr_gui = Node(
        package='pump_control',
        executable='sr_gui',
        name='sr_gui',
        output='screen',
    )

    # ── SFA pump application node + GUI ──────────────────────────────────────
    sfa_pump = Node(
        package='pump_control',
        executable='sfa_pump',
        name='sfa_pump',
        output='screen',
    )

    sfa_gui = Node(
        package='pump_control',
        executable='sfa_gui',
        name='sfa_gui',
        output='screen',
    )

    return LaunchDescription([
        wait_for_can0,
        start_tmcl_after_can,
        micro_ros_agent,
        sr_pump,
        sr_gui,
        sfa_pump,
        sfa_gui,
    ])
