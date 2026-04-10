from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def generate_launch_description():
    sr_inflation = Node(
        package='pump_control',
        executable='sr_inflation',
        name='sr_inflation',
        output='screen',
        parameters=[{'auto_inflate': True}],
    )

    force_estimator = Node(
        package='pump_control',
        executable='force_estimator',
        name='force_estimator',
        output='screen',
    )

    running = Node(
        package='pump_control',
        executable='running',
        name='running',
        output='screen',
    )

    running_gui = Node(
        package='pump_control',
        executable='running_gui',
        name='running_gui',
        output='screen',
    )

    # Start force_estimator, running, running_gui, and plotjuggler only after sr_inflation exits
    plotjuggler = ExecuteProcess(
        cmd=['ros2', 'run', 'plotjuggler', 'plotjuggler'],
        output='screen',
        name='plotjuggler',
    )

    start_after_inflation = RegisterEventHandler(
        OnProcessExit(
            target_action=sr_inflation,
            on_exit=[force_estimator, running, running_gui, plotjuggler],
        )
    )

    return LaunchDescription([
        sr_inflation,
        start_after_inflation,
    ])
