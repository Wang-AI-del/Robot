import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('training_bringup')
    control_dir = get_package_share_directory('training_control')

    robot_xacro = os.path.join(
        control_dir, 'urdf', 'training_robot.ros2_control.xacro'
    )

    gui = LaunchConfiguration('gui')
    spawn = LaunchConfiguration('spawn')
    sensors = LaunchConfiguration('sensors')

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'gui': gui,
            'spawn': spawn,
            'sensors': sensors,
            'robot_xacro': robot_xacro,
        }.items(),
    )

    load_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    load_diff_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller'],
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    load_arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller'],
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    delay_diff_drive = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_joint_state_broadcaster,
            on_exit=[load_diff_drive_controller],
        )
    )

    delay_arm_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_diff_drive_controller,
            on_exit=[load_arm_controller],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            choices=['true', 'false'],
            description='Run the Gazebo GUI.',
        ),
        DeclareLaunchArgument(
            'spawn',
            default_value='start',
            choices=['start', 'pickup'],
            description='Spawn in the entrance zone or in front of a pickup block.',
        ),
        DeclareLaunchArgument(
            'sensors',
            default_value='false',
            choices=['true', 'false'],
            description='Enable camera and LiDAR topics.',
        ),
        sim_launch,
        load_joint_state_broadcaster,
        delay_diff_drive,
        delay_arm_controller,
    ])
