import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    control_dir = get_package_share_directory('training_control')
    gui = LaunchConfiguration('gui')
    sensors = LaunchConfiguration('sensors')
    params_file = os.path.join(control_dir, 'config', 'pickup_poses.yaml')

    control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(control_dir, 'launch', 'control.launch.py')
        ),
        launch_arguments={
            'gui': gui,
            'spawn': 'pickup',
            'sensors': sensors,
        }.items(),
    )

    pickup_node = Node(
        package='training_control',
        executable='pickup_node',
        name='pickup_node',
        output='screen',
        parameters=[params_file, {'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'sensors', default_value='false', choices=['true', 'false']),
        control_launch,
        pickup_node,
    ])
