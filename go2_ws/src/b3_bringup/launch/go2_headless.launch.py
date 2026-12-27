import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    world = LaunchConfiguration('world').perform(context)
    pkg_description = LaunchConfiguration('pkg_description').perform(context)
    pkg_path = get_package_share_directory(pkg_description)
    payload = LaunchConfiguration('payload').perform(context).lower() in ('true', '1')
    cargo = LaunchConfiguration('cargo').perform(context).lower() in ('true', '1')
    gui = LaunchConfiguration('gui').perform(context).lower() in ('true', '1')
    if payload:
        xacro_file = os.path.join(
            get_package_share_directory('b3_bringup'), 'xacro',
            'go2_with_payload.xacro')
    else:
        xacro_file = os.path.join(pkg_path, 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(
        xacro_file, mappings={'GAZEBO': 'true', 'EXTERNAL_SENSORS': 'false'}
    ).toxml()

    world_path = os.path.join(
        get_package_share_directory('gz_quadruped_playground'),
        'worlds', world + '.sdf')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'publish_frequency': 20.0,
            'use_tf_static': True,
            'robot_description': robot_description,
            'use_sim_time': True,
            'ignore_timestamp': True,
        }],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'robot',
                   '-allow_renaming', 'true', '-z', '0.5'],
    )

    cargo_spawn = None
    if cargo:
        cargo_spawn = Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            arguments=[
                '-file', os.path.join(
                    get_package_share_directory('b3_bringup'),
                    'models', 'cargo.sdf'),
                '-name', 'cargo',
                '-x', '-0.28', '-y', '0.0', '-z', '0.55',
                '-allow_renaming', 'false',
            ],
        )

    gz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'),
            'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ('-r -v 4 ' if gui else '-s -r -v 4 ') + world_path}.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/cargo/detach@std_msgs/msg/Empty]gz.msgs.Empty',
            '/cargo/state@std_msgs/msg/String[gz.msgs.StringMsg',
        ],
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
        parameters=[{'use_sim_time': True}],
    )
    imu_sensor_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['imu_sensor_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
        parameters=[{'use_sim_time': True}],
    )
    unitree_guide_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['unitree_guide_controller', '--controller-manager', '/controller_manager'],
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    delay_imu = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[imu_sensor_broadcaster],
        )
    )
    delay_guide = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=imu_sensor_broadcaster,
            on_exit=[unitree_guide_controller],
        )
    )

    actions = [
        gz_launch,
        robot_state_publisher,
        bridge,
        spawn,
    ]
    if cargo_spawn is not None:
        actions.append(cargo_spawn)
    actions.extend([
        joint_state_broadcaster,
        delay_imu,
        delay_guide,
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='default'),
        DeclareLaunchArgument('pkg_description', default_value='go2_description'),
        DeclareLaunchArgument('payload', default_value='false'),
        DeclareLaunchArgument('cargo', default_value='false'),
        DeclareLaunchArgument('gui', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
