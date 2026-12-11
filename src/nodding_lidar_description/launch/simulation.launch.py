from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('nodding_lidar_description'))
    ros_gz_sim_share = Path(get_package_share_directory('ros_gz_sim'))
    world = share / 'worlds' / 'nodding_lidar_world.sdf'
    robot_description = Command([
        'xacro ', str(share / 'urdf' / 'nodding_lidar.urdf.xacro'),
        ' gazebo_joint_control:=', LaunchConfiguration('gazebo_joint_control'),
    ])

    gazebo_launch = PythonLaunchDescriptionSource(
        str(ros_gz_sim_share / 'launch' / 'gz_sim.launch.py')
    )
    gazebo = IncludeLaunchDescription(
        gazebo_launch,
        launch_arguments={'gz_args': f'-r {world}'}.items(),
        condition=IfCondition(LaunchConfiguration('gazebo_gui')),
    )
    gazebo_server = IncludeLaunchDescription(
        gazebo_launch,
        launch_arguments={'gz_args': f'-s -r {world}'}.items(),
        condition=UnlessCondition(LaunchConfiguration('gazebo_gui')),
    )
    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(robot_description, value_type=str),
            'use_sim_time': True,
        }],
    )
    joint_states = TimerAction(
        period=7.0,
        actions=[
            Node(
                package='nodding_lidar_description',
                executable='nodding_lidar_demo.py',
                name='nodding_lidar_state',
                output='screen',
                parameters=[{
                    'input_mode': 'continuous',
                    'gazebo_control': ParameterValue(
                        LaunchConfiguration('gazebo_joint_control'), value_type=bool
                    ),
                    'frequency_hz': ParameterValue(
                        LaunchConfiguration('frequency_hz'), value_type=float
                    ),
                    'direction': ParameterValue(
                        LaunchConfiguration('direction'), value_type=int
                    ),
                    'crank_radius_m': 0.0304955097469,
                    'rocker_radius_m': 0.036,
                    'coupler_length_m': 0.092010998719,
                    'ground_length_m': 0.09,
                    'crank_zero_angle_rad': 0.0604668184513,
                    'use_sim_time': True,
                }],
            )
        ],
    )
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/model/nodding_lidar/crank_joint/cmd_pos@std_msgs/msg/Float64]ignition.msgs.Double',
            '/model/nodding_lidar/pinion_joint/cmd_pos@std_msgs/msg/Float64]ignition.msgs.Double',
            '/model/nodding_lidar/rod_visual_joint/cmd_pos@std_msgs/msg/Float64]ignition.msgs.Double',
        ],
        output='screen',
    )
    spawn_robot = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=[
                    '-world', 'nodding_lidar_world',
                    '-topic', '/robot_description',
                    '-name', 'nodding_lidar',
                    '-x', '0',
                    '-y', '-0.025',
                    '-z', '0.5',
                ],
                output='screen',
            )
        ],
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', str(share / 'config' / 'simulation.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('gazebo_gui', default_value='true', description='Start the Gazebo GUI'),
        DeclareLaunchArgument(
            'gazebo_joint_control',
            default_value='true',
            choices=['true', 'false'],
            description='Drive the Gazebo model joints from frequency_hz',
        ),
        DeclareLaunchArgument(
            'frequency_hz',
            default_value='0.03',
            description='Crank speed in revolutions per second',
        ),
        DeclareLaunchArgument(
            'direction',
            default_value='1',
            choices=['1', '-1'],
            description='Crank rotation direction',
        ),
        AppendEnvironmentVariable(
            'IGN_GAZEBO_SYSTEM_PLUGIN_PATH',
            str(share.parent.parent / 'lib'),
        ),
        gazebo,
        gazebo_server,
        bridge,
        state_publisher,
        joint_states,
        spawn_robot,
        rviz,
    ])
