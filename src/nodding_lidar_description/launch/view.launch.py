from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def setup(context):
    pkg = 'nodding_lidar_description'
    share = Path(get_package_share_directory(pkg))
    mode = LaunchConfiguration('mode').perform(context)
    freq = float(LaunchConfiguration('frequency_hz').perform(context))
    direction = int(LaunchConfiguration('direction').perform(context))
    model = xacro.process_file(str(share/'urdf'/'moving_base.urdf.xacro')).toxml()
    actions = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                    output='screen', parameters=[{'robot_description': model,
                                                  'publish_frequency': 100.0}])]
    if mode in ('gui', 'demo'):
        params = {
            'crank_radius_m': 0.0304955097469,
            'rocker_radius_m': 0.036,
            'coupler_length_m': 0.092010998719,
            'ground_length_m': 0.09,
            'crank_zero_angle_rad': 0.0604668184513,
        }
        params['frequency_hz'] = freq
        params['direction'] = direction
        params['input_mode'] = 'command' if mode == 'gui' else 'continuous'
        params['publish_wheel_states'] = True
        actions.append(Node(package=pkg, executable='nodding_lidar_demo.py',
                            output='screen', parameters=[params]))
        if mode == 'gui':
            actions.append(Node(package=pkg, executable='nodding_lidar_crank_gui.py', output='screen'))
    if LaunchConfiguration('rviz').perform(context) == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                            arguments=['-d', str(share/'config'/'nodding_lidar.rviz')]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='demo', choices=['gui', 'demo', 'hardware']),
        DeclareLaunchArgument('frequency_hz', default_value='0.03', description='Crank revolutions per second'),
        DeclareLaunchArgument('direction', default_value='1', choices=['1', '-1']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
