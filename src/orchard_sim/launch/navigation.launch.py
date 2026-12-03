"""Start orchard localization and single-goal Nav2 navigation."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Connect planning, control and recovery to the existing simulator."""
    share = Path(get_package_share_directory('orchard_sim'))
    params = str(share / 'config' / 'nav2.yaml')
    servers = [
        ('nav2_controller', 'controller_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
    ]
    nodes = [
        Node(
            package=package, executable=name, name=name, output='screen',
            parameters=[params, {'use_sim_time': True}],
        )
        for package, name in servers
    ]
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('map', default_value=str(share / 'maps' / 'orchard_navigation.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'localization.launch.py')),
            launch_arguments={
                'manage_localization': 'false',
                'gui': LaunchConfiguration('gui'),
                'rviz': LaunchConfiguration('rviz'),
                'map': LaunchConfiguration('map'),
                'rviz_config': str(share / 'config' / 'navigation.rviz'),
            }.items(),
        ),
        *nodes,
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen',
            parameters=[{
                'use_sim_time': True, 'autostart': True,
                'node_names': ['map_server', 'amcl', *[name for _, name in servers]],
                'bond_timeout': 10.0,
            }],
        ),
    ])
