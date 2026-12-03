"""Load a saved orchard map and localize the simulated robot."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Start the simulator, map server, and AMCL."""
    share = Path(get_package_share_directory('orchard_sim'))
    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server',
        namespace='', output='screen',
        parameters=[{'use_sim_time': True, 'yaml_filename': LaunchConfiguration('map')}],
    )
    amcl = Node(
        package='nav2_amcl', executable='amcl', name='amcl', namespace='', output='screen',
        parameters=[str(share / 'config' / 'amcl.yaml')],
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'manage_localization', default_value='true',
            description='Manage map server and AMCL when launched without navigation',
        ),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'rviz_config', default_value=str(share / 'config' / 'mapping.rviz'),
        ),
        DeclareLaunchArgument('map', default_value=str(share / 'maps' / 'orchard.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'sim.launch.py')),
            launch_arguments={
                'gui': LaunchConfiguration('gui'),
                'rviz': LaunchConfiguration('rviz'),
                'rviz_config': LaunchConfiguration('rviz_config'),
            }.items(),
        ),
        map_server,
        amcl,
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization', output='screen',
            condition=IfCondition(LaunchConfiguration('manage_localization')),
            parameters=[{
                'use_sim_time': True, 'autostart': True,
                'node_names': ['map_server', 'amcl'],
                'bond_timeout': 10.0,
            }],
        ),
    ])
