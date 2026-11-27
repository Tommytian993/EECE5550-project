"""Load a saved orchard map and localize the simulated robot."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription
from launch.actions import RegisterEventHandler
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def transition(node, transition_id):
    """Request a lifecycle transition for one node."""
    return EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(node), transition_id=transition_id,
    ))


def generate_launch_description():
    """Start the simulator, map server, and AMCL."""
    share = Path(get_package_share_directory('orchard_sim'))
    map_server = LifecycleNode(
        package='nav2_map_server', executable='map_server', name='map_server',
        namespace='', output='screen',
        parameters=[{'use_sim_time': True, 'yaml_filename': LaunchConfiguration('map')}],
    )
    amcl = LifecycleNode(
        package='nav2_amcl', executable='amcl', name='amcl', namespace='', output='screen',
        parameters=[str(share / 'config' / 'amcl.yaml')],
    )
    handlers = [
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=map_server, start_state='configuring', goal_state='inactive',
            entities=[transition(map_server, Transition.TRANSITION_ACTIVATE)],
        )),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=map_server, goal_state='active',
            entities=[transition(amcl, Transition.TRANSITION_CONFIGURE)],
        )),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=amcl, start_state='configuring', goal_state='inactive',
            entities=[transition(amcl, Transition.TRANSITION_ACTIVATE)],
        )),
    ]
    return LaunchDescription([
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
        *handlers,
        map_server,
        amcl,
        transition(map_server, Transition.TRANSITION_CONFIGURE),
    ])
