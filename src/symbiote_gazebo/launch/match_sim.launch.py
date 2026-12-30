"""The simulation plus the match logic and the stand-ins that it still needs."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

ARGUMENTS = (
    ('auto_start', 'false', 'Start the match as soon as everything is ready'),
    ('spot', 'l1_shared_south', 'Building Spot: l1_shared_south or l1_shared_north'),
    ('log_folder', '~/symbiote_match_logs', 'Where the state logs go'),
    ('sim_navigation', 'true', 'Stand-in for Nav2; false = use the real Nav2'),
    ('sim_detector', 'true', 'Stand-in for the detector; false = use the real one'),
    ('gripper_delay', '2.0', 'Seconds that the fake gripper needs'),
    ('gripper_fail', '0', 'Fail this many goals on purpose; -1 = all'),
    ('tr_order', 'earth,earth,sky', 'Blocks that the TR stand-in delivers, in order'),
)


def start(context):
    """Start the nodes."""
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def node(name, **parameters):
        return Node(package='symbiote_behavior', executable=name, output='screen',
                    parameters=[{'use_sim_time': True, **parameters}])

    # The same Start/Retry Zones as in br_sim.launch.py, which has set start_zone.
    zone = {'start_x': -5.15 if value('start_zone') == '1' else -4.35, 'start_y': -5.15}
    nodes = [
        node('match', spot=value('spot'), log_folder=value('log_folder'),
             auto_start=value('auto_start').lower() == 'true', **zone),
        node('fake_gripper', delay=float(value('gripper_delay')),
             fail=int(value('gripper_fail'))),
        node('sim_crew', order=value('tr_order'), **zone),
    ]
    return nodes + [node(name) for name in ('sim_navigation', 'sim_detector')
                    if value(name).lower() == 'true']


def generate_launch_description():
    """Everything of br_sim.launch.py, whose arguments work here too, and the match."""
    share = FindPackageShare('symbiote_gazebo').find('symbiote_gazebo')
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default, description=text)
          for name, default, text in ARGUMENTS),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'br_sim.launch.py'))),
        OpaqueFunction(function=start),
    ])
