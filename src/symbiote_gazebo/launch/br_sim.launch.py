"""Start the arena with the Builder Robot, the ROS bridge and RViz."""

import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# Centres of the two red Start/Retry Zones (Appendix Fig 3.2a, mirrored).
# 1 is the corner zone, 2 the zone nearer the centre line.
RED_START_ZONES = {'1': (-5.15, -5.15), '2': (-4.35, -5.15)}


def spawn_robot(context):
    """Spawn the robot at the centre of the chosen zone."""
    x, y = RED_START_ZONES[LaunchConfiguration('start_zone').perform(context)]
    return [Node(
        package='ros_gz_sim', executable='create', output='screen',
        parameters=[{
            'world': 'robocon2027', 'name': 'br',
            'topic': 'robot_description', 'x': x, 'y': y, 'z': 0.0,
            'Y': float(LaunchConfiguration('yaw').perform(context)),
        }])]


def generate_launch_description():
    """Arena, robot, bridge and RViz."""
    here = FindPackageShare('symbiote_gazebo')
    xacro_file = PathJoinSubstitution(
        [FindPackageShare('symbiote_description'), 'urdf', 'br.urdf.xacro'])
    description = ParameterValue(
        Command(['xacro ', xacro_file, ' params:=',
                 LaunchConfiguration('params')]), value_type=str)
    sim_time = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument(
            'start_zone', default_value='2', choices=['1', '2'],
            description='Red Start/Retry Zone: 1 = corner, 2 = inner'),
        DeclareLaunchArgument(
            'yaw', default_value=str(math.pi / 2),
            description='Start heading in radians; pi/2 faces the field'),
        DeclareLaunchArgument(
            'params', default_value=PathJoinSubstitution(
                [FindPackageShare('symbiote_description'), 'config',
                 'br_params.yaml']),
            description='Robot parameter file'),
        DeclareLaunchArgument(
            'rviz', default_value='true', description='Open RViz'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([here, 'launch', 'arena.launch.py']))),
        Node(package='robot_state_publisher',
             executable='robot_state_publisher', output='screen',
             parameters=[sim_time, {'robot_description': description}]),
        OpaqueFunction(function=spawn_robot),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             output='screen',
             parameters=[sim_time, {'config_file': PathJoinSubstitution(
                 [here, 'config', 'br_bridge.yaml'])}]),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', PathJoinSubstitution(
                 [here, 'rviz', 'br_sim.rviz'])],
             parameters=[sim_time],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
