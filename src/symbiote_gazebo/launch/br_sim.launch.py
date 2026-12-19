"""Start the arena with the Builder Robot, the ROS bridge, controller and RViz."""

import math
import os
import shutil
import subprocess
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from symbiote_gazebo.robot_world import world_with_robot

# Centres of the two red Start/Retry Zones (Appendix Fig 3.2a, mirrored).
# 1 is the corner zone, 2 the zone nearer the centre line.
RED_START_ZONES = {'1': (-5.15, -5.15), '2': (-4.35, -5.15)}


def start(context):
    """Start everything that depends on the robot or where it starts."""
    share = FindPackageShare('symbiote_gazebo').perform(context)
    x, y = RED_START_ZONES[LaunchConfiguration('start_zone').perform(context)]
    yaw = float(LaunchConfiguration('yaw').perform(context))
    urdf = Command([
        'xacro ', FindPackageShare('symbiote_description'),
        '/urdf/br.urdf.xacro params:=', LaunchConfiguration('params'),
    ]).perform(context)

    # The robot is part of the world file, so that Gazebo's reset keeps it.
    folder = tempfile.mkdtemp(prefix='symbiote_world_')
    world = os.path.join(folder, 'robocon2027_br.sdf')
    with open(world, 'w') as file:
        file.write(world_with_robot(
            os.path.join(share, 'worlds', 'robocon2027.sdf'), urdf, 'br',
            (x, y, 0, 0, 0, yaw)))

    def clean_up(*_):
        # Stopping the launch only stops gz's wrapper script. Without this, the
        # simulator itself could keep running unseen and disturb the next launch.
        # The folder name is unique, so no other simulation is touched.
        subprocess.run(['pkill', '-TERM', '-f', folder], check=False)
        shutil.rmtree(folder, ignore_errors=True)

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=clean_up)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, 'launch', 'arena.launch.py')),
            launch_arguments={'world': world}.items()),
        Node(package='robot_state_publisher',
             executable='robot_state_publisher', output='screen',
             parameters=[{'use_sim_time': True, 'robot_description': urdf}]),
        Node(package='symbiote_teleop', executable='controller',
             output='screen',
             parameters=[{'start_x': x, 'start_y': y, 'start_yaw': yaw}],
             condition=IfCondition(LaunchConfiguration('controller'))),
        Node(package='joy', executable='game_controller_node', output='log',
             condition=IfCondition(LaunchConfiguration('controller'))),
    ]


def generate_launch_description():
    """Arena, robot, bridge, controller and RViz."""
    here = FindPackageShare('symbiote_gazebo')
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
            'controller', default_value='true',
            description='Open the controller window'),
        DeclareLaunchArgument(
            'rviz', default_value='false', description='Open RViz'),
        OpaqueFunction(function=start),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             output='screen',
             parameters=[sim_time, {'config_file': PathJoinSubstitution(
                 [here, 'config', 'br_bridge.yaml'])}]),
        Node(package='symbiote_behavior', executable='skills', output='screen'),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', PathJoinSubstitution(
                 [here, 'rviz', 'br_sim.rviz'])],
             parameters=[sim_time],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
