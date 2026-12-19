"""Open the ABU Robocon 2027 arena in Gazebo (gz sim)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start gz sim with the arena world."""
    world = PathJoinSubstitution(
        [FindPackageShare('symbiote_gazebo'), 'worlds', 'robocon2027.sdf'])
    gz_launch = PathJoinSubstitution(
        [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
    return LaunchDescription([
        DeclareLaunchArgument(
            'gz_options', default_value='-r',
            description='gz sim flags: "-r" runs at once, "-r -s" = no GUI'),
        DeclareLaunchArgument(
            'world', default_value=world, description='World file to open'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={
                'gz_args': [LaunchConfiguration('gz_options'), ' ',
                            LaunchConfiguration('world')],
                'on_exit_shutdown': 'true',
            }.items()),
    ])
