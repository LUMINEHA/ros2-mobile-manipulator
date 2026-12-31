"""Everything in one command: Gazebo, the robot, its controllers and the pick-up mission."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = PathJoinSubstitution([FindPackageShare('velora_bringup'), 'launch', 'velora.launch.py'])
    settings = PathJoinSubstitution([FindPackageShare('velora_mission'), 'config', 'mission.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='false', description='Open RViz2 as well'),
        DeclareLaunchArgument('start_delay', default_value='15.0',
                              description='Seconds to wait first, so that you can see the start'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup),
            launch_arguments={'gui': LaunchConfiguration('gui'),
                              'rviz': LaunchConfiguration('rviz')}.items()),
        # The mission waits by itself until the controllers are ready
        Node(package='velora_mission', executable='mission.py', output='screen',
             parameters=[settings, {'use_sim_time': True, 'start_delay': ParameterValue(
                 LaunchConfiguration('start_delay'), value_type=float)}]),
    ])
