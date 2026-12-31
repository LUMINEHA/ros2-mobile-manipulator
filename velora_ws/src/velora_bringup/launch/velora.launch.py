"""Start everything built so far: Gazebo, the robot, its controllers and optionally RViz2."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include(package, name, **arguments):
    path = PathJoinSubstitution([FindPackageShare(package), 'launch', name])
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=arguments.items())


def generate_launch_description():
    rviz_config = PathJoinSubstitution(
        [FindPackageShare('velora_description'), 'rviz', 'velora.rviz'])
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='false', description='Open RViz2 as well'),
        include('velora_gazebo', 'simulation.launch.py', gui=LaunchConfiguration('gui')),
        include('velora_control', 'controllers.launch.py'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', rviz_config, '-f', 'odom'],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
