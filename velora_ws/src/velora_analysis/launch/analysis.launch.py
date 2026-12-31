"""The mission, recorded: the graphs are saved in ~/velora_results when it ends."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mission = PathJoinSubstitution([FindPackageShare('velora_mission'), 'launch', 'mission.launch.py'])
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('start_delay', default_value='15.0', description='Seconds to wait first'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(mission),
                                 launch_arguments={'gui': LaunchConfiguration('gui'),
                                                   'start_delay': LaunchConfiguration('start_delay')}.items()),
        Node(package='velora_analysis', executable='mission_report.py', output='screen'),
    ])
