"""Milestone 3: start Gazebo Fortress and spawn VELORA. gui:=false runs without a window."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = PathJoinSubstitution([FindPackageShare('velora_gazebo'), 'worlds', LaunchConfiguration('world')])
    # config/gui.config selects the 'ogre' engine: 'ogre2' shows an empty view in VMware
    gui_config = PathJoinSubstitution([FindPackageShare('velora_gazebo'), 'config', 'gui.config'])
    controllers = PathJoinSubstitution(
        [FindPackageShare('velora_control'), 'config', 'controllers.yaml'])
    urdf = Command([
        'xacro ',
        PathJoinSubstitution([FindPackageShare('velora_description'), 'urdf', 'velora.urdf.xacro']),
        ' use_sim:=true controllers_file:=', controllers])
    server_only = PythonExpression(
        ["'' if '", LaunchConfiguration('gui'), "'.lower() == 'true' else '-s '"])

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='forest_world.sdf',
                              description='forest_world.sdf, or velora_world.sdf for the plain test area'),
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': ['-r -v 2 ', server_only,
                                          '--gui-config ', gui_config, ' ', world]}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str),
                          'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'velora', '-topic', 'robot_description', '-z', '0.005']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                        '/ground_truth/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                        '/ground_truth/object@nav_msgs/msg/Odometry[ignition.msgs.Odometry']),
    ])
