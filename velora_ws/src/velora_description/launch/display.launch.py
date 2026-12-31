"""Milestone 2: show VELORA in RViz2 and move its joints with sliders."""
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('velora_description')
    urdf = Command(['xacro ', PathJoinSubstitution([share, 'urdf', 'velora.urdf.xacro'])])
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}]),
        # Start with the arm folded under the wings, as in Gazebo
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             parameters=[{'zeros.arm_shoulder_joint': -1.5708, 'zeros.arm_elbow_joint': 3.1416}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([share, 'rviz', 'velora.rviz'])]),
    ])
