"""Activate all the controllers. Needs a running simulation."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', 'diff_drive_controller', 'arm_controller',
                        'wings_controller', 'gripper_controller',
                        '--controller-manager', '/controller_manager',
                        '--controller-manager-timeout', '60']),
    ])
