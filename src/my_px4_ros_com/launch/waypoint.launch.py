"""
Launch both waypoint_controller and waypoint_publisher together.

Usage:
  ros2 launch my_px4_ros_com waypoint.launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='my_px4_ros_com',
            executable='waypoint_controller',
            name='waypoint_controller',
            output='screen',
        ),
        Node(
            package='my_px4_ros_com',
            executable='waypoint_publisher',
            name='waypoint_publisher',
            output='screen',
            parameters=[{
                'controller_service': '/waypoint_controller/submit_waypoints',
            }],
        ),
    ])
