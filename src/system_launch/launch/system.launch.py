# -*- coding: utf-8 -*-
"""모든 노드를 함께 실행."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    mock_mode = LaunchConfiguration("mock_mode")
    hi6_host = LaunchConfiguration("hi6_host")
    hi6_port = LaunchConfiguration("hi6_port")
    plc_host = LaunchConfiguration("plc_host")
    plc_port = LaunchConfiguration("plc_port")

    return LaunchDescription([
        DeclareLaunchArgument("mock_mode", default_value="true"),
        DeclareLaunchArgument("hi6_host", default_value="192.168.1.150"),
        DeclareLaunchArgument("hi6_port", default_value="8888"),
        DeclareLaunchArgument("plc_host", default_value="192.168.1.100"),
        DeclareLaunchArgument("plc_port", default_value="5007"),

        Node(
            package="api_server", executable="api_server",
            name="api_server", output="screen",
        ),
        Node(
            package="control_plane", executable="control_plane",
            name="control_plane", output="screen",
        ),
        Node(
            package="robot_api", executable="robot_api",
            name="robot_api", output="screen",
            parameters=[{
                "mock_mode": mock_mode,
                "hi6_host": hi6_host,
                "hi6_port": hi6_port,
                "poll_period_sec": 0.1,
            }],
        ),
        Node(
            package="plc_api", executable="plc_api",
            name="plc_api", output="screen",
            parameters=[{
                "mock_mode": mock_mode,
                "plc_host": plc_host,
                "plc_port": plc_port,
            }],
        ),
        Node(
            package="camera_node", executable="camera_node",
            name="camera_node", output="screen",
            parameters=[{
                "mock_mode": mock_mode,
                "mock_image_path": "/tmp/mock_frame.jpg",
            }],
        ),
        Node(
            package="vision_node", executable="vision_node",
            name="vision_node", output="screen",
            parameters=[{
                "mock_mode": mock_mode,
                "mock_object_count": 3,
            }],
        ),
        Node(
            package="logger_node", executable="logger_node",
            name="logger_node", output="screen",
            parameters=[{
                "db_path": "/data/cycle_logs.db",
            }],
        ),
    ])
