"""
Starts the project's own nodes (mission state, movement, vision, planner, camera) plus mapping + navigation.

Launch arguments:
    backend:=gazebo|go2        where movement commands go (simulator or real robot)
    network_interface:=eth0    network interface of the real robot (backend:=go2 only)

The simulator is NOT started here - start it first, with static_map_to_odom:=false.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    launch_directory = os.path.join(get_package_share_directory("goto"), "launch")

    # slam_toolbox (2D map) + Nav2
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_directory, "navigation.launch.py"))
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("backend", default_value="gazebo", description="Movement backend: gazebo or go2"),
            DeclareLaunchArgument(
                "network_interface",
                default_value="eth0",
                description="Network interface of the real robot (backend:=go2 only)",
            ),
            navigation_launch,
            # Single source of truth for the mission state - the other nodes follow it
            Node(
                package="goto",
                executable="state_node",
                name="mission_state",
                output="screen",
            ),
            Node(
                package="goto",
                executable="movement_node",
                name="movement",
                output="screen",
                parameters=[
                    {
                        "backend": LaunchConfiguration("backend"),
                        "network_interface": LaunchConfiguration("network_interface"),
                    }
                ],
            ),
            Node(
                package="goto",
                executable="vision_node",
                name="vision",
                output="screen",
            ),
            Node(
                package="goto",
                executable="planner_node",
                name="planner",
                output="screen",
            ),
            Node(
                package="goto",
                executable="web_server_node",
                name="camera",
                output="screen",
            ),
            Node(
                package="goto",
                executable="hotspot_node",
                name="hotspot",
                output="screen",
            ),
            Node(
                package="image_transport",
                executable="republish",
                name="image_republisher",
                arguments=["raw", "compressed"],
                remappings=[
                    ("in", "/rgb_image"),
                    ("out/compressed", "/rgb_image/compressed"),
                ],
                output="screen",
            ),
        ]
    )
