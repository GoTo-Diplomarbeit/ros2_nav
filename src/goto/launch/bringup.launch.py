"""
Starts the project's own nodes (mission state, movement, vision, planner, camera) plus mapping + navigation.

Launch arguments:
    backend:=gazebo|go2        where movement commands go (simulator or real robot)
    network_interface:=eth0    network interface of the real robot (backend:=go2 only)
    slam:=slam_toolbox|rtabmap which SLAM to use (default slam_toolbox):
                                 slam_toolbox -> navigation.launch.py (2D map)
                                 rtabmap      -> navigation_rtabmap.launch.py (3D + 2D map)
    hotspot:=true|false        enable or disable hotspot startup (default false)

The simulator is NOT started here - start it first, with static_map_to_odom:=false.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    launch_directory = os.path.join(get_package_share_directory("goto"), "launch")

    # -- Launch descriptions
    # Exactly ONE of these may run: both slam_toolbox and RTAB-Map publish the
    # map -> odom transform, and a frame with two publishers breaks TF.
    slam_backend = LaunchConfiguration("slam")

    slam_toolbox_navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_directory, "navigation.launch.py")),
        condition=IfCondition(PythonExpression(["'", slam_backend, "' == 'slam_toolbox'"])),
    )

    rtabmap_navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_directory, "navigation_rtabmap.launch.py")),
        condition=IfCondition(PythonExpression(["'", slam_backend, "' == 'rtabmap'"])),
    )

    # -- Launch arguments
    movement_backend = DeclareLaunchArgument(
        name="backend", default_value="gazebo", description="Movement backend: gazebo or go2"
    )

    slam = DeclareLaunchArgument(
        name="slam",
        default_value="slam_toolbox",
        description="SLAM backend: slam_toolbox (2D map) or rtabmap (3D map + 2D grid)",
    )

    network_interface = DeclareLaunchArgument(
        name="network_interface",
        default_value="eth0",
        description="Network interface of the real robot (backend:=go2 only)",
    )

    hotspot = DeclareLaunchArgument(
        name="hotspot",
        default_value="false",
        choices=["true", "false"],
        description="Start the hotspot when true",
    )
    hotspot_enabled = IfCondition(LaunchConfiguration("hotspot"))

    # -- Nodes
    state_node = Node(
        package="goto",
        executable="state_node",
        name="mission_state",
        output="screen",
    )

    movement_node = Node(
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
    )

    vision_node = Node(
        package="goto",
        executable="vision_node",
        name="vision",
        output="screen",
    )

    planner_node = Node(
        package="goto",
        executable="planner_node",
        name="planner",
        output="screen",
    )

    web_server_node = Node(
        package="goto",
        executable="web_server_node",
        name="camera",
        output="screen",
    )

    hotspot_node = Node(
        package="goto",
        executable="hotspot_node",
        name="hotspot",
        output="screen",
        condition=hotspot_enabled,
    )

    startup_node = Node(
        package="goto",
        executable="startup_node",
        name="startup",
        output="screen",
        condition=hotspot_enabled,
    )

    # -- Publisher
    image_transport_publisher = Node(
        package="image_transport",
        executable="republish",
        name="image_republisher",
        arguments=["raw", "compressed"],
        remappings=[
            ("in", "/rgb_image"),
            ("out/compressed", "/rgb_image/compressed"),
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            # -- Launch arguments
            movement_backend,
            slam,
            network_interface,
            hotspot,
            # -- Launch descriptions
            slam_toolbox_navigation_launch,
            rtabmap_navigation_launch,
            # -- Nodes
            state_node,
            movement_node,
            vision_node,
            planner_node,
            web_server_node,
            hotspot_node,
            startup_node,
            # -- Publisher
            image_transport_publisher,
        ]
    )
