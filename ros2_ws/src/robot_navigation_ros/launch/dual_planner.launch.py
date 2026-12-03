
import os

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    package_dir = get_package_share_directory(
        "robot_navigation_ros"
    )

    params_file = os.path.join(
        package_dir,
        "config",
        "dual_planner.yaml"
    )

    return LaunchDescription([

        # 1. 原始仓库地图
        Node(
            package="robot_navigation_ros",
            executable="warehouse_map_node",
            name="warehouse_map_node",
            output="screen",
            parameters=[{
                "inflation_radius_cells": 0
            }]
        ),

        # 2. 临时机器人位姿
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="map_to_base_link",
            arguments=[
                "--x", "2.0",
                "--y", "3.2",
                "--z", "0.0",
                "--yaw", "0.0",
                "--pitch", "0.0",
                "--roll", "0.0",
                "--frame-id", "map",
                "--child-frame-id", "base_link"
            ],
            output="screen"
        ),

        # 3. 双规划器服务器
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            parameters=[params_file],
            output="screen"
        ),

        # 4. 生命周期管理器
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_planner",
            parameters=[{
                "autostart": True,
                "node_names": ["planner_server"]
            }],
            output="screen"
        )
    ])
