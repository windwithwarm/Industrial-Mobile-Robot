
from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():

    root = Path(
        get_package_share_directory(
            "robot_navigation_sim"
        )
    )

    params = str(
        root / "config/live_navigation.yaml"
    )

    return LaunchDescription([

        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            parameters=[params],
            output="screen"
        ),

        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_live",
            parameters=[{
                "use_sim_time": True,
                "autostart": True,
                "node_names": ["planner_server"]
            }],
            output="screen"
        )
    ])
