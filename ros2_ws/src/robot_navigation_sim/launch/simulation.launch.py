
from pathlib import Path
import shutil

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    SetEnvironmentVariable
)

from launch.conditions import (
    IfCondition,
    UnlessCondition
)

from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    root = Path(
        get_package_share_directory(
            "robot_navigation_sim"
        )
    )

    world = str(root / "worlds/warehouse.sdf")

    bridge = str(root / "config/bridge.yaml")

    gui = LaunchConfiguration("gui")

    gz = shutil.which("gz") or (
        "/opt/ros/lyrical/opt/"
        "gz_tools_vendor/bin/gz"
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            "gui", default_value="false"
        ),

        # 隔离其他 Gazebo 仿真进程
        SetEnvironmentVariable(
            "GZ_PARTITION", "industrial_amr_46"
        ),

        # 有界面的物理仿真
        ExecuteProcess(
            cmd=[gz, "sim", "-r", "-v", "3", world],
            condition=IfCondition(gui),
            output="screen"
        ),

        # 无 GUI 的物理仿真
        ExecuteProcess(
            cmd=[
                gz, "sim", "-s", "-r",
                "-v", "3", world
            ],
            condition=UnlessCondition(gui),
            output="screen"
        ),

        # ROS2 与 Gazebo 通信
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="amr_bridge",
            parameters=[{
                "config_file": bridge
            }],
            output="screen"
        ),

        # 雷达相对于后轴参考点的安装位置
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="lidar_static_tf",

            arguments=[
                "--x", "0.285",
                "--y", "0",
                "--z", "0.45",
                "--yaw", "0",
                "--pitch", "0",
                "--roll", "0",
                "--frame-id", "base_link",
                "--child-frame-id", "base_scan"
            ],

            output="screen"
        )
    ])
