
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    package_dir = get_package_share_directory(
        'robot_navigation_ros'
    )

    params_file = os.path.join(
        package_dir,
        'config',
        'nav2_planner.yaml'
    )

    return LaunchDescription([

        # 1. 发布已有仓库地图
        Node(
            package='robot_navigation_ros',
            executable='warehouse_map_node',
            name='warehouse_map_node',
            output='screen'
        ),

        # 2. 暂时用静态 TF 模拟机器人初始位置
        # 对应原项目起点 GridPoint{60, 8}
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_base_link',
            arguments=[
                '--x', '0.85',
                '--y', '6.05',
                '--z', '0.0',
                '--yaw', '0.0',
                '--pitch', '0.0',
                '--roll', '0.0',
                '--frame-id', 'map',
                '--child-frame-id', 'base_link'
            ],
            output='screen'
        ),

        # 3. 启动 Nav2 Planner Server
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[params_file]
        ),

        # 4. 管理 Planner Server 生命周期
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_planner',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': ['planner_server']
            }]
        )
    ])
