from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            "algorithm",
            default_value="astar",
            description="Planning algorithm: astar or dijkstra"
        ),

        DeclareLaunchArgument(
            "resolution",
            default_value="0.1"
        ),

        DeclareLaunchArgument(
            "inflation_radius_cells",
            default_value="6"
        ),

        Node(
            package="robot_navigation_ros",
            executable="warehouse_map_node",
            name="warehouse_map_node",
            output="screen",
            parameters=[{
                "resolution": LaunchConfiguration("resolution"),
                "inflation_radius_cells":
                    LaunchConfiguration("inflation_radius_cells"),
                "map_topic": "/map"
            }]
        ),

        Node(
            package="robot_navigation_ros",
            executable="global_planner_node",
            name="global_planner_node",
            output="screen",
            parameters=[{
                "algorithm": LaunchConfiguration("algorithm"),
                "start_row": 60,
                "start_col": 8,
                "map_topic": "/map",
                "goal_topic": "/goal",
                "plan_topic": "/plan"
            }]
        )
    ])