
cmake_minimum_required(VERSION 3.20)

project(robot_navigation_ros)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# 原项目根目录
get_filename_component(
    PROJECT_ROOT
    "${CMAKE_CURRENT_SOURCE_DIR}/../../.."
    ABSOLUTE
)

# ==================================================
# 1. 原有 C++ 路径规划核心库
# ==================================================

add_library(robot_navigation_core
    ${PROJECT_ROOT}/src/GridMap.cpp
    ${PROJECT_ROOT}/src/DijkstraPlanner.cpp
    ${PROJECT_ROOT}/src/AStarPlanner.cpp
    ${PROJECT_ROOT}/src/ObstacleInflator.cpp
    ${PROJECT_ROOT}/src/WarehouseMapFactory.cpp
)

target_include_directories(robot_navigation_core
    PUBLIC
        ${PROJECT_ROOT}/include
)

target_compile_options(robot_navigation_core PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

# ==================================================
# 2. 仓库地图发布节点
# ==================================================

add_executable(warehouse_map_node
    src/warehouse_map_node.cpp
)

target_link_libraries(warehouse_map_node
    PRIVATE
        robot_navigation_core
        rclcpp::rclcpp
        nav_msgs::nav_msgs__rosidl_typesupport_cpp
)

# ==================================================
# 3. 全局路径规划节点
# ==================================================

add_executable(global_planner_node
    src/global_planner_node.cpp
)

target_link_libraries(global_planner_node
    PRIVATE
        robot_navigation_core
        rclcpp::rclcpp
        nav_msgs::nav_msgs__rosidl_typesupport_cpp
        geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
)

# ==================================================
# 4. 安装可执行文件
# ==================================================

install(TARGETS
    warehouse_map_node
    global_planner_node
    DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
    launch
    config
    DESTINATION share/${PROJECT_NAME}
)

ament_package()
