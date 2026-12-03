cmake_minimum_required(VERSION 3.20)
project(robot_navigation_nav2)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_ros_common REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

get_filename_component(
  PROJECT_ROOT
  "${CMAKE_CURRENT_SOURCE_DIR}/../../.."
  ABSOLUTE
)

add_library(astar_global_planner SHARED
  src/astar_global_planner.cpp
  ${PROJECT_ROOT}/src/GridMap.cpp
  ${PROJECT_ROOT}/src/AStarPlanner.cpp
)

target_include_directories(astar_global_planner
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${PROJECT_ROOT}/include>
    $<INSTALL_INTERFACE:include>
    ${pluginlib_INCLUDE_DIRS}
    ${rclcpp_INCLUDE_DIRS}
    ${nav2_core_INCLUDE_DIRS}
    ${nav2_costmap_2d_INCLUDE_DIRS}
    ${nav2_ros_common_INCLUDE_DIRS}
    ${nav_msgs_INCLUDE_DIRS}
    ${geometry_msgs_INCLUDE_DIRS}
)

target_link_libraries(astar_global_planner
  PUBLIC
    ${pluginlib_LIBRARIES}
    ${rclcpp_LIBRARIES}
    ${nav2_core_LIBRARIES}
    ${nav2_costmap_2d_LIBRARIES}
    ${nav2_ros_common_LIBRARIES}
    ${nav_msgs_LIBRARIES}
    ${geometry_msgs_LIBRARIES}
)

target_compile_options(astar_global_planner PRIVATE
  -Wall
  -Wextra
  -Wpedantic
)

pluginlib_export_plugin_description_file(
  nav2_core
  global_planner_plugin.xml
)

install(
  TARGETS astar_global_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(astar_global_planner)
ament_export_dependencies(
  pluginlib
  rclcpp
  nav2_core
  nav2_costmap_2d
  nav2_ros_common
  nav_msgs
  geometry_msgs
)
target_sources(astar_global_planner PRIVATE
    src/hybrid_global_planner.cpp
    ${PROJECT_ROOT}/src/HybridAStarPlanner.cpp
    ${PROJECT_ROOT}/src/HybridMotion.cpp
    ${PROJECT_ROOT}/src/HybridSearch.cpp
)

ament_package()
