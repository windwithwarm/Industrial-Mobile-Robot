
cmake_minimum_required(VERSION 3.20)

project(IndustrialMobileRobot
    VERSION 1.0
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 创建 GridMap 库
add_library(grid_map
    src/GridMap.cpp
    src/DijkstraPlanner.cpp
    src/AStarPlanner.cpp
    src/ObstacleInflator.cpp
    src/WarehouseMapFactory.cpp
)


target_include_directories(grid_map
    PUBLIC
        ${PROJECT_SOURCE_DIR}/include
)

target_compile_options(grid_map PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

# 主程序
add_executable(robot_navigation
    src/main.cpp
)

target_link_libraries(robot_navigation
    PRIVATE grid_map
)

# 测试程序
enable_testing()

add_executable(test_grid_map
    tests/test_grid_map.cpp
)

target_link_libraries(test_grid_map
    PRIVATE grid_map
)

add_test(
    NAME GridMapTest
    COMMAND test_grid_map
)

add_executable(test_dijkstra
    tests/test_dijkstra.cpp
)

target_link_libraries(test_dijkstra
    PRIVATE grid_map
)

add_test(
    NAME DijkstraTest
    COMMAND test_dijkstra
)

add_executable(test_astar
    tests/test_astar.cpp
)

target_link_libraries(test_astar
    PRIVATE grid_map
)

add_test(
    NAME AStarTest
    COMMAND test_astar
)

# Visualization data exporter
add_executable(export_visualization
    src/export_visualization.cpp
)

target_link_libraries(export_visualization PRIVATE grid_map)

add_executable(robot_benchmark
    src/benchmark.cpp
)

target_link_libraries(robot_benchmark PRIVATE grid_map)

add_executable(test_obstacle_inflator
    tests/test_obstacle_inflator.cpp
)

target_link_libraries(
    test_obstacle_inflator PRIVATE grid_map
)

add_test(
    NAME ObstacleInflatorTest
    COMMAND test_obstacle_inflator
)

add_executable(test_warehouse_map
    tests/test_warehouse_map.cpp
)

target_link_libraries(test_warehouse_map PRIVATE grid_map)

add_test(
    NAME WarehouseMapTest
    COMMAND test_warehouse_map
)