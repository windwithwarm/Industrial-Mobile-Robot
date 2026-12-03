cmake_minimum_required(VERSION 3.16)

project(robot_navigation_sim)

find_package(ament_cmake REQUIRED)

install(
    DIRECTORY
        worlds
        config
        launch
    DESTINATION share/${PROJECT_NAME}
)

ament_package()