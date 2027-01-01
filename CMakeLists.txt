cmake_minimum_required(VERSION 3.8)
project(wrs2025_drone_template)

find_package(ament_cmake REQUIRED)
find_package(choreonoid REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

set(CMAKE_CXX_STANDARD ${CHOREONOID_CXX_STANDARD})

add_subdirectory(controller)

install(DIRECTORY model project DESTINATION share/${PROJECT_NAME})

ament_package()
