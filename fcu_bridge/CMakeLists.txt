cmake_minimum_required(VERSION 3.16)
project(fcu_bridge)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
    "srv/SetSource.srv"
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_library(conversion STATIC
    src/conversion.cpp
)
target_include_directories(conversion PUBLIC
    include
)
ament_target_dependencies(conversion PUBLIC
    rclcpp
    geometry_msgs
    nav_msgs
    trajectory_msgs
    mavros_msgs
    quadrotor_msgs
    std_msgs
)

add_executable(bridge
    src/bridge.cpp
)
target_link_libraries(bridge
    conversion
    ${cpp_typesupport_target}
)
ament_target_dependencies(bridge
    sensor_msgs
)

install(TARGETS
    bridge
    DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY
    launch
    config
    DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
