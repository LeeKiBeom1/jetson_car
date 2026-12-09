cmake_minimum_required(VERSION 3.16)
project(stm32_bridge)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(serial_bridge src/serial_bridge.cpp)
target_compile_features(serial_bridge PRIVATE cxx_std_17)
target_compile_options(serial_bridge PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(serial_bridge rclcpp std_msgs)

add_executable(keyboard_relay src/keyboard_relay.cpp)
target_compile_features(keyboard_relay PRIVATE cxx_std_17)
target_compile_options(keyboard_relay PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(keyboard_relay rclcpp std_msgs)

install(TARGETS serial_bridge keyboard_relay DESTINATION lib/${PROJECT_NAME})
ament_package()
