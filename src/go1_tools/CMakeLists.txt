cmake_minimum_required(VERSION 3.8)
project(go1_tools)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/keyboard_teleop DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch foxglove DESTINATION share/${PROJECT_NAME})

ament_package()
