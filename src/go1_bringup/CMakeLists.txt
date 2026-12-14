cmake_minimum_required(VERSION 3.8)
project(go1_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/stand DESTINATION lib/${PROJECT_NAME})

ament_package()
