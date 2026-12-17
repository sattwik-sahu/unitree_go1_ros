cmake_minimum_required(VERSION 3.8)
project(go1_isaac_deploy)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/policy DESTINATION lib/${PROJECT_NAME})

ament_package()
