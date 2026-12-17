cmake_minimum_required(VERSION 3.8)
project(go1_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/stand scripts/mock_high_level DESTINATION lib/${PROJECT_NAME})

ament_package()
