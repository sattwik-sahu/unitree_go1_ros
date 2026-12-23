cmake_minimum_required(VERSION 3.8)
project(go1_cameras)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GSTREAMER REQUIRED IMPORTED_TARGET
  gstreamer-1.0 gstreamer-app-1.0 gstreamer-video-1.0)
pkg_check_modules(TURBOJPEG REQUIRED IMPORTED_TARGET libturbojpeg)

add_executable(camera_node src/camera_node.cpp)
target_compile_features(camera_node PUBLIC cxx_std_17)
target_link_libraries(camera_node
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  PkgConfig::GSTREAMER
  PkgConfig::TURBOJPEG)

install(TARGETS camera_node DESTINATION lib/${PROJECT_NAME})
# Also runnable here with --fake, to try everything without a robot
install(PROGRAMS internal/go1_camera_agent.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_cameras test/test_cameras.py TIMEOUT 120)
endif()

ament_package()
