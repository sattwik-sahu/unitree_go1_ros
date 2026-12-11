cmake_minimum_required(VERSION 3.8)
project(go1_driver)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Threads REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# ---- Unitree legged SDK (prebuilt, installed in the image at $UNITREE_SDK_DIR) ----
if(NOT DEFINED ENV{UNITREE_SDK_DIR})
  message(FATAL_ERROR "UNITREE_SDK_DIR is not set - are you building inside the container?")
endif()
set(UNITREE_SDK_DIR $ENV{UNITREE_SDK_DIR})

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(UNITREE_ARCH arm64)
else()
  set(UNITREE_ARCH amd64)
endif()

add_library(unitree_legged_sdk STATIC IMPORTED)
set_target_properties(unitree_legged_sdk PROPERTIES
  IMPORTED_LOCATION "${UNITREE_SDK_DIR}/lib/cpp/${UNITREE_ARCH}/libunitree_legged_sdk.a"
  INTERFACE_INCLUDE_DIRECTORIES "${UNITREE_SDK_DIR}/include"
  INTERFACE_LINK_LIBRARIES Threads::Threads)

# ---- Nodes ----
add_executable(high_level_node src/high_level_node.cpp)
target_compile_features(high_level_node PUBLIC cxx_std_17)
target_include_directories(high_level_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(high_level_node
  unitree_legged_sdk
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS})

install(TARGETS high_level_node DESTINATION lib/${PROJECT_NAME})

# ---- Low-level ros2_control hardware plugin ----
add_library(go1_low_level_hardware SHARED src/go1_low_level_hardware.cpp)
target_compile_features(go1_low_level_hardware PUBLIC cxx_std_17)
target_include_directories(go1_low_level_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(go1_low_level_hardware PUBLIC
  unitree_legged_sdk
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle)

pluginlib_export_plugin_description_file(hardware_interface go1_driver_plugins.xml)

install(TARGETS go1_low_level_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

ament_package()