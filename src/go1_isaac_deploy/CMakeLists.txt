cmake_minimum_required(VERSION 3.8)
project(go1_isaac_deploy)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/policy scripts/cmd_vel_guard DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_flake8()
  ament_add_pytest_test(test_params test/test_params.py)
  ament_add_pytest_test(test_cmd_vel_guard test/test_cmd_vel_guard.py)
endif()

ament_package()
