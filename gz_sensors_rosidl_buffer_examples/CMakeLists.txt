cmake_minimum_required(VERSION 3.22)  # C++20, also for CUDA
project(gz_sensors_rosidl_buffer_examples NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The ROS 2 linters (ament_lint_common): here copyright, lint_cmake, xmllint, and flake8
  # and pep257 for the launch file (no C++ in this package).
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
