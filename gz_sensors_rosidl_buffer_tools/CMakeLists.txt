cmake_minimum_required(VERSION 3.22)  # C++20, also for CUDA
project(gz_sensors_rosidl_buffer_tools LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)

add_library(${PROJECT_NAME}-probe SHARED src/probe.cpp)
target_link_libraries(${PROJECT_NAME}-probe gz-sim::gz-sim gz-plugin::register)

install(TARGETS ${PROJECT_NAME}-probe LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_probe test/test_probe.cpp TIMEOUT 120)
  target_link_libraries(test_probe gz-sim::gz-sim)
  target_compile_definitions(test_probe PRIVATE
    PROBE_DIR="$<TARGET_FILE_DIR:${PROJECT_NAME}-probe>")
  add_dependencies(test_probe ${PROJECT_NAME}-probe)

  # The ROS 2 linters (ament_lint_common): copyright, cpplint, uncrustify, lint_cmake,
  # xmllint (and cppcheck, which ament_lint_auto no longer runs by default). cpplint and
  # uncrustify check 100-column lines, their default (ament_code_style.cfg, code_width).
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")
ament_package()
