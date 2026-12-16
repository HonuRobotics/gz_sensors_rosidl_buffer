cmake_minimum_required(VERSION 3.16)
project(gz_sensors_rosidl_buffer_tools LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)

add_library(${PROJECT_NAME}-probe SHARED src/probe.cpp)
target_link_libraries(${PROJECT_NAME}-probe gz-sim::gz-sim gz-plugin::register)

install(TARGETS ${PROJECT_NAME}-probe LIBRARY DESTINATION lib)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")
ament_package()
