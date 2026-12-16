cmake_minimum_required(VERSION 3.16)
project(gz_sensors_rosidl_buffer_examples NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds launch rviz DESTINATION share/${PROJECT_NAME})

ament_package()
