cmake_minimum_required(VERSION 3.22)  # C++20, also for CUDA
project(gz_sensors_rosidl_buffer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# (CXX only: nvcc hands them to the host compiler for its generated code, which -Wpedantic
# rejects.)
add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wextra;-Wpedantic>")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_buffer REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_rendering_vendor REQUIRED)
find_package(gz-rendering REQUIRED)
# Ogre-next, for the textures of depth cameras and GPU lidars, from the pkg-config
# file gz_ogre_next_vendor installs in <prefix>/opt/gz_ogre_next_vendor/lib/pkgconfig.
# Not through gz-rendering-ogre2: linking it would stop gz-rendering loading it as a
# plugin.
find_package(gz_ogre_next_vendor REQUIRED)
get_filename_component(_ogre_prefix "${gz_ogre_next_vendor_DIR}/../../.." ABSOLUTE)
set(ENV{PKG_CONFIG_PATH}
  "${_ogre_prefix}/opt/gz_ogre_next_vendor/lib/pkgconfig:$ENV{PKG_CONFIG_PATH}")
find_package(PkgConfig REQUIRED)
pkg_check_modules(OGRE_NEXT REQUIRED IMPORTED_TARGET OGRE-Next)
# The compressed images: PNG (and JPEG without libturbojpeg) with OpenCV, as
# compressed_image_transport; JPEG from the RGB rows with libturbojpeg, if found.
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
pkg_check_modules(TURBOJPEG IMPORTED_TARGET libturbojpeg)
# The bounding box camera's boxes.
find_package(vision_msgs REQUIRED)
# The point clouds' <cloud>/cloudini (point_cloud_transport's cloudini format).
find_package(point_cloud_interfaces REQUIRED)
find_package(cloudini_lib REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register loader)
find_package(OpenGL REQUIRED COMPONENTS OpenGL EGL)
# Accelerator storage for the gpu mode, each optional. GZ_SENSORS_ROSIDL_BUFFER_WITH_CUDA=1
# or GZ_SENSORS_ROSIDL_BUFFER_WITH_QC=1 in the environment make that storage required, and
# make colcon build it first (the conditional dependencies of package.xml). Without them,
# each is used if found.
find_package(cuda_buffer QUIET)
find_package(qc_buffer QUIET)
if("$ENV{GZ_SENSORS_ROSIDL_BUFFER_WITH_CUDA}" STREQUAL "1" AND NOT cuda_buffer_FOUND)
  message(FATAL_ERROR "GZ_SENSORS_ROSIDL_BUFFER_WITH_CUDA=1 but cuda_buffer is not found: "
    "add ros2/rosidl_buffer_backends to the workspace (gz_sensors_rosidl_buffer.repos)")
endif()
if("$ENV{GZ_SENSORS_ROSIDL_BUFFER_WITH_QC}" STREQUAL "1" AND NOT qc_buffer_FOUND)
  message(FATAL_ERROR "GZ_SENSORS_ROSIDL_BUFFER_WITH_QC=1 but qc_buffer is not found: "
    "add ros2/rosidl_buffer_backends to the workspace (gz_sensors_rosidl_buffer.repos)")
endif()
# The qc storage needs qc_buffer's block mapping (get_block_mapping, get_block_identity),
# not yet in ros2/rosidl_buffer_backends main (ros2/rosidl_buffer_backends#50).
set(_qc_usable FALSE)
if(qc_buffer_FOUND)
  include(CheckCXXSourceCompiles)
  set(CMAKE_REQUIRED_LIBRARIES qc_buffer::qc_buffer)
  check_cxx_source_compiles("
#include \"qc_buffer/qc_buffer_api.hpp\"
int main() {
  auto mapping = &qc_buffer_backend::get_block_mapping;
  auto identity = &qc_buffer_backend::get_block_identity;
  return mapping == nullptr || identity == nullptr;
}
" GZ_SENSORS_ROSIDL_BUFFER_QC_HAS_BLOCK_MAPPING)
  unset(CMAKE_REQUIRED_LIBRARIES)
  if(GZ_SENSORS_ROSIDL_BUFFER_QC_HAS_BLOCK_MAPPING)
    set(_qc_usable TRUE)
  elseif("$ENV{GZ_SENSORS_ROSIDL_BUFFER_WITH_QC}" STREQUAL "1")
    message(FATAL_ERROR "this qc_buffer has no get_block_mapping/get_block_identity: the qc "
      "storage needs ros2/rosidl_buffer_backends#50")
  else()
    message(STATUS "qc_buffer found without get_block_mapping/get_block_identity "
      "(ros2/rosidl_buffer_backends#50): building without the qc storage")
  endif()
endif()
message(STATUS "gpu mode storages: cuda_buffer ${cuda_buffer_FOUND}, qc_buffer ${_qc_usable}")
if(NOT cuda_buffer_FOUND AND NOT _qc_usable)
  message(STATUS "no gpu mode storage: only the cpu mode is built. If cuda_buffer or "
    "qc_buffer are in this workspace, export GZ_SENSORS_ROSIDL_BUFFER_WITH_CUDA=1 or "
    "GZ_SENSORS_ROSIDL_BUFFER_WITH_QC=1 so that colcon builds them first, and rebuild")
endif()

if(cuda_buffer_FOUND)
  find_package(CUDAToolkit REQUIRED)
endif()
set(_cloudini_gpu FALSE)
add_subdirectory(src/compression)

# What a sensor is asked to be, apart so that its test links it without rendering.
add_library(${PROJECT_NAME}-config STATIC src/plugin/sensor_config.cpp)
set_target_properties(${PROJECT_NAME}-config PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}-config PUBLIC src)
target_link_libraries(${PROJECT_NAME}-config PUBLIC
  gz-rendering::gz-rendering rclcpp::rclcpp ${PROJECT_NAME}-compression)

add_library(${PROJECT_NAME}-system SHARED src/plugin/rosidl_buffer_sensors.cpp
  src/plugin/rosidl_buffer_sensors_discovery.cpp
  src/plugin/rosidl_buffer_sensors_setup.cpp
  src/plugin/rosidl_buffer_sensors_render.cpp
  src/plugin/rosidl_buffer_sensors_gpu.cpp
  src/rendering/gl_packer.cpp)
target_include_directories(${PROJECT_NAME}-system PRIVATE src)
target_link_libraries(${PROJECT_NAME}-system
  gz-sim::gz-sim gz-rendering::gz-rendering PkgConfig::OGRE_NEXT gz-plugin::register
  OpenGL::OpenGL OpenGL::EGL
  rclcpp::rclcpp rosidl_buffer::rosidl_buffer ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS} tf2_ros::tf2_ros ${vision_msgs_TARGETS} ${CMAKE_DL_LIBS}
  ${PROJECT_NAME}-compression ${PROJECT_NAME}-config)
if(cuda_buffer_FOUND)
  target_compile_definitions(${PROJECT_NAME}-system PRIVATE GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER)
  target_link_libraries(${PROJECT_NAME}-system cuda_buffer::cuda_buffer CUDA::cudart)
endif()
if(_qc_usable)
  target_compile_definitions(${PROJECT_NAME}-system PRIVATE GZ_SENSORS_ROSIDL_BUFFER_HAVE_QC_BUFFER)
  target_link_libraries(${PROJECT_NAME}-system qc_buffer::qc_buffer)
endif()

# When the system asks for frames and the SDF cameras' stereo baselines, apart so that
# their tests link them without Gazebo.
add_library(${PROJECT_NAME}-schedule STATIC src/plugin/render_schedule.cpp
  src/plugin/stereo_baselines.cpp src/plugin/publish_queue.cpp)
set_target_properties(${PROJECT_NAME}-schedule PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}-schedule PUBLIC src)
target_link_libraries(${PROJECT_NAME}-schedule PUBLIC ${PROJECT_NAME}-config)
target_link_libraries(${PROJECT_NAME}-system ${PROJECT_NAME}-schedule)

# Does `library` (gz-sim or gz-rendering) compile `source`, a feature only some of its
# versions have? Then the system is built with the definition `name`.
include(CheckCXXSourceCompiles)
function(check_gz_feature name library source)
  set(CMAKE_REQUIRED_LIBRARIES ${library})
  check_cxx_source_compiles("${source}" ${name})
  if(${name})
    target_compile_definitions(${PROJECT_NAME}-system PRIVATE ${name})
  endif()
endfunction()

# Has gz-sim its helpers for topic names in a model's namespace (gz-sim 11)? Without them
# (gz-sim 10, Jetty) topic_names.hpp resolves the names as Jetty does: no namespaces.
check_gz_feature(GZ_SENSORS_ROSIDL_BUFFER_HAVE_RESOLVED_TOPIC_NAME gz-sim::gz-sim "
#include <gz/sim/Util.hh>
int main() {gz::sim::TopicNameOptions o; return o.sdfElementName.size();}
")

# Does gz-sim let a system render on demand (gz-sim issue 4246, pull request 4405)?
check_gz_feature(GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER gz-sim::gz-sim "
#include <gz/sim/rendering/Events.hh>
int main() {return sizeof(gz::sim::events::OnDemandRender) == 0;}
")

# Has gz-rendering's depth camera a depth range of its own (gz-rendering pull request 1418,
# not in gz-rendering 10)? Without it an SDF <depth_camera><clip> is not applied.
check_gz_feature(GZ_SENSORS_ROSIDL_BUFFER_HAVE_DEPTH_CLIP gz-rendering::gz-rendering "
#include <gz/rendering/DepthCamera.hh>
int main() {gz::rendering::DepthCamera * c = nullptr; c->SetDepthFarClipPlane(1.0); return 0;}
")

# The gpu mode's check of its conversions against the CPU: what of it needs no GPU (a
# library of its own, which the tests link too).
add_library(${PROJECT_NAME}-check STATIC src/rendering/first_frame_check.cpp)
set_target_properties(${PROJECT_NAME}-check PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}-check PUBLIC src)
target_link_libraries(${PROJECT_NAME}-system ${PROJECT_NAME}-check)

install(TARGETS ${PROJECT_NAME}-system LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  # The ROS 2 linters (ament_lint_common): copyright, cpplint, uncrustify, lint_cmake,
  # xmllint (and cppcheck, which ament_lint_auto no longer runs by default). cpplint and
  # uncrustify check 100-column lines, their default (ament_code_style.cfg, code_width).
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_plugin test/test_plugin.cpp)
  target_link_libraries(test_plugin gz-plugin::loader gz-sim::gz-sim)
  target_compile_definitions(test_plugin PRIVATE
    PLUGIN_PATH="$<TARGET_FILE:${PROJECT_NAME}-system>")
  add_dependencies(test_plugin ${PROJECT_NAME}-system)
  # The system in a running simulation (a Gazebo server in the test, headless rendering),
  # from test/plugin/<name>.cpp or the source given (the same test built again: one server
  # per process).
  function(add_sensors_test name)
    set(source test/plugin/${name}.cpp)
    if(ARGC GREATER 1)
      set(source ${ARGV1})
    endif()
    ament_add_gtest(${name} ${source} TIMEOUT 300)
    target_include_directories(${name} PRIVATE test)
    target_link_libraries(${name} gz-sim::gz-sim rclcpp::rclcpp ${sensor_msgs_TARGETS})
    target_compile_definitions(${name} PRIVATE
      SYSTEM_PLUGIN_DIR="$<TARGET_FILE_DIR:${PROJECT_NAME}-system>")
    add_dependencies(${name} ${PROJECT_NAME}-system)
  endfunction()
  add_sensors_test(test_sensor_setup)
  add_sensors_test(test_sensor_removal)
  add_sensors_test(test_sensor_respawn)
  add_sensors_test(test_sensor_failure)
  add_sensors_test(test_sdf_sensors)
  target_link_libraries(test_sdf_sensors ${vision_msgs_TARGETS})
  add_sensors_test(test_own_context)
  add_sensors_test(test_plugin_configuration)
  add_sensors_test(test_sensor_options)
  target_link_libraries(test_sensor_options ${vision_msgs_TARGETS}
    ${point_cloud_interfaces_TARGETS})
  add_sensors_test(test_node_and_qos)
  add_sensors_test(test_default_qos)
  add_sensors_test(test_camera_info)
  # An SDF depth camera's <depth_camera><clip>, as Gazebo's sensor applies it.
  add_sensors_test(test_depth_clip)
  if(GZ_SENSORS_ROSIDL_BUFFER_HAVE_DEPTH_CLIP)
    target_compile_definitions(test_depth_clip PRIVATE GZ_SENSORS_ROSIDL_BUFFER_HAVE_DEPTH_CLIP)
  endif()
  add_sensors_test(test_visibility_mask)
  target_link_libraries(test_visibility_mask ${vision_msgs_TARGETS})
  # The render cameras' names, which other systems find them by.
  add_sensors_test(test_render_camera_names)
  target_link_libraries(test_render_camera_names gz-rendering::gz-rendering)
  # A sensor renders only while it has a subscriber; with <always_render>, always.
  add_sensors_test(test_render_when_subscribed)
  add_sensors_test(test_render_always test/plugin/test_render_when_subscribed.cpp)
  target_compile_definitions(test_render_always PRIVATE TEST_ALWAYS_RENDER)
  # With gz-sim's on demand rendering, the frames rendered: the sensors', not every step's.
  add_sensors_test(test_render_on_demand)
  if(GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER)
    target_compile_definitions(test_render_on_demand PRIVATE
      GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER)
  endif()
  # Every kind of sensor's messages, and in the gpu mode the cpu mode's data (a child run).
  find_package(tf2_msgs REQUIRED)
  add_sensors_test(test_sensor_outputs)
  target_include_directories(test_sensor_outputs PRIVATE src)
  target_link_libraries(test_sensor_outputs ${PROJECT_NAME}-check ${vision_msgs_TARGETS} ${tf2_msgs_TARGETS}
    ${point_cloud_interfaces_TARGETS} cloudini_lib::cloudini_lib opencv_core opencv_imgcodecs)
  # The gpu mode with the storage every build has (cpu: the conversions' result read back
  # to CPU memory), so that it is tested without an accelerator, on the OpenGL the tests
  # render with (a software one in the CI): the tests that take the mode, run again in it.
  foreach(_test test_sensor_outputs test_sdf_sensors test_sensor_options test_sensor_removal
      test_sensor_respawn test_sensor_failure test_depth_clip)
    ament_add_gtest_test(${_test} TEST_NAME ${_test}_gpu TIMEOUT 300
      ENV SENSORS_TEST_MODE=gpu SENSORS_TEST_STORAGE=cpu)
  endforeach()
  # The worker pool alone, with encoders and sinks of the test: threads and lifetimes.
  ament_add_gtest(test_compression_pool test/compression/test_compression_pool.cpp)
  target_link_libraries(test_compression_pool ${PROJECT_NAME}-compression)
  # The image encoders' messages, decoded by compressed_image_transport's subscriber if
  # image_transport is there (and the plugin installed: else that test is skipped).
  ament_add_gtest(test_compression test/compression/test_compression.cpp)
  target_include_directories(test_compression PRIVATE src test)
  target_link_libraries(test_compression ${PROJECT_NAME}-compression)
  if(cuda_buffer_FOUND)
    target_compile_definitions(test_compression PRIVATE GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER)
  endif()
  # The transports' libraries from apt can be out of step with the rest of an image's
  # Rolling (class_loader); each is used only if a program links with it.
  include(CheckCXXSourceCompiles)
  find_package(image_transport QUIET)
  if(image_transport_FOUND)
    set(CMAKE_REQUIRED_LIBRARIES image_transport::image_transport)
    check_cxx_source_compiles("#include <image_transport/image_transport.hpp>
int main() {return image_transport::getLoadableTransports().size() > 1000;}"
      GZ_SENSORS_ROSIDL_BUFFER_IMAGE_TRANSPORT_LINKS)
    unset(CMAKE_REQUIRED_LIBRARIES)
  endif()
  if(GZ_SENSORS_ROSIDL_BUFFER_IMAGE_TRANSPORT_LINKS)
    target_compile_definitions(test_compression PRIVATE HAVE_IMAGE_TRANSPORT)
    target_link_libraries(test_compression image_transport::image_transport)
  else()
    message(STATUS "image_transport not usable: compressed_image_transport's decoding is "
      "not tested")
  endif()
  ament_add_gtest(test_render_schedule test/plugin/test_render_schedule.cpp)
  target_link_libraries(test_render_schedule ${PROJECT_NAME}-schedule)
  ament_add_gtest(test_stereo_baselines test/plugin/test_stereo_baselines.cpp)
  target_link_libraries(test_stereo_baselines ${PROJECT_NAME}-schedule)
  ament_add_gtest(test_publish_queue test/plugin/test_publish_queue.cpp)
  target_link_libraries(test_publish_queue ${PROJECT_NAME}-schedule)
  ament_add_gtest(test_topic_names test/plugin/test_topic_names.cpp)
  target_include_directories(test_topic_names PRIVATE src)
  target_link_libraries(test_topic_names gz-sim::gz-sim)
  if(GZ_SENSORS_ROSIDL_BUFFER_HAVE_RESOLVED_TOPIC_NAME)
    target_compile_definitions(test_topic_names PRIVATE
      GZ_SENSORS_ROSIDL_BUFFER_HAVE_RESOLVED_TOPIC_NAME)
  endif()
  ament_add_gtest(test_range_noise test/rendering/test_range_noise.cpp)
  target_include_directories(test_range_noise PRIVATE src)
  ament_add_gtest(test_sensor_config test/plugin/test_sensor_config.cpp)
  target_link_libraries(test_sensor_config ${PROJECT_NAME}-config)
  # Decoded with cloudini_lib and with point_cloud_transport's cloudini plugin (cloudini_ros).
  # (Without a usable point_cloud_transport, cloudini_lib's decoder alone.)
  find_package(point_cloud_transport QUIET)
  if(point_cloud_transport_FOUND)
    set(CMAKE_REQUIRED_LIBRARIES point_cloud_transport::point_cloud_transport)
    check_cxx_source_compiles("#include <point_cloud_transport/point_cloud_codec.hpp>
int main() {point_cloud_transport::PointCloudCodec codec; return &codec == nullptr;}"
      GZ_SENSORS_ROSIDL_BUFFER_POINT_CLOUD_TRANSPORT_LINKS)
    unset(CMAKE_REQUIRED_LIBRARIES)
  endif()
  if(NOT GZ_SENSORS_ROSIDL_BUFFER_POINT_CLOUD_TRANSPORT_LINKS)
    message(STATUS "point_cloud_transport not usable: the cloudini plugin's decoding is not "
      "tested (cloudini_lib's is)")
  endif()
  # The GPU conversions in a headless EGL context (a software GL is enough; skipped
  # without any).
  foreach(_gl_test test_gl_packer test_gl_packer_old_context)
    ament_add_gtest(${_gl_test} test/rendering/${_gl_test}.cpp src/rendering/gl_packer.cpp)
    target_include_directories(${_gl_test} PRIVATE src test)
    target_link_libraries(${_gl_test} OpenGL::OpenGL OpenGL::EGL)
  endforeach()
  set(_cloudini_tests test_cloudini_encoder)
  ament_add_gtest(test_cloudini_encoder test/compression/cloudini/test_cloudini_encoder.cpp)
  target_link_libraries(test_cloudini_encoder ${PROJECT_NAME}-cloudini)
  if(_cloudini_gpu)
    # Skipped at run time without a CUDA device.
    ament_add_gtest(test_cloudini_gpu test/compression/cloudini/test_cloudini_gpu.cpp
      TIMEOUT 300)  # it times 1280 x 720 clouds: minutes in a Debug or sanitizer build
    # With the compression library: the encoder as the plugin gives it a cuda_buffer.
    target_link_libraries(test_cloudini_gpu ${PROJECT_NAME}-compression)
    list(APPEND _cloudini_tests test_cloudini_gpu)
  endif()
  foreach(_test ${_cloudini_tests})
    target_include_directories(${_test} PRIVATE src test)
    if(GZ_SENSORS_ROSIDL_BUFFER_POINT_CLOUD_TRANSPORT_LINKS)
      target_compile_definitions(${_test} PRIVATE HAVE_POINT_CLOUD_TRANSPORT)
      target_link_libraries(${_test} point_cloud_transport::point_cloud_transport)
    endif()
  endforeach()
  ament_add_gtest(test_first_frame_check test/rendering/test_first_frame_check.cpp)
  target_link_libraries(test_first_frame_check ${PROJECT_NAME}-check)
endif()
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")
ament_package()
