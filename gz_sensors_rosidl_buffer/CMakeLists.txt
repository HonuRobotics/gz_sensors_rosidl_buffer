cmake_minimum_required(VERSION 3.16)
project(gz_sensors_rosidl_buffer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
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

# The cloudini encoder, apart so that its test links it without Gazebo.
add_library(${PROJECT_NAME}-cloudini STATIC src/cloudini_encoder.cpp)
set_target_properties(${PROJECT_NAME}-cloudini PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(${PROJECT_NAME}-cloudini PUBLIC
  cloudini_lib::cloudini_lib ${point_cloud_interfaces_TARGETS} ${sensor_msgs_TARGETS})

# The compressed outputs: the worker pool and the encoders (also linked by their test).
add_library(${PROJECT_NAME}-compression STATIC src/compression.cpp src/image_encoders.cpp
  src/cloudini_output.cpp)
set_target_properties(${PROJECT_NAME}-compression PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(${PROJECT_NAME}-compression PUBLIC
  rclcpp::rclcpp rosidl_buffer::rosidl_buffer ${sensor_msgs_TARGETS} gz-sim::gz-sim
  opencv_core opencv_imgcodecs opencv_imgproc ${PROJECT_NAME}-cloudini)
if(TURBOJPEG_FOUND)
  target_compile_definitions(${PROJECT_NAME}-compression PUBLIC
    GZ_SENSORS_ROSIDL_BUFFER_HAVE_TURBOJPEG)
  target_link_libraries(${PROJECT_NAME}-compression PUBLIC PkgConfig::TURBOJPEG)
else()
  message(STATUS "libturbojpeg not found: JPEG through OpenCV (an RGB -> BGR pass more)")
endif()

add_library(${PROJECT_NAME}-system SHARED src/rosidl_buffer_sensors.cpp src/gl_packer.cpp)
target_link_libraries(${PROJECT_NAME}-system
  gz-sim::gz-sim gz-rendering::gz-rendering PkgConfig::OGRE_NEXT gz-plugin::register
  OpenGL::OpenGL OpenGL::EGL
  rclcpp::rclcpp rosidl_buffer::rosidl_buffer ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS} tf2_ros::tf2_ros ${vision_msgs_TARGETS} ${CMAKE_DL_LIBS}
  ${PROJECT_NAME}-compression)
if(cuda_buffer_FOUND)
  find_package(CUDAToolkit REQUIRED)
  target_compile_definitions(${PROJECT_NAME}-system PRIVATE GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER)
  target_link_libraries(${PROJECT_NAME}-system cuda_buffer::cuda_buffer CUDA::cudart)
  # The CPU encoders copy cuda buffers to pinned memory in the worker threads.
  target_compile_definitions(${PROJECT_NAME}-compression PRIVATE
    GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER)
  target_link_libraries(${PROJECT_NAME}-compression PUBLIC cuda_buffer::cuda_buffer CUDA::cudart)
  # The GPU JPEG encoder (nvJPEG, in the CUDA toolkit and in JetPack), optional.
  option(GZ_SENSORS_ROSIDL_BUFFER_WITH_NVJPEG "nvJPEG for the compressed images" ON)
  if(GZ_SENSORS_ROSIDL_BUFFER_WITH_NVJPEG AND TARGET CUDA::nvjpeg)
    target_sources(${PROJECT_NAME}-compression PRIVATE src/nvjpeg_encoder.cpp)
    target_compile_definitions(${PROJECT_NAME}-compression PUBLIC
      GZ_SENSORS_ROSIDL_BUFFER_HAVE_NVJPEG)
    target_link_libraries(${PROJECT_NAME}-compression PUBLIC CUDA::nvjpeg)
  else()
    message(STATUS "no nvJPEG (CUDA::nvjpeg): the compressed images are encoded on the CPU")
  endif()
endif()
# The GPU cloudini encoder (CUDA kernels, stage 2 with libzstd / liblz4 on the CPU): with
# cuda_buffer and a CUDA compiler. CMAKE_CUDA_ARCHITECTURES defaults to every major
# architecture of the toolkit (Jetson Thor: 110); pass e.g. 86 to build faster.
set(_cloudini_gpu FALSE)
if(cuda_buffer_FOUND)
  # The nvcc of the toolkit found above (also when it is not in PATH), unless CUDACXX or
  # CMAKE_CUDA_COMPILER say otherwise.
  if(NOT CMAKE_CUDA_COMPILER AND NOT DEFINED ENV{CUDACXX} AND
      EXISTS "${CUDAToolkit_NVCC_EXECUTABLE}")
    set(CMAKE_CUDA_COMPILER "${CUDAToolkit_NVCC_EXECUTABLE}" CACHE FILEPATH "CUDA compiler" FORCE)
  endif()
  include(CheckLanguage)
  check_language(CUDA)
  if(CMAKE_CUDA_COMPILER)
    if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
      set(CMAKE_CUDA_ARCHITECTURES all-major)
    endif()
    enable_language(CUDA)
    pkg_check_modules(ZSTD REQUIRED IMPORTED_TARGET libzstd)
    pkg_check_modules(LZ4 REQUIRED IMPORTED_TARGET liblz4)
    add_library(${PROJECT_NAME}-cloudini-gpu STATIC
      src/cloudini_gpu.cpp src/cloudini_gpu_kernels.cu)
    set_target_properties(${PROJECT_NAME}-cloudini-gpu PROPERTIES
      POSITION_INDEPENDENT_CODE ON CUDA_STANDARD 17)
    target_link_libraries(${PROJECT_NAME}-cloudini-gpu PUBLIC
      ${PROJECT_NAME}-cloudini CUDA::cudart PkgConfig::ZSTD PkgConfig::LZ4)
    # The cloud encoders' outputs (cloudini_output.cpp) are in the compression library; the
    # system selects the GPU one.
    target_compile_definitions(${PROJECT_NAME}-compression PUBLIC
      GZ_SENSORS_ROSIDL_BUFFER_HAVE_CLOUDINI_GPU)
    target_link_libraries(${PROJECT_NAME}-compression PUBLIC ${PROJECT_NAME}-cloudini-gpu)
    set(_cloudini_gpu TRUE)
  else()
    message(STATUS "no CUDA compiler: the GPU cloudini encoder is not built")
  endif()
endif()
if(_qc_usable)
  target_compile_definitions(${PROJECT_NAME}-system PRIVATE GZ_SENSORS_ROSIDL_BUFFER_HAVE_QC_BUFFER)
  target_link_libraries(${PROJECT_NAME}-system qc_buffer::qc_buffer)
endif()

# Does gz-sim let a system render on demand (gz-sim issue 4246)?
include(CheckCXXSourceCompiles)
set(CMAKE_REQUIRED_LIBRARIES gz-sim::gz-sim)
check_cxx_source_compiles("
#include <gz/sim/rendering/Events.hh>
int main() {return sizeof(gz::sim::events::OnDemandRenderConnections) == 0;}
" GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER)
unset(CMAKE_REQUIRED_LIBRARIES)
if(GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER)
  target_compile_definitions(${PROJECT_NAME}-system PRIVATE GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER)
endif()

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
  # The image encoders' messages, decoded by compressed_image_transport's subscriber if
  # image_transport is there (and the plugin installed: else that test is skipped).
  ament_add_gtest(test_compression test/test_compression.cpp)
  target_include_directories(test_compression PRIVATE src)
  target_link_libraries(test_compression ${PROJECT_NAME}-compression)
  if(cuda_buffer_FOUND)
    target_compile_definitions(test_compression PRIVATE GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER)
  endif()
  find_package(image_transport QUIET)
  if(image_transport_FOUND)
    target_compile_definitions(test_compression PRIVATE HAVE_IMAGE_TRANSPORT)
    target_link_libraries(test_compression image_transport::image_transport)
  endif()
  ament_add_gtest(test_range_noise test/test_range_noise.cpp)
  target_include_directories(test_range_noise PRIVATE src)
  # Decoded with cloudini_lib and with point_cloud_transport's cloudini plugin (cloudini_ros).
  find_package(point_cloud_transport REQUIRED)
  ament_add_gtest(test_cloudini_encoder test/test_cloudini_encoder.cpp)
  target_include_directories(test_cloudini_encoder PRIVATE src)
  target_link_libraries(test_cloudini_encoder ${PROJECT_NAME}-cloudini
    point_cloud_transport::point_cloud_transport)
  if(_cloudini_gpu)
    # Skipped at run time without a CUDA device.
    ament_add_gtest(test_cloudini_gpu test/test_cloudini_gpu.cpp)
    target_include_directories(test_cloudini_gpu PRIVATE src)
    target_link_libraries(test_cloudini_gpu ${PROJECT_NAME}-cloudini-gpu
      point_cloud_transport::point_cloud_transport)
  endif()
endif()
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")
ament_package()
