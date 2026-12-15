cmake_minimum_required(VERSION 3.16)
project(rbb_gz LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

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
# Ogre-next, for the textures of depth cameras and GPU lidars, from its pkg-config
# file (gz_ogre_next_vendor's lib/pkgconfig must be on PKG_CONFIG_PATH). Not through
# gz-rendering-ogre2: linking it would stop gz-rendering loading it as a plugin.
find_package(PkgConfig REQUIRED)
pkg_check_modules(OGRE_NEXT REQUIRED IMPORTED_TARGET OGRE-Next)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(OpenGL REQUIRED COMPONENTS OpenGL EGL)
# Accelerator storage for the GPU mode, each optional.
find_package(cuda_buffer QUIET)
find_package(qc_buffer QUIET)

add_library(rbb_gz_direct_sensors SHARED src/direct_sensors.cpp src/gl_packer.cpp)
target_link_libraries(rbb_gz_direct_sensors
  gz-sim::gz-sim gz-rendering::gz-rendering PkgConfig::OGRE_NEXT gz-plugin::register
  OpenGL::OpenGL OpenGL::EGL
  rclcpp::rclcpp rosidl_buffer::rosidl_buffer ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS} tf2_ros::tf2_ros)
if(cuda_buffer_FOUND)
  find_package(CUDAToolkit REQUIRED)
  target_compile_definitions(rbb_gz_direct_sensors PRIVATE RBB_HAVE_CUDA_BUFFER)
  target_link_libraries(rbb_gz_direct_sensors cuda_buffer::cuda_buffer CUDA::cudart)
endif()
if(qc_buffer_FOUND)
  target_compile_definitions(rbb_gz_direct_sensors PRIVATE RBB_HAVE_QC_BUFFER)
  target_link_libraries(rbb_gz_direct_sensors qc_buffer::qc_buffer)
endif()

# Does gz-sim let a system render on demand (gz-sim issue 4246)?
include(CheckCXXSourceCompiles)
set(CMAKE_REQUIRED_LIBRARIES gz-sim::gz-sim)
check_cxx_source_compiles("
#include <gz/sim/rendering/Events.hh>
int main() {return sizeof(gz::sim::events::OnDemandRenderConnections) == 0;}
" RBB_HAVE_ON_DEMAND_RENDER)
unset(CMAKE_REQUIRED_LIBRARIES)
if(RBB_HAVE_ON_DEMAND_RENDER)
  target_compile_definitions(rbb_gz_direct_sensors PRIVATE RBB_HAVE_ON_DEMAND_RENDER)
endif()

install(TARGETS rbb_gz_direct_sensors LIBRARY DESTINATION lib)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/rbb_gz.dsv.in")
ament_package()
