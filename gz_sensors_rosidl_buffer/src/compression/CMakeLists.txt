# The compressed outputs, apart from the Gazebo system: the worker pool, the image encoders
# (image/) and the point cloud encoders (cloudini/), CPU and GPU. Everything is found by the
# package's CMakeLists.txt; this only defines the libraries. Their sources include each
# other relative to src/ ("compression/compression.hpp").
set(_src "${PROJECT_SOURCE_DIR}/src")

# The cloudini encoder, apart so that its test links it without Gazebo.
add_library(${PROJECT_NAME}-cloudini STATIC cloudini/cloudini_encoder.cpp)
set_target_properties(${PROJECT_NAME}-cloudini PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}-cloudini PUBLIC "${_src}")
target_link_libraries(${PROJECT_NAME}-cloudini PUBLIC
  cloudini_lib::cloudini_lib ${point_cloud_interfaces_TARGETS} ${sensor_msgs_TARGETS})

# The compressed outputs: the worker pool and the encoders (also linked by their test).
add_library(${PROJECT_NAME}-compression STATIC compression.cpp
  image/image_encoders.cpp cloudini/cloudini_output.cpp)
set_target_properties(${PROJECT_NAME}-compression PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}-compression PUBLIC "${_src}")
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

if(cuda_buffer_FOUND)
  # The CPU encoders copy cuda buffers to pinned memory in the worker threads.
  target_compile_definitions(${PROJECT_NAME}-compression PRIVATE
    GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER)
  target_link_libraries(${PROJECT_NAME}-compression PUBLIC cuda_buffer::cuda_buffer CUDA::cudart)
  # The GPU JPEG encoder (nvJPEG, in the CUDA toolkit), optional.
  option(GZ_SENSORS_ROSIDL_BUFFER_WITH_NVJPEG "nvJPEG for the compressed images" ON)
  if(GZ_SENSORS_ROSIDL_BUFFER_WITH_NVJPEG AND TARGET CUDA::nvjpeg)
    target_sources(${PROJECT_NAME}-compression PRIVATE image/nvjpeg_encoder.cpp)
    target_compile_definitions(${PROJECT_NAME}-compression PUBLIC
      GZ_SENSORS_ROSIDL_BUFFER_HAVE_NVJPEG)
    target_link_libraries(${PROJECT_NAME}-compression PUBLIC CUDA::nvjpeg)
  else()
    message(STATUS "no nvJPEG (CUDA::nvjpeg): the compressed images are encoded on the CPU")
  endif()
endif()

# The GPU cloudini encoder (CUDA kernels, stage 2 with libzstd / liblz4 on the CPU): with
# cuda_buffer and a CUDA compiler. CMAKE_CUDA_ARCHITECTURES defaults to every major
# architecture of the toolkit (including 110); pass e.g. 86 to build faster.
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
      cloudini/gpu/cloudini_gpu.cpp cloudini/gpu/cloudini_gpu_kernels.cu)
    set_target_properties(${PROJECT_NAME}-cloudini-gpu PROPERTIES
      POSITION_INDEPENDENT_CODE ON CUDA_STANDARD 20 CUDA_STANDARD_REQUIRED ON)
    target_include_directories(${PROJECT_NAME}-cloudini-gpu PUBLIC "${_src}")
    target_link_libraries(${PROJECT_NAME}-cloudini-gpu PUBLIC
      ${PROJECT_NAME}-cloudini CUDA::cudart PkgConfig::ZSTD PkgConfig::LZ4)
    # Its header includes compression/cuda_utils.hpp, which is empty without this.
    target_compile_definitions(${PROJECT_NAME}-cloudini-gpu PUBLIC
      GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER)
    # The cloud encoders' outputs (cloudini_output.cpp) are in the compression library; the
    # system selects the GPU one.
    target_compile_definitions(${PROJECT_NAME}-compression PUBLIC
      GZ_SENSORS_ROSIDL_BUFFER_HAVE_CLOUDINI_GPU)
    target_link_libraries(${PROJECT_NAME}-compression PUBLIC ${PROJECT_NAME}-cloudini-gpu)
    set(_cloudini_gpu TRUE PARENT_SCOPE)
  else()
    message(STATUS "no CUDA compiler: the GPU cloudini encoder is not built")
  endif()
endif()
