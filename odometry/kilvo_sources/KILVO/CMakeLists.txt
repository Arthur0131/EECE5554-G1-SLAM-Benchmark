cmake_minimum_required(VERSION 3.16)
project(kilvo LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Boost REQUIRED COMPONENTS thread)
find_package(OpenMP QUIET)
find_package(mimalloc QUIET)

# Build the Sophus dependency from the adjacent source checkout.
add_subdirectory(../Sophus ${CMAKE_CURRENT_BINARY_DIR}/Sophus EXCLUDE_FROM_ALL)
if(TARGET Sophus AND NOT TARGET Sophus::Sophus)
  add_library(Sophus::Sophus ALIAS Sophus)
endif()
target_compile_definitions(Sophus PUBLIC
  EIGEN_MAX_ALIGN_BYTES=16 EIGEN_HAS_CXX17_OVERALIGN=0 EIGEN_MALLOC_ALREADY_ALIGNED=1)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)

add_compile_options(-pthread -fexceptions)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(arm|aarch64|ARM|AARCH64)")
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|AARCH64)")
    add_compile_options(-mcpu=native -mtune=native -ffast-math)
  else()
    add_compile_options(-mcpu=native -mtune=native -mfpu=neon -ffast-math)
  endif()
  add_compile_definitions(ARM_ARCH)
else()
  add_compile_options(-march=native -mtune=native -funroll-loops)
  add_compile_definitions(X86_ARCH)
endif()

add_compile_definitions(ROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/")
include(ProcessorCount)
ProcessorCount(KILVO_CPU_COUNT)
if(KILVO_CPU_COUNT GREATER 4)
  set(KILVO_PROC_NUM 4)
elseif(KILVO_CPU_COUNT GREATER 1)
  set(KILVO_PROC_NUM ${KILVO_CPU_COUNT})
else()
  set(KILVO_PROC_NUM 1)
endif()
if(KILVO_PROC_NUM GREATER 1)
  add_compile_definitions(MP_EN MP_PROC_NUM=${KILVO_PROC_NUM})
else()
  add_compile_definitions(MP_PROC_NUM=1)
endif()

if(OpenMP_CXX_FOUND)
  message(STATUS "OpenMP found")
else()
  message(STATUS "OpenMP not found; proceeding without it")
endif()

# The vikit_ros package is ROS 1 only. KILVO uses only vikit_common's
# camera/math/vision routines, so compile those ROS-independent sources here.
# img_align.cpp is excluded because its optional profiling output calls
# ros::package::getPath and is not used by KILVO.
set(VIKIT_COMMON_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../rpg_vikit/vikit_common)
add_library(vikit_common
  ${VIKIT_COMMON_DIR}/src/atan_camera.cpp
  ${VIKIT_COMMON_DIR}/src/omni_camera.cpp
  ${VIKIT_COMMON_DIR}/src/math_utils.cpp
  ${VIKIT_COMMON_DIR}/src/vision.cpp
  ${VIKIT_COMMON_DIR}/src/performance_monitor.cpp
  ${VIKIT_COMMON_DIR}/src/robust_cost.cpp
  ${VIKIT_COMMON_DIR}/src/user_input_thread.cpp
  ${VIKIT_COMMON_DIR}/src/pinhole_camera.cpp
  ${VIKIT_COMMON_DIR}/src/equidistant_camera.cpp
  ${VIKIT_COMMON_DIR}/src/polynomial_camera.cpp
  ${VIKIT_COMMON_DIR}/src/homography.cpp
)
target_include_directories(vikit_common PUBLIC
  ${VIKIT_COMMON_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/../Sophus
  ${OpenCV_INCLUDE_DIRS}
)
# PCL's imported targets disable Eigen's C++17 over-aligned allocation path
# for KILVO consumers. Match that setting in vikit_common too: PinholeCamera's
# aligned allocation/deallocation operators must be defined consistently in
# the translation unit containing its virtual deleting destructor.
target_compile_definitions(vikit_common PUBLIC
  EIGEN_MAX_ALIGN_BYTES=16 EIGEN_HAS_CXX17_OVERALIGN=0 EIGEN_MALLOC_ALREADY_ALIGNED=1)
target_link_libraries(vikit_common PUBLIC Eigen3::Eigen Sophus ${OpenCV_LIBS})

add_library(vio src/vio.cpp src/frame.cpp src/visual_point.cpp)
add_library(lio src/voxel_map.cpp)
add_library(kio src/kio.cpp)
add_library(pre src/preprocess.cpp)
add_library(imu_proc src/IMU_Processing.cpp)
add_library(laser_mapping src/LIVMapper.cpp)
add_executable(kilvo src/main.cpp)

set(KILVO_TARGETS vio lio kio pre imu_proc laser_mapping kilvo)
foreach(target IN LISTS KILVO_TARGETS)
  # Ubuntu's prebuilt PCL libraries use Eigen's 16-byte baseline alignment.
  # KILVO builds with -march=native, which would otherwise raise Eigen's
  # allocator alignment and mismatch PCL's point-cloud vector allocator.
  target_compile_definitions(${target} PRIVATE
    EIGEN_MAX_ALIGN_BYTES=16 EIGEN_HAS_CXX17_OVERALIGN=0 EIGEN_MALLOC_ALREADY_ALIGNED=1)
  target_include_directories(${target} PRIVATE
    include
    ${CMAKE_CURRENT_SOURCE_DIR}/../Sophus
    ${PCL_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
  )
  ament_target_dependencies(${target}
    rclcpp builtin_interfaces geometry_msgs nav_msgs sensor_msgs std_msgs
    visualization_msgs pcl_conversions tf2 tf2_geometry_msgs tf2_ros
    cv_bridge image_transport
  )
  target_link_libraries(${target}
    Eigen3::Eigen
    Sophus
    ${PCL_LIBRARIES}
    ${OpenCV_LIBRARIES}
    Boost::thread
    vikit_common
  )
  if(OpenMP_CXX_FOUND)
    target_link_libraries(${target} OpenMP::OpenMP_CXX)
  endif()
  if(mimalloc_FOUND)
    target_link_libraries(${target} mimalloc)
  endif()
endforeach()

target_link_libraries(kilvo laser_mapping vio lio kio pre imu_proc)

install(TARGETS vio lio kio pre imu_proc laser_mapping
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS Sophus
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS kilvo DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz_cfg
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
