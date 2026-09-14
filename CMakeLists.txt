cmake_minimum_required(VERSION 3.10)
project(adaptive_lio)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Set Release Mode as default
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Release")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread -fexceptions")
set(Ceres_DIR /opt/ceres-2.2/lib/cmake/Ceres)

# Find required packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Ceres REQUIRED)
find_package(glog REQUIRED)
find_package(gflags REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(message_filters REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

# Setup include directories
include_directories(
  ${PROJECT_SOURCE_DIR}
  ${PROJECT_SOURCE_DIR}/src
  ${PROJECT_SOURCE_DIR}/thirdparty/sophus
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

# Add include directories from found packages
get_filename_component(pcl_conversions_INCLUDE_DIRS "${pcl_conversions_DIR}/../../../include" ABSOLUTE)
get_filename_component(message_filters_INCLUDE_DIRS "${message_filters_DIR}/../../../include" ABSOLUTE)
include_directories(${pcl_conversions_INCLUDE_DIRS})
include_directories(${message_filters_INCLUDE_DIRS})

link_directories(${PCL_LIBRARY_DIRS})
add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")
add_definitions(${PCL_DEFINITIONS})

# Include additional configurations
set(ADAPTIVE_LIO_BUILD_TESTING ${BUILD_TESTING})
include(cmake/packages.cmake)

# Core libraries
add_library(${PROJECT_NAME}.common
  src/common/timer/timer.cc
  src/common/utility.cpp
  src/common/utils_trans.cpp
  src/common/utils.cpp
  src/common/global_flags.cc
  src/common/map.cpp
  src/common/config.cpp
)
target_link_libraries(${PROJECT_NAME}.common ${third_party_libs})

add_library(${PROJECT_NAME}.algo src/algo/static_imu_init.cc)
target_link_libraries(${PROJECT_NAME}.algo glog gflags ${PROJECT_NAME}.common)

add_library(${PROJECT_NAME}.pre src/preprocess/cloud_convert/cloud_convert2.cc)
# robin_map is header-only and is not part of the installed package's exports.
set(preprocess_dependencies ${third_party_libs})
list(REMOVE_ITEM preprocess_dependencies robin_map)
target_link_libraries(${PROJECT_NAME}.pre
  ${preprocess_dependencies}
  $<BUILD_INTERFACE:robin_map>
)
ament_target_dependencies(${PROJECT_NAME}.pre
  rclcpp
  pcl_conversions
  message_filters
  livox_ros_driver2
)
ament_export_targets(${PROJECT_NAME}.pre HAS_LIBRARY_TARGET)
install(TARGETS ${PROJECT_NAME}.pre
  EXPORT ${PROJECT_NAME}.pre
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

add_library(${PROJECT_NAME}.lio
  src/lio/poseParameterization.cpp
  src/lio/lidarFactor.cpp
  src/lio/lio_utils.cpp
  src/lio/lidarodom.cpp
  src/lio/calibration_export.cpp
)
target_link_libraries(${PROJECT_NAME}.lio
  ${PROJECT_NAME}.common
  ${PROJECT_NAME}.algo
  ${third_party_libs}
)

# ScanContext libraries
add_library(scantext_core STATIC src/scantext_module/src/ScanContext.cpp)
target_include_directories(scantext_core PUBLIC
  ${PROJECT_SOURCE_DIR}/src/scantext_module/include
)
target_link_libraries(scantext_core ${PCL_LIBRARIES})

add_library(scantext_mapping_core STATIC src/scantext_module/src/Mapping.cpp)
target_include_directories(scantext_mapping_core PUBLIC
  ${PROJECT_SOURCE_DIR}/src/scantext_module/include
)
target_link_libraries(scantext_mapping_core scantext_core ${PCL_LIBRARIES} yaml-cpp)

# ROS 2 executable
add_executable(${PROJECT_NAME}
  src/apps/main_ada.cpp
  src/apps/common_utility.cpp
)
target_include_directories(${PROJECT_NAME} PRIVATE
  ${CERES_INCLUDE_DIRS}
  ${YAML_INCLUDE_DIRS}
)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  nav_msgs
  sensor_msgs
  pcl_conversions
  tf2_ros
  message_filters
  tf2_geometry_msgs
  livox_ros_driver2
  std_srvs
)
target_link_libraries(${PROJECT_NAME}
  ${PROJECT_NAME}.common
  ${PROJECT_NAME}.pre
  ${PROJECT_NAME}.lio
  ${PROJECT_NAME}.algo
  scantext_mapping_core
  scantext_core
  ${third_party_libs}
  glog::glog
  gflags
)
install(TARGETS ${PROJECT_NAME}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Export dependencies
ament_export_dependencies(
  livox_ros_driver2
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  PCL
  Eigen3
  Ceres
  glog
  gflags
  yaml-cpp
  pcl_conversions
  message_filters
)


ament_export_include_directories(
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${pcl_conversions_INCLUDE_DIRS}
  ${message_filters_INCLUDE_DIRS}
)

ament_export_libraries(
  ${PCL_LIBRARIES}
  ${EIGEN3_LIBRARIES}
)

# Install launch files.
install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}/
)

if(ADAPTIVE_LIO_BUILD_TESTING)
  enable_testing()
  add_executable(calibration_export_test
    test/calibration_export_test.cpp
    src/lio/calibration_export.cpp)
  target_link_libraries(calibration_export_test ${PCL_LIBRARIES})
  add_test(NAME calibration_export_test COMMAND calibration_export_test)
  add_executable(calibration_export_pipeline_test test/calibration_export_pipeline_test.cpp)
  target_link_libraries(calibration_export_pipeline_test ${PROJECT_NAME}.lio)
  add_test(NAME calibration_export_pipeline_test COMMAND calibration_export_pipeline_test)
endif()

if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(test_scantext src/scantext_module/test/test_scantext.cpp)
  target_link_libraries(test_scantext scantext_core GTest::GTest GTest::Main ${PCL_LIBRARIES})
  add_test(NAME test_scantext COMMAND test_scantext)

  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
