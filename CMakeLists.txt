
cmake_minimum_required(VERSION 3.14)
project(pointcloud_concatenate)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)
find_package(Threads REQUIRED)

include_directories(
  include
  SYSTEM
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)
add_definitions(${PCL_DEFINITIONS})

# Targets
ament_auto_add_library(pointcloud_concatenate_node SHARED
src/pointcloud_concatenate/offset_concatenate_pointclouds.cpp
)
target_compile_features(pointcloud_concatenate_node PUBLIC cxx_std_14)
target_link_libraries(pointcloud_concatenate_node
  Eigen3::Eigen
  ${PCL_LIBRARIES}
  Threads::Threads
)

rclcpp_components_register_node(pointcloud_concatenate_node
  PLUGIN "pointcloud_concatenate::PointCloudOffsetConcatenationComponent"
  EXECUTABLE offset_concatenate_pointclouds_node)

ament_auto_package(
  INSTALL_TO_SHARE
  launch
)
