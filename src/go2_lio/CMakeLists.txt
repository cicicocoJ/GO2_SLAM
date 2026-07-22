cmake_minimum_required(VERSION 3.5)
project(go2_lio)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS filters io)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_path(DLIO_GENERATED_INCLUDE_DIR
  NAMES direct_lidar_inertial_odometry/srv/save_pcd.hpp
  PATHS ${CMAKE_PREFIX_PATH}
  PATH_SUFFIXES include/direct_lidar_inertial_odometry
)
find_library(DLIO_TYPESUPPORT_CPP
  NAMES direct_lidar_inertial_odometry__rosidl_typesupport_cpp
  PATHS ${CMAKE_PREFIX_PATH}
  PATH_SUFFIXES lib
)
find_path(DLIO_SOURCE_INCLUDE_DIR
  NAMES dlio/pointcloud_save_utils.hpp
  PATHS
    ${CMAKE_CURRENT_SOURCE_DIR}/../direct_lidar_inertial_odometry/include
    ${CMAKE_PREFIX_PATH}
  PATH_SUFFIXES include
)

if(NOT DLIO_GENERATED_INCLUDE_DIR)
  message(FATAL_ERROR "Could not find direct_lidar_inertial_odometry generated SavePCD headers")
endif()
if(NOT DLIO_TYPESUPPORT_CPP)
  message(FATAL_ERROR "Could not find direct_lidar_inertial_odometry C++ typesupport library")
endif()
if(NOT DLIO_SOURCE_INCLUDE_DIR)
  message(FATAL_ERROR "Could not find direct_lidar_inertial_odometry pointcloud save utility headers")
endif()

add_executable(dlio_map_filter_node src/dlio_map_filter_node.cpp)
target_include_directories(dlio_map_filter_node PRIVATE
  ${PCL_INCLUDE_DIRS}
  ${DLIO_GENERATED_INCLUDE_DIR}
  ${DLIO_SOURCE_INCLUDE_DIR}
)
target_link_libraries(dlio_map_filter_node
  ${PCL_LIBRARIES}
  ${DLIO_TYPESUPPORT_CPP}
)
ament_target_dependencies(
  dlio_map_filter_node
  rclcpp
  sensor_msgs
  nav_msgs
  std_srvs
  pcl_conversions
)

install(TARGETS
  dlio_map_filter_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  scripts
  rviz
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
