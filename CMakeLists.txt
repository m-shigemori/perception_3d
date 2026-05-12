cmake_minimum_required(VERSION 3.8)
project(perception_3d)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(image_geometry REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(masa_interfaces REQUIRED)

include_directories(include)

add_executable(perception_3d_node
  src/perception_3d.cpp
  src/perception_3d_processor.cpp
)

ament_target_dependencies(perception_3d_node
  rclcpp
  sensor_msgs
  cv_bridge
  tf2
  tf2_ros
  tf2_eigen
  tf2_geometry_msgs
  image_geometry
  Eigen3
  masa_interfaces
)

install(TARGETS perception_3d_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
