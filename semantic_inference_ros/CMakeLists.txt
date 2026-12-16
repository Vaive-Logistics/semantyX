cmake_minimum_required(VERSION 3.8)
project(semantic_inference_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_BUILD_TYPE "Release")

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(semantic_inference REQUIRED)
find_package(semantic_inference_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(rclcpp_components REQUIRED)

include_directories(
  include
)

# Node library (also a component: semantic_inference_ros::SegmentatorNode)
add_library(segmentator_component SHARED src/segmentator_node.cpp)
ament_target_dependencies(segmentator_component rclcpp rclcpp_components sensor_msgs image_transport cv_bridge semantic_inference_msgs semantic_inference)
rclcpp_components_register_nodes(segmentator_component "semantic_inference_ros::SegmentatorNode")

# Standalone executable
add_executable(segmentator_node src/segmentator_main.cpp)
target_link_libraries(segmentator_node segmentator_component)
ament_target_dependencies(segmentator_node rclcpp)

install(TARGETS segmentator_component
  EXPORT ${PROJECT_NAME}-targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS segmentator_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME}/)

# Install launch files.
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)

ament_export_targets(${PROJECT_NAME}-targets)
ament_export_dependencies(rclcpp semantic_inference)
ament_package()
