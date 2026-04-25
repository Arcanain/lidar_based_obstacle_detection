cmake_minimum_required(VERSION 3.10)
project(lidar_based_obstacle_detection)

# C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rclcpp_components REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GridCellDensity.msg"
  "msg/GridCellDensityArray.msg"
  DEPENDENCIES std_msgs
)

# Include directories
include_directories(include)

# Component library
add_library(${PROJECT_NAME}_component SHARED
  src/lidar_based_obstacle_detection_component.cpp
)

add_dependencies(${PROJECT_NAME}_component
  ${PROJECT_NAME}__rosidl_generator_cpp
)

target_include_directories(${PROJECT_NAME}_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}_component
  rclcpp
  sensor_msgs
  geometry_msgs
  visualization_msgs
  std_msgs
  rclcpp_components
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(${PROJECT_NAME}_component "${cpp_typesupport_target}")

rclcpp_components_register_nodes(${PROJECT_NAME}_component
  "lidar_based_obstacle_detection::LidarBasedObstacleDetection"
)

# Node wrapper (main executable)
add_executable(${PROJECT_NAME}_node
  src/lidar_based_obstacle_detection.cpp
)

target_link_libraries(${PROJECT_NAME}_node
  ${PROJECT_NAME}_component
)

ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  rclcpp_components
)

# Install targets
install(TARGETS
  ${PROJECT_NAME}_component
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY msg/
  DESTINATION share/${PROJECT_NAME}/msg
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(rclcpp_components)
ament_export_dependencies(rosidl_default_runtime)

ament_package()
