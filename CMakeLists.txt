cmake_minimum_required(VERSION 3.8)
project(z_axis_obstacle_filter)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)

include_directories(include ${PCL_INCLUDE_DIRS})

add_executable(pointcloud_filter_node src/z_filter_node.cpp)


ament_target_dependencies(pointcloud_filter_node
  rclcpp
  sensor_msgs
  pcl_conversions
  PCL # PCL Core, Common gibi modüller için
)

# PCL'e özel derleme ve bağlama bayrakları
target_compile_features(pointcloud_filter_node PUBLIC cxx_std_17) # Veya cxx_std_14, ROS2 sürümünüze göre
target_include_directories(pointcloud_filter_node PUBLIC
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(pointcloud_filter_node
  ${PCL_LIBRARIES}
)

install(TARGETS
  pointcloud_filter_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_targets(pointcloud_filter_node HAS_EXECUTABLE_TARGETS)
ament_export_dependencies(
  rclcpp
  sensor_msgs
  pcl_conversions
  PCL
)

ament_package()