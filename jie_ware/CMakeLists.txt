cmake_minimum_required(VERSION 3.8)
project(jie_ware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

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
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

set(dependencies
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
  tf2_geometry_msgs
  cv_bridge
)

add_executable(lidar_loc src/lidar_loc.cpp)
ament_target_dependencies(lidar_loc ${dependencies})
target_link_libraries(lidar_loc ${OpenCV_LIBRARIES})

add_executable(lidar_filter_node src/lidar_filter_node.cpp)
ament_target_dependencies(lidar_filter_node ${dependencies})

add_executable(costmap_cleaner src/costmap_cleaner.cpp)
ament_target_dependencies(costmap_cleaner ${dependencies})

target_include_directories(lidar_loc PRIVATE include)
target_include_directories(lidar_filter_node PRIVATE include)
target_include_directories(costmap_cleaner PRIVATE include)

install(TARGETS
  lidar_loc
  lidar_filter_node
  costmap_cleaner
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
