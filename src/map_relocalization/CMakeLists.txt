cmake_minimum_required(VERSION 3.8)
project(map_relocalization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters registration)

add_executable(map_relocalization_node src/map_relocalization_node.cpp)
ament_target_dependencies(map_relocalization_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_srvs
  tf2
  tf2_ros
  tf2_eigen
  pcl_conversions
)
target_include_directories(map_relocalization_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(map_relocalization_node ${PCL_LIBRARIES})

install(TARGETS map_relocalization_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

