cmake_minimum_required(VERSION 3.16)
project(store_robot)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_msgs REQUIRED)

add_executable(mission_node src/mission_node.cpp)
target_compile_features(mission_node PRIVATE cxx_std_17)
target_compile_options(mission_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(mission_node
  behaviortree_cpp geometry_msgs nav_msgs rclcpp std_msgs std_srvs tf2_msgs)

install(TARGETS mission_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})
ament_package()
