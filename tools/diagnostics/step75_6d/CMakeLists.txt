cmake_minimum_required(VERSION 3.16)
project(sie_step75_6d_costmap LANGUAGES CXX)

find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)

add_executable(sie_local_costmap costmap_node.cpp)
target_compile_features(sie_local_costmap PRIVATE cxx_std_17)
target_link_libraries(sie_local_costmap PRIVATE rclcpp::rclcpp nav2_costmap_2d::nav2_costmap_2d_core)
