cmake_minimum_required(VERSION 3.16)
project(sie_step75_5a_tf_audit LANGUAGES CXX)

find_package(rclcpp REQUIRED)
find_package(tf2_msgs REQUIRED)

add_executable(sie_tf_receipts tf_receipts.cpp)
target_compile_features(sie_tf_receipts PRIVATE cxx_std_17)
target_link_libraries(sie_tf_receipts PRIVATE rclcpp::rclcpp tf2_msgs::tf2_msgs__rosidl_typesupport_cpp)

option(SIE_SELF_BODY_CONSUMER_CHECK "Build an installed Karto and laser projection fixture" OFF)
if(SIE_SELF_BODY_CONSUMER_CHECK)
  find_package(laser_geometry REQUIRED)
  find_package(Boost REQUIRED COMPONENTS serialization)
  find_library(SIE_KARTO_LIBRARY NAMES kartoSlamToolbox PATHS "${SIE_SLAM_PREFIX}/lib"
    NO_DEFAULT_PATH REQUIRED)
  find_path(SIE_KARTO_INCLUDE NAMES karto_sdk/Karto.h PATHS "${SIE_SLAM_PREFIX}/include"
    NO_DEFAULT_PATH REQUIRED)
  add_executable(sie_self_body_consumers self_body_consumers.cpp)
  target_compile_features(sie_self_body_consumers PRIVATE cxx_std_17)
  target_include_directories(sie_self_body_consumers PRIVATE "${SIE_KARTO_INCLUDE}")
  target_link_libraries(sie_self_body_consumers PRIVATE
    "${SIE_KARTO_LIBRARY}" laser_geometry::laser_geometry Boost::serialization)
endif()
