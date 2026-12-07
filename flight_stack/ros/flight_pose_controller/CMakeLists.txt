cmake_minimum_required(VERSION 3.8)
project(flight_pose_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(flight_pose_controller SHARED src/flight_pose_controller.cpp)
target_include_directories(flight_pose_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(flight_pose_controller
  controller_interface hardware_interface pluginlib rclcpp rclcpp_lifecycle)

pluginlib_export_plugin_description_file(controller_interface flight_pose_controller.xml)

install(TARGETS flight_pose_controller DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config test DESTINATION share/${PROJECT_NAME})

ament_package()
