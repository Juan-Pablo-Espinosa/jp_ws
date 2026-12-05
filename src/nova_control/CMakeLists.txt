cmake_minimum_required(VERSION 3.16)
project(nova_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(nova_msgs REQUIRED)
find_package(nova_motor_core REQUIRED)

add_executable(nova_control_node src/nova_control_node.cpp)
target_link_libraries(nova_control_node
  nova_motor_core::nova_motor_core
  rclcpp::rclcpp
  ament_index_cpp::ament_index_cpp
  ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${sensor_msgs_TARGETS}
  ${diagnostic_msgs_TARGETS} ${nova_msgs_TARGETS})

install(TARGETS nova_control_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/novactl scripts/nova_health scripts/nova_supervisor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
