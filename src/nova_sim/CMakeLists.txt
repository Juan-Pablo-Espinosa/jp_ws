cmake_minimum_required(VERSION 3.16)
project(nova_sim)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(nova_msgs REQUIRED)
find_package(nova_motor_core REQUIRED)

add_executable(nova_sim_node src/nova_sim_node.cpp)
target_link_libraries(nova_sim_node nova_motor_core::nova_motor_core nova_motor_core::nova_motor_core_sim)
ament_target_dependencies(nova_sim_node rclcpp std_srvs diagnostic_msgs nova_msgs)

install(TARGETS nova_sim_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
