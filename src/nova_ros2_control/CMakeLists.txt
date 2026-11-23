cmake_minimum_required(VERSION 3.16)
project(nova_ros2_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nova_motor_core REQUIRED)

add_library(${PROJECT_NAME} SHARED src/nova_system.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  nova_motor_core::nova_motor_core)
pluginlib_export_plugin_description_file(hardware_interface nova_ros2_control.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(PROGRAMS scripts/nova_description DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # the simulated RobStride bus of the core library's tests
  ament_add_gtest(test_nova_system test/test_nova_system.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../nova_motor_core/test/fake_bus.cpp)
  target_include_directories(test_nova_system PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../nova_motor_core/test)
  target_link_libraries(test_nova_system ${PROJECT_NAME})
  target_compile_definitions(test_nova_system PRIVATE
    NOVA_EXAMPLE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../nova_control/config/nova_robot.yaml"
    NOVA_DESCRIPTION_SCRIPT="${CMAKE_CURRENT_SOURCE_DIR}/scripts/nova_description")
endif()

ament_package()
