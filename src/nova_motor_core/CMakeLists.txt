cmake_minimum_required(VERSION 3.16)
project(nova_motor_core)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/protocol.cpp
  src/can_transport.cpp
  src/config.cpp
  src/ankle.cpp
  src/fall.cpp
  src/controller.cpp
  src/blackbox.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PRIVATE yaml-cpp Threads::Threads)

# Simulated RobStride motors on a fake CAN bus (unit tests + the nova_sim package).
add_library(${PROJECT_NAME}_sim SHARED test/fake_bus.cpp)
target_include_directories(${PROJECT_NAME}_sim PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/test>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}/sim>)
target_link_libraries(${PROJECT_NAME}_sim PUBLIC ${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(FILES test/fake_bus.hpp DESTINATION include/${PROJECT_NAME}/sim)
install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_sim EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)


if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_link_libraries(test_protocol ${PROJECT_NAME})
  ament_add_gtest(test_ankle test/test_ankle.cpp)
  target_link_libraries(test_ankle ${PROJECT_NAME})
  ament_add_gtest(test_fall test/test_fall.cpp)
  target_link_libraries(test_fall ${PROJECT_NAME} ${PROJECT_NAME}_sim)
  target_compile_definitions(test_fall PRIVATE
    NOVA_EXAMPLE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../nova_control/config/nova_robot.yaml"
    NOVA_UPPER_EXAMPLE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../nova_control/config/upper_body.example.yaml")
  ament_add_gtest(test_controller test/test_controller.cpp)
  target_link_libraries(test_controller ${PROJECT_NAME} ${PROJECT_NAME}_sim)
  target_compile_definitions(test_controller PRIVATE
    NOVA_EXAMPLE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../nova_control/config/nova_robot.yaml"
    NOVA_UPPER_EXAMPLE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../nova_control/config/upper_body.example.yaml")
endif()

ament_package()
