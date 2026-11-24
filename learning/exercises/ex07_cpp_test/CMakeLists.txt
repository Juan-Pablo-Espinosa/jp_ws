# Exercise 7: a C++ unit test against the real controller, built OUTSIDE colcon.
#   cd ~/jp_ws/learning/exercises/ex07_cpp_test && ./build_and_run.sh
cmake_minimum_required(VERSION 3.8)
project(nova_learning_test)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(nova_motor_core REQUIRED)
set(TESTDIR $ENV{HOME}/jp_ws/src/nova_motor_core/test)
set(SRC my_test.cpp CACHE STRING "test source (my_test.cpp or ../solutions/ex07_my_test.cpp)")
ament_add_gtest(my_test ${SRC} ${TESTDIR}/fake_bus.cpp)
target_include_directories(my_test PRIVATE ${TESTDIR})
target_link_libraries(my_test nova_motor_core::nova_motor_core)
target_compile_definitions(my_test PRIVATE
  NOVA_EXAMPLE_CONFIG="$ENV{HOME}/jp_ws/src/nova_control/config/nova_robot.yaml")
