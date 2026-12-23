cmake_minimum_required(VERSION 3.8)
project(landing_offboard)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(landing_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(falcon_interfaces REQUIRED)

# ROS-free core: gate + estimator + FSM glue, PX4 time buffers, setpoint latching.
add_library(landing_controller STATIC src/landing_controller.cpp)
target_include_directories(landing_controller PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(landing_controller PUBLIC landing_core::landing_core)

# Plan Task 10: pure PX4 message builders (timestamp = 0 everywhere).
add_library(px4_io STATIC src/px4_io.cpp)
target_include_directories(px4_io PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(px4_io PUBLIC landing_core::landing_core)
ament_target_dependencies(px4_io PUBLIC px4_msgs)

add_executable(landing_offboard_node src/landing_offboard_node.cpp)
target_link_libraries(landing_offboard_node landing_controller px4_io)
ament_target_dependencies(landing_offboard_node rclcpp px4_msgs std_msgs std_srvs geometry_msgs falcon_interfaces)
install(TARGETS landing_offboard_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_landing_controller test/test_landing_controller.cpp)
  target_link_libraries(test_landing_controller landing_controller)
  ament_add_gtest(test_px4_io test/test_px4_io.cpp)
  target_link_libraries(test_px4_io px4_io)
endif()

ament_package()
