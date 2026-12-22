cmake_minimum_required(VERSION 3.8)
project(kipa_sim)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

# ---- Sensor model library (no ROS) -------------------------------------------------------
add_library(kipa_sensor_model SHARED
  src/sensor_model.cpp
  src/csv_export.cpp
  src/fake_kipa_core.cpp
)
target_include_directories(kipa_sensor_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(kipa_sensor_model PUBLIC Eigen3::Eigen PRIVATE yaml-cpp::yaml-cpp)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS kipa_sensor_model
  EXPORT kipa_simTargets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)
# Data: beacon map, Gazebo pad model, world templates, start script (Task 8).
install(DIRECTORY config models worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/start_world.sh DESTINATION share/${PROJECT_NAME}/scripts)

ament_export_targets(kipa_simTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(eigen3_cmake_module Eigen3)

# ---- fake_kipa_node (Task 9): thin ROS wrapper around kipa_sim::FakeKipa ------------------
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(falcon_interfaces REQUIRED)
add_executable(fake_kipa_node src/fake_kipa_node.cpp)
target_link_libraries(fake_kipa_node kipa_sensor_model)
ament_target_dependencies(fake_kipa_node rclcpp nav_msgs std_msgs falcon_interfaces)
install(TARGETS fake_kipa_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# Headless stand-in for hand-flying (Task 9 Steps 2 and 4): ros2 run kipa_sim fly_pattern.py
install(PROGRAMS scripts/fly_pattern.py DESTINATION lib/${PROJECT_NAME})

# ---- Tests -------------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(landing_core REQUIRED)

  ament_add_gtest(test_sensor_model test/test_sensor_model.cpp)
  target_link_libraries(test_sensor_model kipa_sensor_model)
  target_compile_definitions(test_sensor_model PRIVATE KIPA_SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

  # Review Focus #2: fake sensor -> landing_core inverse.
  ament_add_gtest(test_roundtrip test/test_roundtrip.cpp)
  target_link_libraries(test_roundtrip kipa_sensor_model landing_core::landing_core)

  ament_add_gtest(test_csv_export test/test_csv_export.cpp)
  target_link_libraries(test_csv_export kipa_sensor_model)

  # Task 9: odometry adapter, 380 Hz frame grid, truth interpolation, fault schedule.
  ament_add_gtest(test_fake_kipa test/test_fake_kipa.cpp)
  target_link_libraries(test_fake_kipa kipa_sensor_model)

  # Task 8: pad model beacons == beacons.yaml via R_padlink_M; no world-level plugin.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(test_world_assets
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/test_world_assets.py ${CMAKE_CURRENT_SOURCE_DIR}
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)

  # fake_kipa.launch.py: params_file beats the launch defaults, typed arguments beat both.
  ament_add_test(test_fake_kipa_launch
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/test_fake_kipa_launch.py ${CMAKE_CURRENT_SOURCE_DIR}
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)

  # start_world.sh renders into a private location (never a predictable /tmp path).
  ament_add_test(test_start_world
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/test_start_world.sh ${CMAKE_CURRENT_SOURCE_DIR}
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
endif()

ament_package()
