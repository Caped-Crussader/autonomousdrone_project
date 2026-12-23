cmake_minimum_required(VERSION 3.8)
project(landing_core)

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

# The library: no ROS dependency (ament_cmake is only the build tool).
add_library(landing_core SHARED
  src/frames.cpp
  src/gate.cpp
  src/estimator.cpp
  src/fsm.cpp
  src/approach.cpp
)
target_include_directories(landing_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(landing_core PUBLIC Eigen3::Eigen)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS landing_core
  EXPORT landing_coreTargets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

# Downstream packages (kipa_sim's round-trip test) use:
#   find_package(landing_core REQUIRED)
#   target_link_libraries(x landing_core::landing_core)
ament_export_targets(landing_coreTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(eigen3_cmake_module Eigen3)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(t test_frames test_time_buffer test_gate test_estimator test_fsm test_approach)
    ament_add_gtest(${t} test/${t}.cpp)
    target_link_libraries(${t} landing_core)
  endforeach()
endif()

ament_package()
