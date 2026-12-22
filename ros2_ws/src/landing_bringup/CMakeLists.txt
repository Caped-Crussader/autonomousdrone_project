cmake_minimum_required(VERSION 3.8)
project(landing_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/start_px4.sh DESTINATION share/${PROJECT_NAME}/scripts)
# Automatic scenarios (plan Task 12): ros2 run landing_bringup run_scenario.py s1_nominal
install(PROGRAMS scripts/run_scenario.py scripts/test_pilot.py scripts/landing_monitor.py scripts/summarize.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  # The real launch file and nodes, their parameters read back over ROS (about 20 s).
  ament_add_test(test_sim_launch
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/test_sim_launch.py ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 180
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # start_px4.sh against a stand-in PX4 tree.
  ament_add_test(test_start_px4
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/test_start_px4.sh ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 180
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # The scenario tools without a simulator (about 2 s).
  find_package(ament_cmake_pytest REQUIRED)
  foreach(t test_landing_monitor test_run_scenario test_summarize test_test_pilot)
    ament_add_pytest_test(${t} test/${t}.py TIMEOUT 60 ENV PYTHONDONTWRITEBYTECODE=1)
  endforeach()
endif()

ament_package()
