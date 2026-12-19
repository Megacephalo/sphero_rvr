cmake_minimum_required(VERSION 3.10)
project(sphero_rvr_teleop)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(rvr_teleop)
install(PROGRAMS scripts/teleop DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_pytest_test(test_unit test/unit
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  # These two publish /cmd_vel, so they set their own ROS_DOMAIN_ID.
  ament_add_pytest_test(test_ros test/ros
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  add_launch_test(test/test_teleop_mock_launch.py TIMEOUT 90)
endif()

ament_package()
