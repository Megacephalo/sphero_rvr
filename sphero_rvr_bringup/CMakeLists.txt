cmake_minimum_required(VERSION 3.8)
project(sphero_rvr_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch tools
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # Launch and tool tests are added per task in
  # openspec/changes/add-ros2-control-rvr-driver/tasks.md
endif()

ament_package()
