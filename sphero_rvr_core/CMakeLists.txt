cmake_minimum_required(VERSION 3.10)
project(sphero_rvr_core)

# This package must stay free of ROS runtime dependencies (see openspec design D1).
# ament_cmake is used only as the build/export tool.

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_gmock REQUIRED)
  # Tests are added per task in openspec/changes/add-ros2-control-rvr-driver/tasks.md
endif()

ament_package()
