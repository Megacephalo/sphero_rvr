cmake_minimum_required(VERSION 3.10)
project(sphero_rvr_core)

# This package must stay free of ROS runtime dependencies (see openspec design D1).
# ament_cmake is used only as the build/export tool.

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

find_package(ament_cmake REQUIRED)

set(CORE_SOURCES
  src/bytes.cpp
  src/protocol.cpp
  src/serial_transport.cpp
  src/request_tracker.cpp
  src/commands.cpp
  src/streams.cpp
  src/rvr_client.cpp
)

add_library(${PROJECT_NAME} ${CORE_SOURCES})
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
find_package(Threads REQUIRED)
target_link_libraries(${PROJECT_NAME} PUBLIC Threads::Threads)

# Opt-in hardware-in-the-loop smoke test (needs the robot; not part of colcon test).
add_executable(rvr_hil_smoke tools/rvr_hil_smoke.cpp)
target_link_libraries(rvr_hil_smoke ${PROJECT_NAME})
install(TARGETS rvr_hil_smoke DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_gmock REQUIRED)
  set(CORE_TESTS
    test/test_bytes.cpp
    test/test_encoding.cpp
    test/test_decoding.cpp
    test/test_transport.cpp
    test/test_request_tracker.cpp
    test/test_commands.cpp
    test/test_streams.cpp
    test/test_rvr_client.cpp
  )
  ament_add_gmock(test_${PROJECT_NAME} ${CORE_TESTS})
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME} util)
  target_compile_definitions(test_${PROJECT_NAME} PRIVATE
    SPHERO_RVR_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures")
endif()

ament_package()
