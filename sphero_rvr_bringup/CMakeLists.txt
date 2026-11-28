cmake_minimum_required(VERSION 3.10)
project(sphero_rvr_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Standalone characterisation tool (no Sphero SDK dependency), see openspec design D10.
ament_python_install_package(rvr_characterise PACKAGE_DIR tools/rvr_characterise)
# Launch helpers (parameter merging).
ament_python_install_package(rvr_bringup PACKAGE_DIR python/rvr_bringup)
install(PROGRAMS scripts/rvr_characterise DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_pytest_test(test_characterise test/characterise
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/tools)
  ament_add_pytest_test(test_bringup_config test/bringup
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python)
  add_launch_test(test/test_rvr_mock_launch.py TIMEOUT 90)
endif()

ament_package()
