cmake_minimum_required(VERSION 3.8)
project(mobile_manipulator_set)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY assets config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/record_pick
  scripts/mecanum_traction
  scripts/drive_probe
  scripts/testbed_adapter
  scripts/testbed_scenarios
  scripts/isaac_drive
  scripts/workcell_clock
  DESTINATION lib/${PROJECT_NAME})
ament_package()
