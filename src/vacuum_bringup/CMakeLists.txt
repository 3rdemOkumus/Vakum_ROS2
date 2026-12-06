cmake_minimum_required(VERSION 3.16)
project(vacuum_bringup)
find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/pressure_sensor scripts/status_reader
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
