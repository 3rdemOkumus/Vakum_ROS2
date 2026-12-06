cmake_minimum_required(VERSION 3.16)
project(vacuum_cpp)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(pressure_subscriber src/pressure_subscriber.cpp)
target_compile_features(pressure_subscriber PRIVATE cxx_std_20)
target_link_libraries(pressure_subscriber rclcpp::rclcpp ${std_msgs_TARGETS})

install(TARGETS pressure_subscriber DESTINATION lib/${PROJECT_NAME})
ament_package()
