cmake_minimum_required(VERSION 3.16)
project(vacuum_cpp)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vacuum_interfaces REQUIRED)

add_executable(pressure_subscriber src/pressure_subscriber.cpp)
target_compile_features(pressure_subscriber PRIVATE cxx_std_20)
target_link_libraries(pressure_subscriber rclcpp::rclcpp ${std_msgs_TARGETS})

add_executable(pressure_difference src/pressure_difference.cpp)
target_compile_features(pressure_difference PRIVATE cxx_std_20)
target_link_libraries(pressure_difference rclcpp::rclcpp ${std_msgs_TARGETS})

add_executable(vacuum_status src/vacuum_status.cpp)
target_compile_features(vacuum_status PRIVATE cxx_std_20)
target_link_libraries(vacuum_status rclcpp::rclcpp ${std_msgs_TARGETS} ${vacuum_interfaces_TARGETS})

install(TARGETS pressure_subscriber pressure_difference vacuum_status DESTINATION lib/${PROJECT_NAME})
ament_package()
