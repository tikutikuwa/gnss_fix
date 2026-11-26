cmake_minimum_required(VERSION 3.16)
project(gnss_fix)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)

add_executable(gnss_fix_node src/node.cpp src/nmea.cpp src/ubx.cpp)
target_compile_features(gnss_fix_node PRIVATE cxx_std_17)
target_link_libraries(gnss_fix_node Threads::Threads)
ament_target_dependencies(gnss_fix_node
  diagnostic_msgs diagnostic_updater geometry_msgs rcl_interfaces rclcpp sensor_msgs)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(gnss_fix_node PRIVATE -Wall -Wextra -Wpedantic)
endif()

install(TARGETS gnss_fix_node DESTINATION lib/${PROJECT_NAME})
install(FILES LICENSE README.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(serial_integration test/test_serial.py
    ENV "GNSS_FIX_NODE=$<TARGET_FILE:gnss_fix_node>"
    TIMEOUT 60)
endif()

ament_package()
