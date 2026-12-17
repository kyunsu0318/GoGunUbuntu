cmake_minimum_required(VERSION 3.14)
project(kcity_lidar_perception)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Obstacle.msg" "msg/ObstacleArray.msg"
  DEPENDENCIES geometry_msgs std_msgs)

add_library(perception_core STATIC src/pointcloud_converter.cpp src/perception.cpp)
target_include_directories(perception_core PUBLIC include src)
ament_target_dependencies(perception_core sensor_msgs)
add_executable(perception_node src/perception_node.cpp)
target_link_libraries(perception_node perception_core)
ament_target_dependencies(perception_node rclcpp rcl_interfaces sensor_msgs visualization_msgs)
rosidl_get_typesupport_target(cpp_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(perception_node "${cpp_typesupport}")

install(TARGETS perception_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/preflight.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz docs DESTINATION share/${PROJECT_NAME})
install(FILES README.md LICENSE NOTICE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  foreach(test IN ITEMS test_pointcloud_converter test_perception)
    ament_add_gtest(${test} test/${test}.cpp)
    target_link_libraries(${test} perception_core)
  endforeach()
  ament_add_pytest_test(test_preflight test/test_preflight.py TIMEOUT 30)
  ament_add_pytest_test(test_integration test/test_integration.py TIMEOUT 45
    ENV "RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
