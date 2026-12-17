cmake_minimum_required(VERSION 3.14)
project(kcity_lidar_point_type_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(pointcloud_converter src/pointcloud_converter.cpp)
target_include_directories(
  pointcloud_converter
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
ament_target_dependencies(pointcloud_converter sensor_msgs)

add_executable(lidar_point_type_bridge_node src/lidar_point_type_bridge_node.cpp)
target_link_libraries(lidar_point_type_bridge_node pointcloud_converter)
ament_target_dependencies(lidar_point_type_bridge_node rclcpp sensor_msgs)

install(
  DIRECTORY include/
  DESTINATION include
)
install(
  TARGETS pointcloud_converter lidar_point_type_bridge_node
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_pointcloud_converter test/test_pointcloud_converter.cpp)
  if(TARGET test_pointcloud_converter)
    target_link_libraries(test_pointcloud_converter pointcloud_converter)
    ament_target_dependencies(test_pointcloud_converter sensor_msgs)
  endif()

  ament_add_pytest_test(
    test_package_contract
    test/test_package_contract.py
    TIMEOUT 30
  )
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(sensor_msgs)
ament_package()
