cmake_minimum_required(VERSION 3.14)
project(kcity_autoware_tf_relay)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(tf_relay_core src/tf_relay_core.cpp)
target_include_directories(
  tf_relay_core
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
ament_target_dependencies(tf_relay_core geometry_msgs tf2_msgs)

add_executable(tf_relay_node src/tf_relay_node.cpp)
target_link_libraries(tf_relay_node tf_relay_core)
ament_target_dependencies(
  tf_relay_node
  diagnostic_msgs
  rclcpp
  tf2_msgs
  tf2_ros
)

install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS tf_relay_core tf_relay_node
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

  ament_add_gtest(test_tf_relay_core test/test_tf_relay_core.cpp)
  if(TARGET test_tf_relay_core)
    target_link_libraries(test_tf_relay_core tf_relay_core)
    ament_target_dependencies(test_tf_relay_core geometry_msgs tf2_msgs)
  endif()

  ament_add_gtest(test_tf_qos test/test_tf_qos.cpp)
  if(TARGET test_tf_qos)
    ament_target_dependencies(test_tf_qos rclcpp tf2_ros)
  endif()

  ament_add_pytest_test(
    test_package_contract
    test/test_package_contract.py
    ENV PYTHONDONTWRITEBYTECODE=1
    TIMEOUT 30
  )
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(geometry_msgs tf2_msgs)
ament_package()
