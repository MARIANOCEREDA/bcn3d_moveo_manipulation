cmake_minimum_required(VERSION 3.20)
project(bcn_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)

# ROS-agnostic C++ libraries wrapped by the nodes of this package
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../cpp ${CMAKE_CURRENT_BINARY_DIR}/cpp)

add_library(pcl_passthrough_filter_component SHARED src/pcl_passtrough_filter_node.cpp)
target_compile_features(pcl_passthrough_filter_component PUBLIC cxx_std_17)
target_include_directories(pcl_passthrough_filter_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(pcl_passthrough_filter_component PUBLIC
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
  bcn_perception_cpp::pcl_passthrough_filter)

rclcpp_components_register_node(pcl_passthrough_filter_component
  PLUGIN "bcn_perception::PCLPassthroughFilterNode"
  EXECUTABLE pcl_passthrough_filter_node)

install(TARGETS pcl_passthrough_filter_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
