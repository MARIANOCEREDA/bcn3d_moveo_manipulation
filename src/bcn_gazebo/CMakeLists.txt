cmake_minimum_required(VERSION 3.20)
project(bcn_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(pcl_frame_relay src/pcl_frame_relay.cpp)
target_compile_features(pcl_frame_relay PUBLIC cxx_std_17)
target_include_directories(pcl_frame_relay PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(pcl_frame_relay PUBLIC
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY launch config rviz urdf world
  DESTINATION share/${PROJECT_NAME}
)

install(
  TARGETS pcl_frame_relay
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
