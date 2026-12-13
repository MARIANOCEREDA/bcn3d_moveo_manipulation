cmake_minimum_required(VERSION 3.20)
project(bcn_manipulation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(bcn_manipulation_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_core REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)

add_library(bcn_move_arm_interface SHARED src/move_arm_interface.cpp)

target_include_directories(bcn_move_arm_interface PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(bcn_move_arm_interface PUBLIC
  rclcpp::rclcpp
  moveit_ros_planning_interface::moveit_ros_planning_interface
  moveit_core::moveit_core
)

foreach(server move_to_named_state move_to_pose)
  add_library(bcn_${server} SHARED src/${server}_action_server.cpp)
  target_link_libraries(bcn_${server} PUBLIC
    bcn_move_arm_interface
    rclcpp_components::component
    rclcpp_action::rclcpp_action
    ${bcn_manipulation_msgs_TARGETS}
  )
endforeach()

rclcpp_components_register_node(bcn_move_to_named_state
  PLUGIN "bcn_manipulation::MoveToNamedState"
  EXECUTABLE bcn_move_to_named_state_node
  EXECUTOR MultiThreadedExecutor)

rclcpp_components_register_node(bcn_move_to_pose
  PLUGIN "bcn_manipulation::MoveToPose"
  EXECUTABLE bcn_move_to_pose_node
  EXECUTOR MultiThreadedExecutor)

add_library(bcn_compute_grasp_poses SHARED src/compute_grasp_poses_action_server.cpp)
target_include_directories(bcn_compute_grasp_poses PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(bcn_compute_grasp_poses PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_action::rclcpp_action
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${moveit_msgs_TARGETS}
  ${bcn_manipulation_msgs_TARGETS}
)

rclcpp_components_register_node(bcn_compute_grasp_poses
  PLUGIN "bcn_manipulation::ComputeGraspPoses"
  EXECUTABLE bcn_compute_grasp_poses_node
  EXECUTOR MultiThreadedExecutor)

install(TARGETS bcn_move_arm_interface bcn_move_to_named_state bcn_move_to_pose bcn_compute_grasp_poses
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
