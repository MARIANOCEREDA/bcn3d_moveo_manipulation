# The tree executor loads every .so in share/<pkg>/<folder> listed in its `plugins` parameter.
set(BT_PLUGIN_DESTINATION share/${PROJECT_NAME}/bt_plugins)

# ------------ move to named state plugin ------------
add_library(move_to_named_state_bt_plugin SHARED src/move_to_named_state_action.cpp)
target_compile_definitions(move_to_named_state_bt_plugin PRIVATE BT_PLUGIN_EXPORT)

target_include_directories(move_to_named_state_bt_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(move_to_named_state_bt_plugin PUBLIC
  behaviortree_ros2::behaviortree_ros2
  rclcpp::rclcpp
  ${bcn_manipulation_msgs_TARGETS}
)

# ----------- move to pose plugin ------------
add_library(move_to_pose_bt_plugin SHARED src/move_to_pose_action.cpp)
target_compile_definitions(move_to_pose_bt_plugin PRIVATE BT_PLUGIN_EXPORT)

target_include_directories(move_to_pose_bt_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(move_to_pose_bt_plugin PUBLIC
  behaviortree_ros2::behaviortree_ros2
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${bcn_manipulation_msgs_TARGETS}
)

# ----------------- detect object plugin ------------
add_library(detect_object_bt_plugin SHARED src/detect_object_action.cpp)
target_compile_definitions(detect_object_bt_plugin PRIVATE BT_PLUGIN_EXPORT)

target_include_directories(detect_object_bt_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(detect_object_bt_plugin PUBLIC
  behaviortree_ros2::behaviortree_ros2
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${bcn_perception_interfaces_TARGETS}
  ${vision_msgs_TARGETS}
)

# ------------ compute grasp poses plugin ------------
add_library(compute_grasp_poses_bt_plugin SHARED src/compute_grasp_poses_action.cpp)
target_compile_definitions(compute_grasp_poses_bt_plugin PRIVATE BT_PLUGIN_EXPORT)

target_include_directories(compute_grasp_poses_bt_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(compute_grasp_poses_bt_plugin PUBLIC
  behaviortree_ros2::behaviortree_ros2
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${bcn_manipulation_msgs_TARGETS}
)

install(TARGETS move_to_named_state_bt_plugin move_to_pose_bt_plugin detect_object_bt_plugin
  compute_grasp_poses_bt_plugin
  LIBRARY DESTINATION ${BT_PLUGIN_DESTINATION}
  ARCHIVE DESTINATION ${BT_PLUGIN_DESTINATION}
  RUNTIME DESTINATION ${BT_PLUGIN_DESTINATION})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
