add_library(tree_executor_component SHARED src/tree_executor.cpp)

target_include_directories(tree_executor_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(tree_executor_component PUBLIC
  behaviortree_ros2::behaviortree_ros2
  rclcpp::rclcpp
  rclcpp_components::component
)

rclcpp_components_register_node(tree_executor_component
  PLUGIN "bcn_behavior::bcn_executor::TreeExecutor"
  EXECUTABLE tree_executor_node)

install(TARGETS tree_executor_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
