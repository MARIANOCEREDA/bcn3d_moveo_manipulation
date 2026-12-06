# Lifecycle component wrapping bcn_perception_cpp::plane_limits_finder and workspace_segmenter
add_library(workspace_detector_component SHARED src/workspace_detector_node.cpp)
target_compile_features(workspace_detector_component PUBLIC cxx_std_17)
target_include_directories(workspace_detector_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(workspace_detector_component PUBLIC
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
  bcn_perception_cpp::plane_limits_finder
  bcn_perception_cpp::workspace_segmenter)

rclcpp_components_register_node(workspace_detector_component
  PLUGIN "bcn_perception::WorkspaceDetectorNode"
  EXECUTABLE workspace_detector_node)

install(TARGETS workspace_detector_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
