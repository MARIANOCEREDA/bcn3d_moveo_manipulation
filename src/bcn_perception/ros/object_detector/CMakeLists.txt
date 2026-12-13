
find_package(rclcpp_action REQUIRED)
find_package(bcn_perception_interfaces REQUIRED)

add_library(object_detector_component SHARED src/object_detector_node.cpp)
add_library(detect_object_action_server_component SHARED src/detect_object_action_server.cpp)

target_compile_features(object_detector_component PUBLIC cxx_std_17)
target_compile_features(detect_object_action_server_component PUBLIC cxx_std_17)

target_include_directories(object_detector_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_include_directories(detect_object_action_server_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(object_detector_component PUBLIC
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
  ${vision_msgs_TARGETS}
  tf2_ros::tf2_ros
  bcn_perception_cpp::object_localizer
)

target_link_libraries(detect_object_action_server_component PUBLIC
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_components::component
  ${vision_msgs_TARGETS}
  ${bcn_perception_interfaces_TARGETS}
)

rclcpp_components_register_node(object_detector_component
  PLUGIN "bcn_perception::ObjectDetectorNode"
  EXECUTABLE object_detector_node)

rclcpp_components_register_node(detect_object_action_server_component
  PLUGIN "bcn_perception::DetectObjectActionServer"
  EXECUTABLE detect_object_action_server)

install(TARGETS object_detector_component detect_object_action_server_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
