add_library(object_detector_component SHARED src/object_detector_node.cpp)

target_compile_features(object_detector_component PUBLIC cxx_std_17)

target_include_directories(object_detector_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(object_detector_component PUBLIC
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
  ${vision_msgs_TARGETS}
  bcn_perception_cpp::object_localizer
)

rclcpp_components_register_node(object_detector_component
  PLUGIN "bcn_perception::ObjectDetectorNode"
  EXECUTABLE object_detector_node)

install(TARGETS object_detector_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
