cmake_minimum_required(VERSION 3.20)
project(bcn_perception_cpp LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ROS-agnostic perception libraries, one per subdirectory.
# Each one defines the target bcn_perception_cpp::<name>.
# Add libraries that others depend on (common) first.
add_subdirectory(common)
add_subdirectory(pcl_passthrough_filter)
add_subdirectory(depth_image_filter)
add_subdirectory(plane_limits_finder)
add_subdirectory(workspace_segmenter)
add_subdirectory(object_localizer)
