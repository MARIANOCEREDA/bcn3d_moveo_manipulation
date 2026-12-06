# Finds the x/y/z limits of the dominant plane (RANSAC) in a point cloud
find_package(PCL REQUIRED COMPONENTS common filters sample_consensus)

add_library(plane_limits_finder STATIC src/plane_limits_finder.cpp)
add_library(bcn_perception_cpp::plane_limits_finder ALIAS plane_limits_finder)

target_compile_features(plane_limits_finder PUBLIC cxx_std_17)
target_include_directories(plane_limits_finder PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_include_directories(plane_limits_finder SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(plane_limits_finder PUBLIC
  bcn_perception_cpp::common
  ${PCL_LIBRARIES})
set_target_properties(plane_limits_finder PROPERTIES POSITION_INDEPENDENT_CODE ON)
