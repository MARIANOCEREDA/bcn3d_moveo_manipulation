# Keeps the points of a cloud inside x/y/z limits (PCL CropBox)
find_package(PCL REQUIRED COMPONENTS common filters)

add_library(pcl_passthrough_filter STATIC src/pcl_passthrough_filter.cpp)
add_library(bcn_perception_cpp::pcl_passthrough_filter ALIAS pcl_passthrough_filter)

target_compile_features(pcl_passthrough_filter PUBLIC cxx_std_17)
target_include_directories(pcl_passthrough_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_include_directories(pcl_passthrough_filter SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(pcl_passthrough_filter PUBLIC
  bcn_perception_cpp::common
  ${PCL_LIBRARIES})
set_target_properties(pcl_passthrough_filter PROPERTIES POSITION_INDEPENDENT_CODE ON)
