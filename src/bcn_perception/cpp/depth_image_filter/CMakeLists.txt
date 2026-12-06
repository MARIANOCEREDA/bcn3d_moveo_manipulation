# Blanks the depth-image pixels whose 3D point lies outside x/y/z limits
find_package(OpenCV REQUIRED COMPONENTS core)

add_library(depth_image_filter STATIC src/depth_image_filter.cpp)
add_library(bcn_perception_cpp::depth_image_filter ALIAS depth_image_filter)

target_compile_features(depth_image_filter PUBLIC cxx_std_17)
target_include_directories(depth_image_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(depth_image_filter PUBLIC
  bcn_perception_cpp::common
  ${OpenCV_LIBS})
set_target_properties(depth_image_filter PROPERTIES POSITION_INDEPENDENT_CODE ON)
