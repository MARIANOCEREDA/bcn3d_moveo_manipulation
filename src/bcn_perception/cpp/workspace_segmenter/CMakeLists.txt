# Keeps the depth-image pixels of the objects standing on the workspace plane
find_package(PCL REQUIRED COMPONENTS common)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

add_library(workspace_segmenter STATIC src/workspace_segmenter.cpp)
add_library(bcn_perception_cpp::workspace_segmenter ALIAS workspace_segmenter)

target_compile_features(workspace_segmenter PUBLIC cxx_std_17)
target_include_directories(workspace_segmenter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_include_directories(workspace_segmenter SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(workspace_segmenter PUBLIC
  bcn_perception_cpp::common
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS})
set_target_properties(workspace_segmenter PROPERTIES POSITION_INDEPENDENT_CODE ON)
