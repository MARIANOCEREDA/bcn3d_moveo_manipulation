# Types and helpers shared by the perception libraries
find_package(OpenCV REQUIRED COMPONENTS core)
find_package(sensor_msgs REQUIRED)

add_library(bcn_perception_common STATIC
  src/camera_utils.cpp
  src/common.cpp)
add_library(bcn_perception_cpp::common ALIAS bcn_perception_common)

target_compile_features(bcn_perception_common PUBLIC cxx_std_17)
target_include_directories(bcn_perception_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(bcn_perception_common PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(bcn_perception_common SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(bcn_perception_common PUBLIC
  ${OpenCV_LIBS}
  ${sensor_msgs_TARGETS})
