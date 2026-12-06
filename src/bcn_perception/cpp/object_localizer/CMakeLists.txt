find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(PCL REQUIRED COMPONENTS common)

add_library(object_localizer STATIC src/object_localizer.cpp)
add_library(bcn_perception_cpp::object_localizer ALIAS object_localizer)

target_compile_features(object_localizer PUBLIC cxx_std_17)

target_include_directories(object_localizer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

target_include_directories(object_localizer PUBLIC ${PCL_INCLUDE_DIRS})

target_link_libraries(object_localizer PUBLIC
  bcn_perception_cpp::common
  ${OpenCV_LIBS}
  ${PCL_LIBRARIES})
  
set_target_properties(object_localizer PROPERTIES POSITION_INDEPENDENT_CODE ON)
