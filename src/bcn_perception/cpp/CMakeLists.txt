cmake_minimum_required(VERSION 3.20)
project(bcn_perception_cpp LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(PCL REQUIRED COMPONENTS common filters)

# PCL passthrough filter library (ROS-agnostic)
set(PCL_PASSTHROUGH_FILTER_LIB pcl_passthrough_filter)

add_library(${PCL_PASSTHROUGH_FILTER_LIB} STATIC src/pcl_passthrough_filter.cpp)

add_library(bcn_perception_cpp::pcl_passthrough_filter ALIAS pcl_passthrough_filter)

target_compile_features(${PCL_PASSTHROUGH_FILTER_LIB}  PUBLIC cxx_std_17)

target_include_directories(${PCL_PASSTHROUGH_FILTER_LIB} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

target_include_directories(${PCL_PASSTHROUGH_FILTER_LIB} SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})

target_link_libraries(${PCL_PASSTHROUGH_FILTER_LIB} PUBLIC ${PCL_LIBRARIES})

set_target_properties(${PCL_PASSTHROUGH_FILTER_LIB} PROPERTIES POSITION_INDEPENDENT_CODE ON)
