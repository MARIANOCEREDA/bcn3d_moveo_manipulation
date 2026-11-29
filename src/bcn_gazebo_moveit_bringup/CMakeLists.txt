cmake_minimum_required(VERSION 3.20)
project(bcn_gazebo_moveit_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
