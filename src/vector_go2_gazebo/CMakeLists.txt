cmake_minimum_required(VERSION 3.5)
project(vector_go2_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY worlds launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
