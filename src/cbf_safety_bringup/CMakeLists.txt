cmake_minimum_required(VERSION 3.16)
project(cbf_safety_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config description launch simulation
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
