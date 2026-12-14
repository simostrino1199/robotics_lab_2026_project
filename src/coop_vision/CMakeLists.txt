cmake_minimum_required(VERSION 3.8)
project(coop_vision)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/markerless_vision_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
