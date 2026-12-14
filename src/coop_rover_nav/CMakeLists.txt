cmake_minimum_required(VERSION 3.8)
project(coop_rover_nav)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/vision_nav_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
