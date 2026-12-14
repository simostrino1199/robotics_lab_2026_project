cmake_minimum_required(VERSION 3.8)
project(coop_orchestrator)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/mission_orchestrator_node.py
  scripts/generate_plots.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
