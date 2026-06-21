cmake_minimum_required(VERSION 3.8)
project(sweepbot_planner)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  src/coverage_core.py
  src/coverage_planner.py
  src/local_path_tracker.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
