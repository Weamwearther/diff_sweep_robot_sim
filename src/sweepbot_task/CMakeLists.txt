cmake_minimum_required(VERSION 3.8)
project(sweepbot_task)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../../rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  src/sweep_task_manager.py
  src/coverage_monitor.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
