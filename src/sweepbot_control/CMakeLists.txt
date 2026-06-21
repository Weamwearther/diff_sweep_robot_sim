cmake_minimum_required(VERSION 3.8)
project(sweepbot_control)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  src/cmd_vel_smoother.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
