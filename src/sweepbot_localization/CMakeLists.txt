cmake_minimum_required(VERSION 3.8)
project(sweepbot_localization)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
