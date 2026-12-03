cmake_minimum_required(VERSION 3.16)
project(orchard_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config models worlds maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/patrol.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME patrol
)

ament_package()
