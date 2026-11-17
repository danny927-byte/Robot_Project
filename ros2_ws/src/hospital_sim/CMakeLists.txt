cmake_minimum_required(VERSION 3.8)
project(hospital_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds launch config
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/check_depth.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
