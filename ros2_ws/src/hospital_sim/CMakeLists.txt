cmake_minimum_required(VERSION 3.8)
project(hospital_sim)

find_package(ament_cmake REQUIRED)

# Camera-only builds remain usable without the optional public asset cache.
# hospital.launch.py checks for the installed READY marker before starting Gazebo.
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/models/public_assets/READY.json")
  message(WARNING "Public hospital assets not prepared; camera_test is available. Run python3 ros2_ws/src/hospital_sim/scripts/prepare_assets.py then rebuild for hospital.launch.py")
endif()

install(DIRECTORY worlds launch config maps models
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/check_depth.py scripts/scenario_node.py scripts/passerby_walker.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
