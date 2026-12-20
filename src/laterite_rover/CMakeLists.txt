cmake_minimum_required(VERSION 3.8)
project(laterite_rover)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch meshes models urdf worlds
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/laterite_drive.py scripts/laterite_game.py scripts/laterite_dust.py scripts/laterite_keys.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
