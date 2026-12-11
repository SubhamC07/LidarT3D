cmake_minimum_required(VERSION 3.8)
project(nodding_lidar_description)
find_package(ament_cmake REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-msgs8 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)
find_package(ignition-transport11 REQUIRED)

add_library(nodding_lidar_linkage_system SHARED
  src/nodding_lidar_linkage_system.cpp
)
target_compile_features(nodding_lidar_linkage_system PRIVATE cxx_std_17)
target_link_libraries(nodding_lidar_linkage_system
  ignition-gazebo6::ignition-gazebo6
  ignition-msgs8::ignition-msgs8
  ignition-plugin1::ignition-plugin1
  ignition-transport11::ignition-transport11
)
install(TARGETS nodding_lidar_linkage_system
  LIBRARY DESTINATION lib
)

install(DIRECTORY meshes urdf launch config scripts worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/nodding_lidar_exploded.py
  scripts/nodding_lidar_kinematics.py
  scripts/nodding_lidar_cad.py
  scripts/nodding_lidar_exploded.py
  scripts/nodding_lidar_ros.py
  scripts/nodding_lidar_demo.py
  scripts/nodding_lidar_crank_gui.py
  scripts/nodding_lidar_kinematics.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
