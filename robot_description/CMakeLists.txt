cmake_minimum_required(VERSION 3.8)
project(robot_description)

find_package(ament_cmake REQUIRED)

# Alle relevanten Geometrie-Ordner für ROS 2 installieren
install(DIRECTORY meshes robot urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

