cmake_minimum_required(VERSION 3.8)
project(robot_control)

find_package(ament_cmake REQUIRED)

# Konfigurations- und Launch-Ordner installieren
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

