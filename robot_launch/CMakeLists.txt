cmake_minimum_required(VERSION 3.8)
project(robot_launch)

find_package(ament_cmake REQUIRED)

# Launch-Skripte und Gazebo-Welten installieren
install(DIRECTORY launch worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

