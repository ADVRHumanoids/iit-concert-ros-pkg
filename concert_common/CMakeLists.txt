cmake_minimum_required(VERSION 3.8)
project(concert_common)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# concert_common.sensors: the robot's sensors, for the simulators' launch files
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config rviz
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/uss5_range_relay.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
