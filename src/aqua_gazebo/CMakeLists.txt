cmake_minimum_required(VERSION 3.8)
project(aqua_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS test/drive_check.py test/sensor_check.py DESTINATION lib/${PROJECT_NAME})

ament_package()
