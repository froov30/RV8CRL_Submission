cmake_minimum_required(VERSION 3.8)
project(rv8crl_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes ros2_control rviz urdf
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/mimic_joint_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
