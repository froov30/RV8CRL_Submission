cmake_minimum_required(VERSION 3.8)
project(rv8crl_moveit_config)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/pick_and_place.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
