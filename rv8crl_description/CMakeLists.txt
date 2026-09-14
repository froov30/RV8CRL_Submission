cmake_minimum_required(VERSION 3.8)
project(rv8crl_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes ros2_control rviz urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_model test/test_model.py TIMEOUT 300)
endif()

ament_package()
