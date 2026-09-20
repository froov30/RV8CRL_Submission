cmake_minimum_required(VERSION 3.16)
project(rv8crl_gazebo)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Fortress. /usr/include/gz/sim8 (Harmonic) is also present on some machines; pinning the major version
# here keeps the plugin ABI-compatible with the ign gazebo 6 that actually runs the world.
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)
find_package(ignition-transport11 REQUIRED)
find_package(ignition-msgs8 REQUIRED)

foreach(system grasp_attach_system conveyor_system)
  add_library(${system} SHARED src/${system}.cpp)
  target_link_libraries(${system}
    ignition-gazebo6::ignition-gazebo6
    ignition-plugin1::register
    ignition-transport11::ignition-transport11
    ignition-msgs8::ignition-msgs8)
  install(TARGETS ${system} DESTINATION lib)
endforeach()

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/make_world.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS rv8crl_gazebo/joint_state_filter.py DESTINATION lib/${PROJECT_NAME}
        RENAME joint_state_filter)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(rv8crl_analytic_ik REQUIRED)
  find_package(urdfdom REQUIRED)
  find_package(Eigen3 REQUIRED)
  find_package(yaml-cpp REQUIRED)

  # Every pose the cell asks for must be solvable by the closed-form IK, read from the same YAML the
  # world is generated from. This is what caught the first tote placement, whose far slots were outside
  # the workspace.
  ament_add_gtest(test_reach test/test_reach.cpp)
  if(TARGET test_reach)
    target_link_libraries(test_reach
      rv8crl_analytic_ik::rv8crl_ik ${urdfdom_LIBRARIES} Eigen3::Eigen yaml-cpp)
    target_include_directories(test_reach PRIVATE ${urdfdom_INCLUDE_DIRS})
  endif()

  ament_add_pytest_test(test_world test/test_world.py)
endif()

ament_package()
