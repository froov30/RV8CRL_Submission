cmake_minimum_required(VERSION 3.16)
project(rv8crl_analytic_ik)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(urdfdom_headers REQUIRED)
find_package(moveit_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(urdf REQUIRED)
find_package(ament_index_cpp REQUIRED)

# Core solver: Eigen + urdfdom only.
add_library(rv8crl_ik SHARED src/rv8crl_ik.cpp)
target_include_directories(rv8crl_ik PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(rv8crl_ik PUBLIC Eigen3::Eigen)
ament_target_dependencies(rv8crl_ik PUBLIC urdfdom_headers)

# MoveIt plugin.
add_library(rv8crl_analytic_ik_moveit_plugin SHARED src/moveit_plugin.cpp)
target_link_libraries(rv8crl_analytic_ik_moveit_plugin rv8crl_ik)
ament_target_dependencies(rv8crl_analytic_ik_moveit_plugin moveit_core pluginlib rclcpp tf2_eigen)
pluginlib_export_plugin_description_file(moveit_core rv8crl_analytic_ik_plugin.xml)

# IK benchmark against other MoveIt kinematics plugins.
add_executable(bench_ik bench/bench_ik.cpp)
target_link_libraries(bench_ik rv8crl_ik)
ament_target_dependencies(bench_ik moveit_core pluginlib rclcpp tf2_eigen urdf ament_index_cpp)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS rv8crl_ik rv8crl_analytic_ik_moveit_plugin EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS bench_ik DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ik test/test_ik.cpp TIMEOUT 600)
  target_link_libraries(test_ik rv8crl_ik)
  ament_target_dependencies(test_ik urdf ament_index_cpp)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 urdfdom_headers)
ament_package()
