cmake_minimum_required(VERSION 3.16)
project(rv8crl_bench)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ompl REQUIRED)
find_package(rv8crl_analytic_ik REQUIRED)

add_library(bench_common STATIC src/bench_common.cpp)
set_target_properties(bench_common PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(bench_common yaml-cpp)
ament_target_dependencies(bench_common moveit_core moveit_ros_planning rclcpp)

add_executable(generate_scenes src/generate_scenes.cpp)
target_link_libraries(generate_scenes bench_common rv8crl_analytic_ik::rv8crl_ik)

find_package(random_numbers REQUIRED)
add_executable(run_bench src/run_bench.cpp src/deterministic_rng.cpp)
target_include_directories(run_bench PRIVATE ${OMPL_INCLUDE_DIRS})
target_link_libraries(run_bench bench_common ${OMPL_LIBRARIES})
ament_target_dependencies(run_bench tf2_eigen random_numbers)
# Export the executable's symbols so MoveIt binds to the deterministic RandomNumberGenerator constructor.
set_target_properties(run_bench PROPERTIES ENABLE_EXPORTS ON)

find_package(moveit_ros_warehouse REQUIRED)
add_executable(export_warehouse src/export_warehouse.cpp)
target_link_libraries(export_warehouse bench_common)
ament_target_dependencies(export_warehouse moveit_ros_warehouse)

add_executable(collision_cost src/collision_cost.cpp)
target_link_libraries(collision_cost bench_common)

install(TARGETS generate_scenes run_bench export_warehouse collision_cost DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/bench scripts/compare_moveit_benchmarks.py report/make_report.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY configs scenes DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_determinism test/test_determinism.py TIMEOUT 900)
endif()

ament_package()
