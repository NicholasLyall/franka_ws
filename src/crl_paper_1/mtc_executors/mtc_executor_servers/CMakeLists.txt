cmake_minimum_required(VERSION 3.8)
project(mtc_executor_servers)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(mtc_executor_interfaces REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(franka_msgs REQUIRED)
find_package(control_msgs REQUIRED)

include_directories(include)

add_executable(pick_place_cylinder_server
  src/pick_place_cylinder_server.cpp
)

ament_target_dependencies(pick_place_cylinder_server
  rclcpp
  rclcpp_action
  mtc_executor_interfaces
  moveit_task_constructor_core
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  shape_msgs
  tf2_geometry_msgs
  tf2_eigen
  franka_msgs
  control_msgs
)

target_link_libraries(pick_place_cylinder_server Eigen3::Eigen)

add_executable(mtc_pick_cube_server
  src/mtc_pick_cube_server.cpp
)

ament_target_dependencies(mtc_pick_cube_server
  rclcpp
  rclcpp_action
  mtc_executor_interfaces
  moveit_task_constructor_core
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  shape_msgs
  tf2_geometry_msgs
  tf2_eigen
  franka_msgs
  control_msgs
)

target_link_libraries(mtc_pick_cube_server Eigen3::Eigen)

add_executable(mtc_pick_cube_v2
  src/mtc_pick_cube_v2_server.cpp
)

ament_target_dependencies(mtc_pick_cube_v2
  rclcpp
  rclcpp_action
  mtc_executor_interfaces
  moveit_task_constructor_core
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  shape_msgs
  tf2_geometry_msgs
  tf2_eigen
  franka_msgs
  control_msgs
)

target_link_libraries(mtc_pick_cube_v2 Eigen3::Eigen)

add_executable(mtc_place_cube_server
  src/mtc_place_cube_server.cpp
)

ament_target_dependencies(mtc_place_cube_server
  rclcpp
  rclcpp_action
  mtc_executor_interfaces
  moveit_task_constructor_core
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  shape_msgs
  tf2_geometry_msgs
  tf2_eigen
  franka_msgs
  control_msgs
)

target_link_libraries(mtc_place_cube_server Eigen3::Eigen)

add_executable(mtc_pull_cube_server
  src/mtc_pull_cube_server.cpp
)

ament_target_dependencies(mtc_pull_cube_server
  rclcpp
  rclcpp_action
  mtc_executor_interfaces
  moveit_task_constructor_core
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  shape_msgs
  tf2_geometry_msgs
  tf2_eigen
  franka_msgs
  control_msgs
)

target_link_libraries(mtc_pull_cube_server Eigen3::Eigen)

install(TARGETS pick_place_cylinder_server mtc_pick_cube_server mtc_pick_cube_v2 mtc_place_cube_server mtc_pull_cube_server
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
