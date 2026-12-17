cmake_minimum_required(VERSION 3.8)
project(trajectory_follower)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch urdf micro_ros_ino_code meshes config
  DESTINATION share/${PROJECT_NAME}/
)
install(PROGRAMS
  scripts/joint_states_to_odom.py
  scripts/pure_pursuit_controller.py
  scripts/trajectory_generator.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
