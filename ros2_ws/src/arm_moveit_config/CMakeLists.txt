cmake_minimum_required(VERSION 3.8)
project(arm_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/generate_collision_matrix.py
  scripts/joint_state_filter.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
