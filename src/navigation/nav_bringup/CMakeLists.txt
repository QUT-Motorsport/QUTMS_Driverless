cmake_minimum_required(VERSION 3.8)
project(nav_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# launch folder
install(
  DIRECTORY launch config behaviour_trees
  DESTINATION share/${PROJECT_NAME}
)

# ins velocity relay for the ekf
install(
  PROGRAMS scripts/ins_twist_relay_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
