cmake_minimum_required(VERSION 3.8)
project(vehicle_dynamics_sim)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(driverless_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(vehicle_dynamics REQUIRED)
find_package(OpenMP REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/VehicleState.msg
  msg/Perturb.msg
  DEPENDENCIES std_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

add_library(track INTERFACE)
target_include_directories(track INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

add_library(fairy_lidar STATIC src/lidar/scene.cpp src/lidar/fairy.cpp)
target_include_directories(fairy_lidar PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(fairy_lidar PUBLIC track OpenMP::OpenMP_CXX)
set_target_properties(fairy_lidar PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(sim_node src/sim_node.cpp)
target_link_libraries(sim_node
  track
  fairy_lidar
  ${cpp_typesupport_target}
  vehicle_dynamics::vehicle_dynamics
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  ${std_srvs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${ackermann_msgs_TARGETS}
  ${driverless_msgs_TARGETS}
)

install(TARGETS sim_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/perception_check.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS track EXPORT export_track)
ament_export_targets(export_track)
install(DIRECTORY launch tracks DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
