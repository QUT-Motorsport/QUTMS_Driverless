cmake_minimum_required(VERSION 3.8)
project(mppi_controller)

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
find_package(Threads REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(driverless_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(vehicle_dynamics REQUIRED)
find_package(vehicle_dynamics_sim REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/MppiStats.msg
  DEPENDENCIES std_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

add_library(mppi_core SHARED src/path.cpp src/corridor.cpp src/mppi.cpp src/closed_loop.cpp)
target_include_directories(mppi_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(mppi_core PUBLIC vehicle_dynamics::vehicle_dynamics Threads::Threads)

add_executable(trace_check src/trace_check.cpp)
target_link_libraries(trace_check mppi_core vehicle_dynamics_sim::track)
add_executable(bench src/bench.cpp)
target_link_libraries(bench mppi_core vehicle_dynamics_sim::track ament_index_cpp::ament_index_cpp)

add_library(mppi_component SHARED src/mppi_node.cpp)
target_link_libraries(mppi_component
  mppi_core
  ${cpp_typesupport_target}
  rclcpp::rclcpp
  rclcpp_components::component
  tf2::tf2
  tf2_ros::tf2_ros
  ${std_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${ackermann_msgs_TARGETS}
  ${driverless_msgs_TARGETS}
)
rclcpp_components_register_node(mppi_component PLUGIN "mppi_controller::MppiNode" EXECUTABLE mppi_node)

install(TARGETS mppi_core EXPORT export_mppi_core LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS mppi_component LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS bench trace_check DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mppi test/test_mppi.cpp)
  target_link_libraries(test_mppi mppi_core)
endif()

ament_export_targets(export_mppi_core HAS_LIBRARY_TARGET)
ament_export_dependencies(rosidl_default_runtime vehicle_dynamics)
ament_package()
