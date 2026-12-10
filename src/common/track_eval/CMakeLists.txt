cmake_minimum_required(VERSION 3.8)
project(track_eval)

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
find_package(ament_index_cpp REQUIRED)
find_package(vehicle_dynamics REQUIRED)
find_package(vehicle_dynamics_sim REQUIRED)
find_package(Threads REQUIRED)
find_package(mppi_controller REQUIRED)

add_library(track_eval SHARED src/algorithms.cpp src/run.cpp)
target_include_directories(track_eval PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(track_eval PUBLIC mppi_controller::mppi_core vehicle_dynamics_sim::track)

add_executable(eval src/eval.cpp)
target_link_libraries(eval track_eval ament_index_cpp::ament_index_cpp)

install(TARGETS track_eval EXPORT export_track_eval LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS eval DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/ramp.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

ament_export_targets(export_track_eval HAS_LIBRARY_TARGET)
ament_export_dependencies(vehicle_dynamics vehicle_dynamics_sim mppi_controller)
ament_package()
